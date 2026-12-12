"""Apple picking for the harvest node (plain Python, no ROS, so it can be unit tested).

The camera (apple_detector) says where a ripe apple is; this module finds which apple model of
the world it is, so the harvest node can remove that model from the tree and drop an apple into
the crate. The "arm" is simulated: Gazebo's ground-truth robot pose is used only to name the
picked apple and to place the new apple inside the crate.
"""

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass

# Drop spots around the crate centre in base_link (same as tools/crate_demo.py):
# 4 corners + middle fit 5 apples on the crate floor.
CRATE_X = -0.145
CRATE_SPOTS = [(0.06, 0.045), (-0.06, 0.045), (0.06, -0.045), (-0.06, -0.045), (0.0, 0.0)]


@dataclass(frozen=True)
class Apple:
    name: str
    x: float  # centre in the Gazebo world frame
    y: float
    z: float
    ripe: bool


def fully_in_view(cx, cy, w, h, width, height, margin=2):
    """True if a bounding box (centre, size in pixels) does not touch the image border.

    An apple cut by the border looks smaller than it is, so its distance (from its size) is
    overestimated; only apples fully in view are picked.
    """
    return (
        cx - w / 2 > margin
        and cy - h / 2 > margin
        and cx + w / 2 < width - margin
        and cy + h / 2 < height - margin
    )


def load_apples(sdf_text):
    """{name: Apple} for every apple_* (ripe) and unripe_* model in a world file."""
    apples = {}
    for model in ET.fromstring(sdf_text).iter("model"):
        name = model.get("name", "")
        if not name.startswith(("apple_", "unripe_")):
            continue
        x, y, z0 = (float(v) for v in model.findtext("pose").split()[:3])
        link_pose = model.find("link").findtext("pose") or "0 0 0"
        z = z0 + float(link_pose.split()[2])
        apples[name] = Apple(name, x, y, z, name.startswith("apple_"))
    return apples


def rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # t = 2 * (q_vec x v); v' = v + w * t + q_vec x t
    tx = 2 * (qy * vz - qz * vy)
    ty = 2 * (qz * vx - qx * vz)
    tz = 2 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def camera_to_world(point, camera_in_base, robot_pose):
    """A point in the camera optical frame -> Gazebo world frame.

    camera_in_base: (translation (x, y, z), rotation quaternion) of the camera optical frame in
    base_footprint (static TF). robot_pose: (x, y, yaw) of base_footprint in the world.
    """
    (tx, ty, tz), q = camera_in_base
    bx, by, bz = rotate(q, point)
    bx, by, bz = bx + tx, by + ty, bz + tz
    rx, ry, yaw = robot_pose
    c, s = math.cos(yaw), math.sin(yaw)
    return rx + c * bx - s * by, ry + s * bx + c * by, bz


def base_to_world(x, y, robot_pose):
    rx, ry, yaw = robot_pose
    c, s = math.cos(yaw), math.sin(yaw)
    return rx + c * x - s * y, ry + s * x + c * y


def parse_robot_pose(pose_info_text, model_name):
    """(x, y, yaw) of a model from one message of `gz topic -e -t /world/<w>/pose/info`."""
    try:
        block = pose_info_text.split(f'name: "{model_name}"', 1)[1].split("pose {", 1)[0]
        position, orientation = block.split("orientation", 1)
    except IndexError:
        return None

    def value(key, text, default=0.0):
        match = re.search(rf"\b{key}: (\S+)", text)
        return float(match.group(1)) if match else default

    yaw = 2 * math.atan2(value("z", orientation), value("w", orientation, 1.0))
    return value("x", position), value("y", position), yaw


@dataclass(frozen=True)
class Table:
    """Top of the delivery table in the Gazebo world frame."""

    x: float  # centre
    y: float
    top_z: float
    size_x: float
    size_y: float


def load_table(sdf_text, model_name="delivery_point", link_name="table"):
    """The delivery table (a box link of a static model, no rotation) from a world file."""
    for model in ET.fromstring(sdf_text).iter("model"):
        if model.get("name") != model_name:
            continue
        mx, my, mz = (float(v) for v in model.findtext("pose").split()[:3])
        for link in model.iter("link"):
            if link.get("name") != link_name:
                continue
            lx, ly, lz = (float(v) for v in link.findtext("pose").split()[:3])
            sx, sy, sz = (float(v) for v in link.find("visual/geometry/box/size").text.split())
            return Table(mx + lx, my + ly, mz + lz + sz / 2, sx, sy)
    return None


def table_slot(table, index, apple_radius=0.04, step=0.1, margin=0.08):
    """World (x, y, z) of the index-th delivered apple: a grid on the table top, row by row."""
    columns = max(1, int((table.size_x - 2 * margin) // step) + 1)
    rows = max(1, int((table.size_y - 2 * margin) // step) + 1)
    row, column = divmod(index % (columns * rows), columns)
    x = table.x - table.size_x / 2 + margin + column * step
    y = table.y - table.size_y / 2 + margin + row * step
    return x, y, table.top_z + apple_radius


class Orchard:
    """The apples still on the trees."""

    def __init__(self, apples):
        self.apples = dict(apples)
        self.picked = set()

    def nearest_ripe(self, point, tolerance):
        """The unpicked ripe apple closest to point (world frame) within tolerance, or None."""
        best, best_d = None, tolerance
        for apple in self.apples.values():
            if not apple.ripe or apple.name in self.picked:
                continue
            d = math.dist(point, (apple.x, apple.y, apple.z))
            if d <= best_d:
                best, best_d = apple, d
        return best

    def closest_ripe(self, point):
        """(apple, distance) of the unpicked ripe apple closest to point, any distance."""
        best, best_d = None, math.inf
        for apple in self.apples.values():
            if not apple.ripe or apple.name in self.picked:
                continue
            d = math.dist(point, (apple.x, apple.y, apple.z))
            if d < best_d:
                best, best_d = apple, d
        return best, best_d

    def pick(self, name):
        self.picked.add(name)

    def ripe_left(self):
        return sum(a.ripe and a.name not in self.picked for a in self.apples.values())


class Crate:
    """Apples the harvest node dropped into the crate (exact count, by name)."""

    def __init__(self, capacity=5):
        self.capacity = capacity
        self.names = []
        self.delivered = 0

    @property
    def count(self):
        return len(self.names)

    @property
    def full(self):
        return self.count >= self.capacity

    def next_spot(self):
        """(x, y) in base_link where the next apple is dropped."""
        dx, dy = CRATE_SPOTS[self.count % len(CRATE_SPOTS)]
        return CRATE_X + dx, dy

    def add(self, name):
        self.names.append(name)

    def unload(self):
        """Empty the crate; returns the names of the crate apples to remove from Gazebo."""
        names, self.names = self.names, []
        self.delivered += len(names)
        return names
