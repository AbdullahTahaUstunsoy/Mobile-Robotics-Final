"""The apples in the world: on both faces of the rows, seen by the camera from the harvest lanes."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
WORLD = REPO / "src" / "greenhouse_bringup" / "worlds" / "greenhouse_complex.sdf"
LANES = REPO / "src" / "greenhouse_behavior" / "config" / "harvest_lanes.yaml"

MAP_ORIGIN_IN_WORLD = (0.9, 4.0)  # map = world - (0.9, 4.0)
# Camera (camera.xacro): 0.12 m right of the robot centre, 0.40 m high, looking right
CAMERA_RIGHT_OFFSET = 0.12
CAMERA_Z = 0.40
HORIZONTAL_FOV = 1.3
VERTICAL_FOV = 2 * math.atan(math.tan(HORIZONTAL_FOV / 2) * 480 / 640)
LIDAR_PLANE_Z = 0.23


def world_apples():
    """{name: (x, y, z, radius)} of every apple model in the world frame."""
    apples = {}
    for model in ET.parse(WORLD).getroot().iter("model"):
        name = model.get("name")
        if not name.startswith(("apple_", "unripe_")):
            continue
        x, y, _ = (float(v) for v in model.findtext("pose").split()[:3])
        link = model.find("link")
        z = float(link.findtext("pose").split()[2])
        radius = float(link.find("visual/geometry/sphere/radius").text)
        apples[name] = (x, y, z, radius)
    return apples


def lanes():
    return yaml.safe_load(LANES.read_text())["harvest_lanes"]


def lane_of(apple_name):
    """apple_hall_a0_west_3 -> hall_a0_west"""
    return apple_name.split("_", 1)[1].rsplit("_", 1)[0]


def seen_from_lane(lane, apple):
    """True if the whole apple is in the image at some point of the drive along the lane."""
    yaw = lane["yaw"]
    look = yaw - math.pi / 2  # the camera looks to the robot's right
    cam_x = lane["x"] + MAP_ORIGIN_IN_WORLD[0] + CAMERA_RIGHT_OFFSET * math.cos(look)
    ax, ay, az, radius = apple
    depth = (ax - cam_x) * math.cos(look)  # the lane runs north-south, the camera looks east/west
    if depth <= 0:
        return False
    lo, hi = sorted((lane["start_y"], lane["end_y"]))
    along = ay - MAP_ORIGIN_IN_WORLD[1]
    half_h = depth * math.tan(VERTICAL_FOV / 2) - radius
    return lo <= along <= hi and abs(az - CAMERA_Z) <= half_h


def test_every_apple_is_seen_from_its_lane():
    all_lanes = lanes()
    for name, apple in world_apples().items():
        assert lane_of(name) in all_lanes, name
        assert seen_from_lane(all_lanes[lane_of(name)], apple), f"{name} is not seen from its lane"


@pytest.mark.parametrize("hall", ["hall_a", "hall_b"])
@pytest.mark.parametrize("side", ["west", "east"])
def test_apples_on_both_faces_in_both_halls(hall, side):
    names = [
        n for n in world_apples() if lane_of(n).startswith(hall) and lane_of(n).endswith(side)
    ]
    assert any(n.startswith("apple_") for n in names)
    assert any(n.startswith("unripe_") for n in names)


def test_apples_spread_along_the_rows():
    """Random placement: not a cluster, apples cover most of the row length."""
    ys = [y for _, y, _, _ in world_apples().values() if y > 0]  # hall A
    assert max(ys) - min(ys) > 2.0


def test_apples_do_not_overlap():
    apples = list(world_apples().values())
    for i, (x0, y0, z0, r0) in enumerate(apples):
        for x1, y1, z1, r1 in apples[i + 1 :]:
            assert math.dist((x0, y0, z0), (x1, y1, z1)) > r0 + r1


def test_apples_above_lidar_plane():
    for name, (_, _, z, radius) in world_apples().items():
        assert z - radius > LIDAR_PLANE_Z + 0.05, f"{name} would show up in the lidar scan"
