"""Harvest node: picks the ripe apples the camera sees, drops them into the crate.

For each ripe apple from /apple_detected (apple_detector), the node finds the apple model in the
world, removes it from the tree (gz service remove) and drops an apple into the crate on the
robot (gz service create), where the force/torque sensor weighs it (crate_weight). Unripe apples
are left on the tree. Picking is a simulated arm: Gazebo's ground-truth robot pose names the
picked apple and places the new one in the crate.

Services (std_srvs/Trigger):
    /harvest/start   pick the ripe apples in view, one per second, until none is left in view
                     or the crate is full
    /harvest/stop    stop picking
    /crate/unload    at the delivery point: move the crate apples onto the delivery table
Topics:
    /harvest/status     std_msgs/String  IDLE | HARVESTING | DONE | CRATE_FULL | FAILED (latched)
                        DONE: no ripe apple left in view. FAILED: a ripe apple is in view but
                        could not be picked (the reason is in the log)
    /crate/apple_count  std_msgs/Int32   apples in the crate (latched; crate_weight source:=count)
"""

import math
import os
import subprocess

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from greenhouse_behavior.harvest_picking import (
    Crate,
    Orchard,
    base_to_world,
    camera_to_world,
    fully_in_view,
    load_apples,
    load_table,
    table_slot,
)
from greenhouse_behavior.harvest_sound import make_player

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAX_POSE_AGE = 1.0  # s, an older ground-truth pose is not used
MAX_WAITS = 5  # harvest steps without robot pose or camera TF before FAILED

CRATE_APPLE_SDF = (
    '<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><link name="link">'
    "<inertial><mass>{mass}</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz>"
    "</inertia></inertial>"
    '<collision name="collision"><geometry><sphere><radius>0.04</radius></sphere></geometry>'
    "</collision>"
    '<visual name="visual"><geometry><sphere><radius>0.04</radius></sphere></geometry>'
    "<material><ambient>0.8 0.05 0.05 1</ambient><diffuse>0.8 0.05 0.05 1</diffuse></material>"
    "</visual></link></model></sdf>"
)
# Delivered apples lie on the delivery table and do not move any more
TABLE_APPLE_SDF = CRATE_APPLE_SDF.replace(
    '<model name="{name}">', '<model name="{name}"><static>true</static>'
)


class HarvestNode(Node):
    def __init__(self):
        super().__init__("harvest")
        world_file = self.declare_parameter(
            "world_file",
            os.path.join(
                get_package_share_directory("greenhouse_bringup"),
                "worlds",
                "greenhouse_complex.sdf",
            ),
        ).value
        self.world = self.declare_parameter("world_name", "greenhouse_complex").value
        self.tolerance = self.declare_parameter("match_tolerance", 0.2).value
        self.max_reach = self.declare_parameter("max_reach", 1.0).value
        self.apple_mass = self.declare_parameter("apple_mass_kg", 0.15).value
        self.drop_z = self.declare_parameter("drop_z", 0.32).value
        self.gz_env = dict(os.environ, GZ_IP=self.declare_parameter("gz_ip", "127.0.0.1").value)
        seconds_per_apple = self.declare_parameter("seconds_per_apple", 1.0).value
        # Delivery point (map frame) and how close the robot must be to unload there
        self.delivery = (
            self.declare_parameter("delivery_x", 1.1).value,
            self.declare_parameter("delivery_y", -8.0).value,
        )
        self.delivery_radius = self.declare_parameter("delivery_radius", 0.8).value

        with open(world_file) as f:
            world_sdf = f.read()
        self.orchard = Orchard(load_apples(world_sdf))
        self.table = load_table(world_sdf)
        if self.table is None:
            self.get_logger().warning("No delivery table in the world: unloading only empties.")
        self.crate = Crate(self.declare_parameter("crate_capacity", 5).value)
        self.sound = make_player(
            self.declare_parameter("play_sound", False).value, self.get_logger()
        )

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_in_base = None  # static, looked up once

        self.ripe_seen = []  # (stamp, point in camera frame) from the latest detections
        self.image_size = None  # (width, height) from camera_info
        self.last_pick_stamp = 0.0
        self.harvesting = False
        self.waits = 0  # harvest steps in a row without robot pose or camera TF
        self.ground_truth = None  # (stamp, (x, y, yaw)) of the robot in the Gazebo world

        self.status_pub = self.create_publisher(String, "/harvest/status", LATCHED)
        self.count_pub = self.create_publisher(Int32, "/crate/apple_count", LATCHED)
        self.create_subscription(Detection2DArray, "/apple_detected", self.on_detections, 10)
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(PoseStamped, "/ground_truth/pose", self.on_ground_truth, 1)
        self.create_service(Trigger, "/harvest/start", self.start_callback)
        self.create_service(Trigger, "/harvest/stop", self.stop_callback)
        self.create_service(Trigger, "/crate/unload", self.unload_callback)
        self.create_timer(seconds_per_apple, self.harvest_step)

        self.publish_status("IDLE")
        self.publish_count()
        self.get_logger().info(
            f"Harvest ready: {self.orchard.ripe_left()} ripe apples on the trees, crate empty."
        )

    # --- inputs -----------------------------------------------------------------------

    def on_camera_info(self, msg):
        self.image_size = (msg.width, msg.height)

    def on_ground_truth(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.position, msg.pose.orientation
        self.ground_truth = (stamp, (p.x, p.y, 2 * math.atan2(q.z, q.w)))

    def in_view(self, detection):
        """Only apples fully in the image: one cut by the border looks farther away."""
        if self.image_size is None:
            return True
        b = detection.bbox
        return fully_in_view(
            b.center.position.x, b.center.position.y, b.size_x, b.size_y, *self.image_size
        )

    def on_detections(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.ripe_seen = [
            (stamp, (p.x, p.y, p.z))
            for d in msg.detections
            if self.in_view(d)
            for r in d.results[:1]
            if r.hypothesis.class_id == "ripe"
            for p in [r.pose.pose.position]
            if 0.0 < p.z <= self.max_reach
        ]

    # --- services ---------------------------------------------------------------------

    def start_callback(self, request, response):
        response.success = False
        if self.harvesting:
            response.message = "Already harvesting."
        elif self.crate.full:
            response.message = "Crate is full: unload it first."
        else:
            self.harvesting = True
            self.waits = 0
            self.publish_status("HARVESTING")
            response.success = True
            response.message = f"Harvesting the ripe apples in view ({self.crate.count} in crate)."
            self.get_logger().info(response.message)
        return response

    def stop_callback(self, request, response):
        if self.harvesting:
            self.finish("IDLE")
        response.success = True
        response.message = "Stopped."
        return response

    def unload_callback(self, request, response):
        response.success = False
        if self.harvesting:
            response.message = "Still harvesting."
            return response
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            response.message = "Robot pose unknown (no map -> base_footprint TF)."
            return response
        t = tf.transform.translation
        distance = math.dist((t.x, t.y), self.delivery)
        if distance > self.delivery_radius:
            response.message = (
                f"Not at the delivery point ({distance:.1f} m away): drive to "
                f"({self.delivery[0]}, {self.delivery[1]}) first."
            )
            return response
        unloaded = 0
        stamp = int(self.now())
        for name in list(self.crate.names):
            if not self.remove_model(name):
                self.get_logger().error(f"Could not remove {name} from the crate.")
                continue
            slot = self.crate.delivered
            self.crate.deliver(name)
            unloaded += 1
            if self.table is not None:
                x, y, z = table_slot(self.table, slot)
                if not self.spawn(TABLE_APPLE_SDF, f"delivered_{stamp}_{slot}", x, y, z):
                    self.get_logger().warning(f"Could not put {name} onto the delivery table.")
        self.publish_count()
        if self.crate.count > 0:
            response.message = (
                f"Unloaded {unloaded} apples, {self.crate.count} still in the crate: try again."
            )
            return response
        self.sound.play("unload")
        self.publish_status("IDLE")
        response.success = True
        response.message = (
            f"Unloaded {unloaded} apples onto the delivery table "
            f"({self.crate.delivered} delivered in total)."
        )
        self.get_logger().info(response.message)
        return response

    # --- picking ----------------------------------------------------------------------

    def harvest_step(self):
        """Timer: pick one ripe apple per tick while harvesting."""
        if not self.harvesting:
            return
        if self.crate.full:
            self.finish("CRATE_FULL")
            return
        # Only detections from after the last pick: the removed apple may still be in older ones
        points = [p for stamp, p in self.ripe_seen if stamp > self.last_pick_stamp]
        if not points:
            self.finish("DONE")
            return
        robot = self.robot_pose()
        if robot is None or not self.lookup_camera():
            self.waits += 1
            if self.waits >= MAX_WAITS:
                self.fail("No ground-truth robot pose or camera TF.")
            return
        self.waits = 0

        apple, misses = None, []
        for point in sorted(points, key=lambda p: p[2]):  # nearest to the camera first
            world_point = camera_to_world(point, self.camera_in_base, robot)
            apple = self.orchard.nearest_ripe(world_point, self.tolerance)
            if apple is not None:
                break
            misses.append((point[2], world_point))
        if apple is None:
            for depth, (wx, wy, wz) in misses:
                near, d = self.orchard.closest_ripe((wx, wy, wz))
                nearest = f"{near.name}, {d:.2f} m away" if near else "no ripe apple left"
                self.get_logger().warning(
                    f"Ripe apple in view {depth:.2f} m from the camera, estimated at world "
                    f"({wx:.2f}, {wy:.2f}, {wz:.2f}), but no ripe apple within "
                    f"{self.tolerance} m (nearest: {nearest})."
                )
            self.fail("No ripe apple in view could be matched to an apple in the world.")
            return
        error = math.dist(world_point, (apple.x, apple.y, apple.z))

        if not self.remove_model(apple.name):
            self.fail(f"Could not remove {apple.name} from Gazebo.")
            return
        self.orchard.pick(apple.name)
        self.last_pick_stamp = self.now() + 0.3  # images rendered before the removal

        crate_name = f"crate_{apple.name}"
        sx, sy = base_to_world(*self.crate.next_spot(), robot)
        if not self.spawn(CRATE_APPLE_SDF, crate_name, sx, sy, self.drop_z):
            # Not in the crate: do not count it
            self.fail(f"Picked {apple.name} but could not drop it into the crate.")
            return
        self.crate.add(crate_name)
        self.publish_count()
        self.sound.play("pop")
        self.get_logger().info(
            f"Picked {apple.name} (estimate {error:.2f} m off): "
            f"{self.crate.count}/{self.crate.capacity} in the crate, "
            f"{self.orchard.ripe_left()} ripe apples left on the trees."
        )

    def finish(self, status):
        self.harvesting = False
        self.publish_status(status)
        if status in ("DONE", "CRATE_FULL"):
            self.sound.play("chime")
        self.get_logger().info(f"{status}: {self.crate.count} apples in the crate.")

    def fail(self, reason):
        self.get_logger().error(reason)
        self.finish("FAILED")

    def lookup_camera(self):
        if self.camera_in_base is not None:
            return True
        try:
            tf = self.tf_buffer.lookup_transform("base_footprint", "camera_optical_link", Time())
        except TransformException as error:
            self.get_logger().warning(f"No camera TF yet: {error}")
            return False
        t, q = tf.transform.translation, tf.transform.rotation
        self.camera_in_base = ((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        return True

    def robot_pose(self):
        """Ground-truth (x, y, yaw) of the robot in the Gazebo world, None if missing or old."""
        if self.ground_truth is None or self.now() - self.ground_truth[0] > MAX_POSE_AGE:
            self.get_logger().warning("No recent /ground_truth/pose.")
            return None
        return self.ground_truth[1]

    # --- Gazebo -----------------------------------------------------------------------

    def gz(self, *args, timeout=5):
        try:
            result = subprocess.run(
                ["gz", *args], capture_output=True, text=True, timeout=timeout, env=self.gz_env
            )
        except (OSError, subprocess.TimeoutExpired):
            return ""
        return result.stdout

    def remove_model(self, name):
        reply = self.gz(
            "service", "-s", f"/world/{self.world}/remove",
            "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
            "--req", f'name: "{name}" type: MODEL',
        )  # fmt: skip
        return "true" in reply

    def spawn(self, template, name, x, y, z):
        sdf = template.format(name=name, mass=self.apple_mass).replace('"', '\\"')
        reply = self.gz(
            "service", "-s", f"/world/{self.world}/create",
            "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", f'sdf: "{sdf}" pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}',
        )  # fmt: skip
        return "true" in reply

    # --- outputs ----------------------------------------------------------------------

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))

    def publish_count(self):
        self.count_pub.publish(Int32(data=self.crate.count))


def main(args=None):
    rclpy.init(args=args)
    node = HarvestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
