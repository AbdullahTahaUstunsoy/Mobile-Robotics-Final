"""Crate weight: /crate/wrench (force/torque sensor) -> /crate/weight (kg) and /crate/full.

source:=sensor (default) uses the force/torque sensor under the crate.
source:=count is the backup plan: the weight is computed from /crate/apple_count, which the
harvest node publishes. The mission node sees the same topics either way.
"""

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int32

from greenhouse_behavior.crate_scale import CrateScale

# Late subscribers (mission node, ros2 topic echo) still get the current state
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class CrateWeightNode(Node):
    def __init__(self):
        super().__init__("crate_weight")
        self.source = self.declare_parameter("source", "sensor").value
        self.scale = CrateScale(
            crate_mass_kg=self.declare_parameter("crate_mass_kg", 0.5).value,
            apple_mass_kg=self.declare_parameter("apple_mass_kg", 0.15).value,
            full_weight_kg=self.declare_parameter("full_weight_kg", 0.75).value,
            window_s=self.declare_parameter("window_s", 1.0).value,
        )

        self.weight_pub = self.create_publisher(Float32, "/crate/weight", 10)
        self.full_pub = self.create_publisher(Bool, "/crate/full", LATCHED)
        self.full = None

        if self.source == "sensor":
            self.create_subscription(
                WrenchStamped, "/crate/wrench", self.wrench_callback, qos_profile_sensor_data
            )
        elif self.source == "count":
            self.create_subscription(Int32, "/crate/apple_count", self.count_callback, LATCHED)
        else:
            raise ValueError(f"source must be 'sensor' or 'count', not '{self.source}'")

        self.create_timer(0.2, self.publish)
        self.get_logger().info(f"Crate weight from the {self.source}.")

    def wrench_callback(self, msg):
        stamp = msg.header.stamp
        self.scale.add_force(stamp.sec + stamp.nanosec * 1e-9, msg.wrench.force.z)

    def count_callback(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.scale.samples.clear()  # a count is exact, no filtering
        self.scale.add_load(now, msg.data * self.scale.apple_mass_kg)

    def publish(self):
        weight = self.scale.weight()
        if weight is None:
            return
        self.weight_pub.publish(Float32(data=float(weight)))

        full = self.scale.is_full()
        if full != self.full:
            self.full = full
            self.full_pub.publish(Bool(data=full))
            self.get_logger().info(
                f"Crate {'full' if full else 'not full'}: {weight:.2f} kg "
                f"(~{self.scale.apple_count()} apples)"
            )


def main(args=None):
    rclpy.init(args=args)
    node = CrateWeightNode()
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
