"""Virtual battery for the greenhouse robot."""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger


class BatteryNode(Node):
    def __init__(self):
        super().__init__("battery_node")

        self.level = 1.0
        self.low_threshold = 0.20

        self.drain_per_meter = 0.005
        self.drain_per_second = 0.0005

        self.last_position = None
        self.last_time = None
        self.pending_distance = 0.0
        self.low_warning = False
        self.charging = False
        self.stationary = False
        self.last_odom_stamp = None

        self.dock_x = self.declare_parameter("dock_x", 0.0).value
        self.dock_y = self.declare_parameter("dock_y", 0.0).value
        self.dock_yaw = self.declare_parameter("dock_yaw", 0.0).value
        self.dock_radius = self.declare_parameter("dock_radius", 0.35).value
        self.charge_rate = self.declare_parameter("charge_rate", 0.02).value

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher = self.create_publisher(
            BatteryState, "/battery_state", 10
        )

        self.create_subscription(
            Odometry, "/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_service(
            Trigger, "/battery/set_low",
            self.set_low_callback
        )

        self.create_timer(1.0, self.update_battery)

        self.get_logger().info(
            "Virtual battery started at 100%."
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular

        self.stationary = (
            math.hypot(v.x, v.y) < 0.02
            and abs(w.z) < 0.05
        )

        self.last_odom_stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        if self.last_position is not None:
            dx = p.x - self.last_position[0]
            dy = p.y - self.last_position[1]
            self.pending_distance += math.hypot(dx, dy)

        self.last_position = (p.x, p.y)

    def set_low_callback(self, request, response):
        self.level = 0.15
        self.pending_distance = 0.0
        self.last_time = self.get_clock().now()

        response.success = True
        response.message = "Battery manually set to 15%."

        self.get_logger().info(response.message)
        return response

    def is_docked(self, now):
        if not self.stationary or self.last_odom_stamp is None:
            return False

        now_sec = now.nanoseconds / 1e9

        if abs(now_sec - self.last_odom_stamp) > 2.0:
            return False

        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time()
            )
        except TransformException:
            return False

        stamp = (
            tf.header.stamp.sec
            + tf.header.stamp.nanosec / 1e9
        )

        if abs(now_sec - stamp) > 2.0:
            return False

        p = tf.transform.translation
        q = tf.transform.rotation

        distance = math.hypot(
            p.x - self.dock_x,
            p.y - self.dock_y
        )

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        angle_error = math.atan2(
            math.sin(yaw - self.dock_yaw),
            math.cos(yaw - self.dock_yaw)
        )

        return (
            distance <= self.dock_radius
            and abs(angle_error) <= math.radians(30.0)
        )

    def update_battery(self):
        now = self.get_clock().now()

        if self.last_time is None:
            dt = 0.0
        else:
            dt = max(
                0.0,
                (now - self.last_time).nanoseconds / 1e9
            )

        self.last_time = now

        consumption = (
            self.drain_per_meter * self.pending_distance
            + self.drain_per_second * dt
        )

        docked = self.is_docked(now)

        if docked:
            if not self.charging:
                self.get_logger().info(
                    "Charging station reached."
                )

            previous_level = self.level
            self.level = min(1.0, self.level + self.charge_rate * dt)

            if previous_level < 1.0 and self.level >= 1.0:
                self.get_logger().info("Battery fully charged.")

        else:
            if self.charging:
                self.get_logger().info("Charging station left.")

            self.level = max(0.0, self.level - consumption)

        self.charging = docked
        self.pending_distance = 0.0

        if self.level < self.low_threshold and not self.charging:
            if not self.low_warning:
                self.get_logger().warning(
                    "Low battery! Return to charging station."
                )
                self.low_warning = True
        else:
            self.low_warning = False

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "base_link"
        msg.percentage = float(self.level)
        msg.voltage = 24.0
        msg.temperature = math.nan
        msg.current = math.nan
        msg.charge = math.nan
        msg.capacity = math.nan
        msg.design_capacity = math.nan
        msg.present = True

        if self.charging:
            if self.level >= 1.0:
                msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
            else:
                msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif self.level > 0.0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BatteryNode()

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
