"""Provide covariance estimates for EKF sensor inputs."""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class SensorCovarianceNode(Node):
    def __init__(self):
        super().__init__("sensor_covariance_node")

        self.odom_pub = self.create_publisher(
            Odometry, "/odom/with_covariance", 10
        )

        self.imu_pub = self.create_publisher(
            Imu, "/imu/with_covariance", 10
        )

        self.create_subscription(
            Odometry, "/odom",
            self.odom_callback, qos_profile_sensor_data
        )

        self.create_subscription(
            Imu, "/imu",
            self.imu_callback, qos_profile_sensor_data
        )

        self.get_logger().info("Sensor covariance node started.")

    def odom_callback(self, msg):
        if msg.twist.covariance[0] == 0.0:
            msg.twist.covariance[0] = 0.0025

        if msg.twist.covariance[7] == 0.0:
            msg.twist.covariance[7] = 0.01

        self.odom_pub.publish(msg)

    def imu_callback(self, msg):
        if all(v == 0.0 for v in msg.orientation_covariance):
            msg.orientation_covariance[0] = 0.0012
            msg.orientation_covariance[4] = 0.0012
            msg.orientation_covariance[8] = 0.0012

        if all(v == 0.0 for v in msg.angular_velocity_covariance):
            msg.angular_velocity_covariance[0] = 0.0004
            msg.angular_velocity_covariance[4] = 0.0004
            msg.angular_velocity_covariance[8] = 0.0004

        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorCovarianceNode()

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
