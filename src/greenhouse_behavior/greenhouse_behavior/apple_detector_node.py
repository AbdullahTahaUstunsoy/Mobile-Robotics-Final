"""Detect ripe and unripe apples in the side camera image.

Subscribes:  /camera/image_raw (sensor_msgs/Image), /camera/camera_info (sensor_msgs/CameraInfo)
Publishes:   /apple_detected (vision_msgs/Detection2DArray), every frame, also when empty:
                 one Detection2D per apple, results[0].hypothesis.class_id = "ripe" | "unripe",
                 bbox in pixels, results[0].pose = apple centre in the camera optical frame
                 (distance from the apple's known size)
             /apple_detector/debug_image (sensor_msgs/Image): boxes drawn on the camera image
             /apple_detector/markers (visualization_msgs/MarkerArray): a sphere per apple, for RViz
"""

import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from greenhouse_behavior.apple_detection import (
    RIPE,
    HsvThresholds,
    detect,
    draw_debug,
    position_in_camera,
)

MARKER_COLORS = {"ripe": (0.9, 0.1, 0.1), "unripe": (0.6, 0.9, 0.1)}


class AppleDetector(Node):
    def __init__(self):
        super().__init__("apple_detector")
        defaults = HsvThresholds()
        self.thresholds = HsvThresholds(
            **{
                name: self.declare_parameter(name, value).value
                for name, value in vars(defaults).items()
            }
        )
        self.min_area = float(self.declare_parameter("min_area", 150.0).value)
        self.apple_radius = float(self.declare_parameter("apple_radius", 0.04).value)
        self.intrinsics = None  # fx, fy, cx, cy from camera_info
        self.bridge = CvBridge()
        self.detected_pub = self.create_publisher(Detection2DArray, "/apple_detected", 10)
        self.debug_pub = self.create_publisher(Image, "/apple_detector/debug_image", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/apple_detector/markers", 10)
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data
        )
        self.counts = (0, 0)

    def on_camera_info(self, msg):
        k = msg.k
        self.intrinsics = (k[0], k[4], k[2], k[5])

    def on_image(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        detections, masks = detect(bgr, self.thresholds, self.min_area)

        out = Detection2DArray(header=msg.header)
        markers = MarkerArray()
        for i, det in enumerate(detections):
            d = Detection2D(header=msg.header)
            d.bbox.center.position.x = det.cx
            d.bbox.center.position.y = det.cy
            d.bbox.size_x = float(det.bbox[2])
            d.bbox.size_y = float(det.bbox[3])
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = det.label
            hyp.hypothesis.score = 1.0
            if self.intrinsics is not None:
                x, y, z = position_in_camera(det, *self.intrinsics, self.apple_radius)
                hyp.pose.pose.position.x, hyp.pose.pose.position.y = x, y
                hyp.pose.pose.position.z = z
                markers.markers.append(self.marker(msg.header, i, det.label, (x, y, z)))
            d.results.append(hyp)
            out.detections.append(d)
        self.detected_pub.publish(out)
        if markers.markers:
            self.marker_pub.publish(markers)

        ripe = sum(det.label == RIPE for det in detections)
        counts = (ripe, len(detections) - ripe)
        if counts != self.counts:
            self.counts = counts
            self.get_logger().info(f"in view: {counts[0]} ripe, {counts[1]} unripe")

        if self.debug_pub.get_subscription_count() > 0:
            debug = self.bridge.cv2_to_imgmsg(draw_debug(bgr, detections, masks), "bgr8")
            debug.header = msg.header
            self.debug_pub.publish(debug)

    def marker(self, header, index, label, position):
        m = Marker(header=header, ns=label, id=index, type=Marker.SPHERE, action=Marker.ADD)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = position
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 2.5 * self.apple_radius  # a bit larger than the apple
        m.color.r, m.color.g, m.color.b = MARKER_COLORS[label]
        m.color.a = 0.6
        m.lifetime = Duration(seconds=0.3).to_msg()
        return m


def main():
    rclpy.init()
    node = AppleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
