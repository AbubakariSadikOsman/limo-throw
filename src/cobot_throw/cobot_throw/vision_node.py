"""Colour + position detector for the RGB-D camera.

subscribes  color_image   sensor_msgs/Image   (remap to your camera's colour topic)
            depth_image   sensor_msgs/Image   (aligned depth, 16UC1 in mm or 32FC1 in m)
publishes   detected_object  std_msgs/String  JSON: {"color": "red", "u": 320, "v": 240, "xyz_cam": [x, y, z]}

Colour is decided by HSV thresholds (config/params.yaml). xyz_cam is in the
CAMERA frame; convert to the robot base frame with your hand-eye calibration
(docs/10_vision_colour_sorting.md). Topic names differ per camera driver:
find them with `ros2 topic list | grep -i -E "color|depth|image"`.
"""
import json

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

DEFAULT_RANGES = {  # name: list of (lower HSV, upper HSV); OpenCV hue is 0..179
    "red": [[0, 120, 70, 10, 255, 255], [170, 120, 70, 179, 255, 255]],
    "green": [[40, 80, 50, 85, 255, 255]],
    "blue": [[95, 120, 50, 130, 255, 255]],
}


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")
        self.declare_parameter("min_area_px", 400)
        self.declare_parameter("fx", 500.0)
        self.declare_parameter("fy", 500.0)
        self.declare_parameter("cx", 320.0)
        self.declare_parameter("cy", 240.0)
        self.bridge = CvBridge()
        self.depth = None
        self.create_subscription(Image, "color_image", self.on_color, 10)
        self.create_subscription(Image, "depth_image", self.on_depth, 10)
        self.create_subscription(CameraInfo, "camera_info", self.on_info, 10)
        self.pub = self.create_publisher(String, "detected_object", 10)

    def on_info(self, m):
        k = m.k
        for name, val in zip(("fx", "fy", "cx", "cy"), (k[0], k[4], k[2], k[5])):
            self.set_parameters([rclpy.parameter.Parameter(name, value=float(val))])

    def on_depth(self, msg):
        d = self.bridge.imgmsg_to_cv2(msg, "passthrough").astype(np.float32)
        self.depth = d / 1000.0 if msg.encoding == "16UC1" else d

    def on_color(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        best = None
        for name, ranges in DEFAULT_RANGES.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for r in ranges:
                mask |= cv2.inRange(hsv, np.array(r[:3]), np.array(r[3:]))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                area = cv2.contourArea(c)
                if area >= int(self.get_parameter("min_area_px").value) and (best is None or area > best[0]):
                    m = cv2.moments(c)
                    best = (area, name, int(m["m10"] / m["m00"]), int(m["m01"] / m["m00"]))
        if best is None:
            return
        _, name, u, v = best
        out = {"color": name, "u": u, "v": v}
        if self.depth is not None and 0 <= v < self.depth.shape[0] and 0 <= u < self.depth.shape[1]:
            z = float(np.nanmedian(self.depth[max(0, v - 2): v + 3, max(0, u - 2): u + 3]))
            if np.isfinite(z) and z > 0:
                p = self.get_parameter
                out["xyz_cam"] = [
                    (u - p("cx").value) * z / p("fx").value,
                    (v - p("cy").value) * z / p("fy").value,
                    z,
                ]
        self.pub.publish(String(data=json.dumps(out)))


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
