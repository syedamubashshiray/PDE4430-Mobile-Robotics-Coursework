#!/usr/bin/env python3
"""Perception: coloured objects, yellow bay strip, optional dark bay walls."""

import json
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

COLORS = {
    "large_sphere": [((100, 120, 40), (130, 255, 255))],
    "small_sphere": [((0, 130, 40), (10, 255, 255)), ((170, 130, 40), (180, 255, 255))],
    "cylinder": [((40, 100, 40), (85, 255, 255))],
}
YELLOW = ((18, 100, 70), (36, 255, 255))
DARK = ((0, 0, 15), (180, 80, 85))


class ObjectBayDetector(Node):
    def __init__(self):
        super().__init__("object_bay_detector", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.use_wall = self.declare_parameter("use_bay_wall", False).value
        self.cam_x = self.declare_parameter("camera_x", 0.12).value
        self.cam_z = self.declare_parameter("camera_z", 0.75).value
        self.pitch = self.declare_parameter("camera_pitch", 0.40).value
        self.hfov = self.declare_parameter("camera_hfov", 1.2).value
        self.focal = None
        self.have_tf = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bridge = CvBridge()
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image,
                                 qos_profile_sensor_data)
        self.det_pub = self.create_publisher(String, "/perception/detections", 10)
        self.debug_pub = self.create_publisher(Image, "/perception/debug_image", 10)
        self.get_logger().info(f"Detector ready, use_bay_wall={self.use_wall}")

    def on_info(self, msg):
        self.focal = msg.k[0]

    def lookup_camera(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "base_footprint", "camera_link", Time()).transform.translation
        except TransformException:
            self.get_logger().warn("No camera TF yet, using camera_x/camera_z",
                                   throttle_duration_sec=5.0)
            return
        self.cam_x, self.cam_z, self.have_tf = t.x, t.z, True
        self.get_logger().info(f"Camera at x={t.x:.2f} z={t.z:.2f} (from TF)")

    def ground(self, u, v, w, h):
        """Project an image pixel onto the floor, in base_footprint (x, y)."""
        f = self.focal or (w / 2) / math.tan(self.hfov / 2)
        xn, yn = (u - w / 2) / f, (v - h / 2) / f
        down = math.sin(self.pitch) + yn * math.cos(self.pitch)
        if down < 0.05:
            return None
        s = self.cam_z / down
        forward = s * (math.cos(self.pitch) - yn * math.sin(self.pitch))
        return (self.cam_x + forward, -s * xn)

    def blobs(self, mask):
        return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]

    def find_bay(self, points, w, h):
        floor = [self.ground(u, v, w, h) for u, v in points[:, 0]]
        floor = np.array([p for p in floor if p and math.hypot(*p) < 6.0], np.float32)
        if len(floor) < 2:
            return None
        line = cv2.fitLine(floor, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        direction, centre = line[:2], line[2:]
        along = (floor - centre) @ direction
        mid = centre + direction * (along.max() + along.min()) / 2
        normal = np.array([-direction[1], direction[0]])
        if normal @ mid < 0:
            normal = -normal
        return {"mid": [float(mid[0]), float(mid[1])],
                "normal": [float(normal[0]), float(normal[1])],
                "span": float(along.max() - along.min())}

    def on_image(self, msg):
        if not self.have_tf:
            self.lookup_camera()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        debug = frame.copy()
        objects = {}

        def mask_of(lo, hi):
            return cv2.inRange(hsv, np.array(lo), np.array(hi))

        def record(name, x, y, bw, bh, color):
            objects[name] = {
                "detected": True,
                "cx_norm": round((x + bw / 2 - w / 2) / (w / 2), 3),
                "cy_norm": round((y + bh / 2 - h / 2) / (h / 2), 3),
                "w_frac": round(bw / w, 3),
                "area": bw * bh,
            }
            cv2.rectangle(debug, (x, y), (x + bw, y + bh), color, 2)
            cv2.putText(debug, name, (x, max(20, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        for name, ranges in COLORS.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for lo, hi in ranges:
                mask = cv2.bitwise_or(mask, mask_of(lo, hi))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            found = [c for c in self.blobs(mask) if cv2.contourArea(c) >= 100]
            if not found:
                continue
            x, y, bw, bh = cv2.boundingRect(max(found, key=cv2.contourArea))
            record(name, x, y, bw, bh, (0, 0, 255))
            point = self.ground(x + bw / 2, y + bh, w, h)
            if point:
                objects[name]["dist"] = round(math.hypot(*point), 3)

        mask = cv2.morphologyEx(mask_of(*YELLOW), cv2.MORPH_CLOSE, np.ones((3, 9), np.uint8))
        parts = [c for c in self.blobs(mask)
                 if cv2.boundingRect(c)[2] >= 6 and
                 max(cv2.contourArea(c), cv2.boundingRect(c)[2]) >= 15]
        bay = None
        if parts:
            points = np.vstack(parts)
            record("bay_strip", *cv2.boundingRect(points), (0, 230, 255))
            bay = self.find_bay(points, w, h)
        if bay:
            self.get_logger().info(
                f"strip mid=({bay['mid'][0]:.2f}, {bay['mid'][1]:.2f}) span={bay['span']:.2f}",
                throttle_duration_sec=2.0)

        if self.use_wall:
            mask = mask_of(*DARK)
            mask[int(0.6 * h):] = 0
            walls = [c for c in self.blobs(mask) if cv2.contourArea(c) >= 300]
            if walls:
                record("bay_wall", *cv2.boundingRect(max(walls, key=cv2.contourArea)),
                       (255, 0, 255))

        # Pale blue rectangle start_pad (low-mid saturation excludes deep blue large_sphere)
        pad_mask = mask_of((90, 20, 110), (125, 110, 255))
        pad_kernel = np.ones((5, 5), np.uint8)
        pad_mask = cv2.morphologyEx(pad_mask, cv2.MORPH_OPEN, pad_kernel)
        pad_mask = cv2.morphologyEx(pad_mask, cv2.MORPH_CLOSE, pad_kernel)
        pad_cnts, _ = cv2.findContours(pad_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best_pad, best_pad_area = None, 0
        for cnt in pad_cnts:
            area = cv2.contourArea(cnt)
            if area < 800:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            rect_ratio = area / float(max(bw * bh, 1))
            approx = cv2.approxPolyDP(cnt, 0.04 * cv2.arcLength(cnt, True), True)
            if len(approx) == 4 and rect_ratio > 0.70 and area > best_pad_area:
                best_pad_area = area
                best_pad = (bx, by, bw, bh)
        if best_pad is not None:
            record("start_pad", *best_pad, (255, 200, 100))

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.det_pub.publish(String(data=json.dumps(
            {"stamp": stamp, "objects": objects, "bay": bay})))
        out = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        out.header = msg.header
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = ObjectBayDetector()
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