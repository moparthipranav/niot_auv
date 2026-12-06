"""Pure classical-CV (OpenCV) node publishing TargetDetectionArray on /vision/targets.

Replaces the YOLO inference client/server with zero external network/GPU server
dependencies. Uses existing classical detectors for bin and torpedo_target, plus
HSV contour detectors for buoy, gate, and orange path markers.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from auv_interfaces.msg import TargetDetection, TargetDetectionArray
from auv_vision.bin_detection import estimate_bin_detection
from auv_vision.torpedo_detection import detect_torpedo_target


class ClassicalVisionNode(Node):
    """Publish /vision/targets and /vision/debug_image using pure OpenCV."""

    def __init__(self) -> None:
        super().__init__("classical_vision_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("bin_width_m", 0.30)
        self.declare_parameter("fx", 620.5)
        self.declare_parameter("target_marker", "X")
        self.declare_parameter("torpedo_width_m", 1.8)
        self.declare_parameter("horizontal_fov", 1.2)
        self.declare_parameter("min_contour_area_px", 500.0)

        self._bin_width = float(self.get_parameter("bin_width_m").value)
        self._fx = float(self.get_parameter("fx").value)
        self._target_marker = str(self.get_parameter("target_marker").value).strip().upper()
        self._torpedo_width = float(self.get_parameter("torpedo_width_m").value)
        self._hfov = float(self.get_parameter("horizontal_fov").value)
        self._min_area = float(self.get_parameter("min_contour_area_px").value)

        self._bridge = CvBridge()
        self._targets_pub = self.create_publisher(TargetDetectionArray, "/vision/targets", 10)
        self._debug_pub = self.create_publisher(Image, "/vision/debug_image", 10)

        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._image_cb,
            qos_profile_sensor_data,
        )
        self.get_logger().info("Classical CV node active (no YOLO server required).")

    def _make_det(
        self,
        class_name: str,
        conf: float,
        u: float,
        v: float,
        area_px: float,
        w: int,
        h: int,
        range_m: float = 0.0,
    ) -> TargetDetection:
        det = TargetDetection()
        det.class_name = class_name
        det.confidence = float(conf)
        det.center_u_px = float(u)
        det.center_v_px = float(v)
        det.err_u_px = float(u - w / 2.0)
        det.err_v_px = float(v - h / 2.0)
        det.area_px = float(area_px)
        det.relative_offset_body = Vector3(x=float(range_m), y=0.0, z=0.0)
        return det

    def _detect_hsv_largest(
        self,
        hsv: np.ndarray,
        ranges,
        min_area: float,
        min_aspect: float = 0.2,
        max_aspect: float = 5.0,
    ):
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0.0
        for c in cnts:
            area = float(cv2.contourArea(c))
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if bh <= 0 or bw <= 0:
                continue
            ar = bw / float(bh)
            if not (min_aspect <= ar <= max_aspect):
                continue
            if area > best_area:
                best_area = area
                best = (x, y, bw, bh, area)
        return best

    def _image_cb(self, msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().error(f"cv_bridge conversion failed: {exc}")
            return

        h, w = frame.shape[:2]
        debug = frame.copy()

        out = TargetDetectionArray()
        out.header = msg.header
        if out.header.stamp.sec == 0 and out.header.stamp.nanosec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.image_width = int(w)
        out.image_height = int(h)

        # 1. Classical Bin Detection
        try:
            bin_meas = estimate_bin_detection(
                frame, self._bin_width, self._fx, target_marker=self._target_marker
            )
            if bin_meas is not None and bin_meas.get("detected"):
                u = (float(bin_meas["x"]) * 0.5 + 0.5) * w
                v = (float(bin_meas["y"]) * 0.5 + 0.5) * h
                conf = float(bin_meas.get("confidence", 0.8))
                rng = float(bin_meas.get("z", 0.0))
                out.detections.append(self._make_det("bin", conf, u, v, 20000.0, w, h, rng))
                cv2.circle(debug, (int(u), int(v)), 10, (255, 255, 0), 2)
                cv2.putText(debug, f"bin {conf:.2f}", (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        except Exception:
            pass

        # 2. Classical Torpedo Detection
        try:
            torp = detect_torpedo_target(
                frame, target_width_m=self._torpedo_width, horizontal_fov=self._hfov
            )
            if torp is not None:
                u = (float(torp["x"]) * 0.5 + 0.5) * w
                v = (float(torp["y"]) * 0.5 + 0.5) * h
                rng = float(torp.get("range", 0.0))
                out.detections.append(self._make_det("torpedo_target", 0.85, u, v, 16000.0, w, h, rng))
                cv2.circle(debug, (int(u), int(v)), 10, (0, 0, 255), 2)
                cv2.putText(debug, "torpedo", (int(u) + 8, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
        except Exception:
            pass

        # 3. Classical HSV Contour Detectors (buoy, gate, path)
        blur = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)

        # Red/Yellow/Green buoy
        buoy_box = self._detect_hsv_largest(
            hsv,
            [([0, 90, 70], [12, 255, 255]), ([165, 90, 70], [180, 255, 255]), ([20, 90, 70], [35, 255, 255])],
            self._min_area,
            min_aspect=0.4,
            max_aspect=2.2,
        )
        if buoy_box is not None:
            bx, by, bw, bh, area = buoy_box
            u, v = bx + bw / 2.0, by + bh / 2.0
            out.detections.append(self._make_det("buoy", 0.75, u, v, area, w, h))
            cv2.rectangle(debug, (bx, by), (bx + bw, by + bh), (0, 255, 255), 2)
            cv2.putText(debug, "buoy", (bx, max(15, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        # Orange gate / path marker
        orange_box = self._detect_hsv_largest(
            hsv,
            [([5, 100, 80], [22, 255, 255])],
            self._min_area,
            min_aspect=0.15,
            max_aspect=6.0,
        )
        if orange_box is not None:
            ox, oy, ow, oh, area = orange_box
            u, v = ox + ow / 2.0, oy + oh / 2.0
            out.detections.append(self._make_det("gate", 0.70, u, v, area, w, h))
            out.detections.append(self._make_det("path", 0.70, u, v, area, w, h))
            cv2.rectangle(debug, (ox, oy), (ox + ow, oy + oh), (0, 165, 255), 2)
            cv2.putText(debug, "gate/path", (ox, max(15, oy - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

        self._targets_pub.publish(out)

        try:
            dbg_msg = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)
        except (CvBridgeError, cv2.error):
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ClassicalVisionNode()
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
