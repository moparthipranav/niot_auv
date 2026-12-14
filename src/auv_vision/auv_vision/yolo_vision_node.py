"""Local YOLO vision node publishing TargetDetectionArray on /vision/targets.

Loads a trained Ultralytics YOLO model (.pt, .onnx, or .engine) directly
without any external TCP inference server.
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Vector3
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from auv_interfaces.msg import TargetDetection, TargetDetectionArray
from auv_vision.active_camera import ActiveCamera


class YoloVisionNode(Node):
    """Run local YOLO inference on /camera/image_raw and publish /vision/targets."""

    def __init__(self) -> None:
        super().__init__("yolo_vision_node")

        self.declare_parameter("model_path", "best.pt")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("use_active_camera", False)
        self.declare_parameter("conf_threshold", 0.45)
        self.declare_parameter("device", "0", ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("imgsz", 640)

        model_path = str(self.get_parameter("model_path").value)
        image_topic = str(self.get_parameter("image_topic").value)
        self._conf = float(self.get_parameter("conf_threshold").value)
        self._device = str(self.get_parameter("device").value)
        self._imgsz = int(self.get_parameter("imgsz").value)

        from ultralytics import YOLO

        self.get_logger().info(f"Loading YOLO model from: {model_path}")
        self._model = YOLO(model_path)
        self._bridge = CvBridge()
        self._prev_t = time.perf_counter()
        self._fps = 0.0

        self._targets_pub = self.create_publisher(TargetDetectionArray, "/vision/targets", 10)
        self._debug_pub = self.create_publisher(Image, "/vision/debug_image", 10)

        if self.get_parameter("use_active_camera").value:
            image_topic = "/vision/active_camera"
            self._active_camera = ActiveCamera(self, self._image_cb)
        else:
            self.create_subscription(Image, image_topic, self._image_cb, qos_profile_sensor_data)
        self.get_logger().info(
            f"YOLO vision node ready on '{image_topic}' (conf>={self._conf}, device={self._device})."
        )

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

        results = self._model.predict(
            frame,
            conf=self._conf,
            imgsz=self._imgsz,
            device=self._device,
            verbose=False,
        )

        if results:
            res = results[0]
            names = res.names or {}
            boxes = res.boxes
            if boxes is not None:
                for box in boxes:
                    x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                    conf = float(box.conf[0].item())
                    cls_id = int(box.cls[0].item())
                    cls_name = str(names.get(cls_id, str(cls_id))).strip().lower()

                    bw = max(0.0, x2 - x1)
                    bh = max(0.0, y2 - y1)
                    if bw <= 0.0 or bh <= 0.0:
                        continue

                    u = (x1 + x2) * 0.5
                    v = (y1 + y2) * 0.5

                    det = TargetDetection()
                    det.class_name = cls_name
                    det.confidence = conf
                    det.center_u_px = float(u)
                    det.center_v_px = float(v)
                    det.err_u_px = float(u - w * 0.5)
                    det.err_v_px = float(v - h * 0.5)
                    det.area_px = float(bw * bh)
                    det.width_px = float(bw)
                    det.height_px = float(bh)
                    det.relative_offset_body = Vector3(x=0.0, y=0.0, z=0.0)
                    out.detections.append(det)

                    color = (0, 255, 0) if cls_name == "bin" else (0, 255, 255)
                    cv2.rectangle(debug, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
                    cv2.putText(
                        debug,
                        f"{cls_name} {conf:.2f}",
                        (int(x1), max(15, int(y1) - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        color,
                        2,
                    )

        self._targets_pub.publish(out)

        now = time.perf_counter()
        dt = now - self._prev_t
        self._prev_t = now
        inst_fps = 1.0 / dt if dt > 0.0 else 0.0
        self._fps = inst_fps if self._fps == 0.0 else 0.9 * self._fps + 0.1 * inst_fps
        cv2.putText(
            debug,
            f"YOLO FPS: {self._fps:.1f}",
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )

        try:
            dbg_msg = self._bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)
        except (CvBridgeError, cv2.error):
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloVisionNode()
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
