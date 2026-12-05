#!/usr/bin/env python3
"""Detect the marked bin in Gazebo images and publish new-stack detections."""

import cv2
import numpy as np

from auv_interfaces.msg import TargetDetection, TargetDetectionArray
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image


class BinDropTargetDetector(Node):
    def __init__(self) -> None:
        super().__init__("bin_drop_target_detector")
        self.declare_parameter("image_topic", "/dropper/camera/image")
        self.declare_parameter("target_marker", "X")
        self.declare_parameter("camera_role", "bottom")
        self._target_marker = str(self.get_parameter("target_marker").value).upper()
        self._camera_role = str(self.get_parameter("camera_role").value).lower()
        if self._target_marker not in ("X", "O"):
            raise ValueError("target_marker must be either 'X' or 'O'")
        if self._camera_role not in ("bottom", "front"):
            raise ValueError("camera_role must be either 'bottom' or 'front'")

        self._bridge = CvBridge()
        self._detection_pub = self.create_publisher(
            TargetDetectionArray, "/vision/targets", 10
        )
        self._image_sub = self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._image_cb,
            10,
        )

    def _image_cb(self, msg: Image) -> None:
        output = TargetDetectionArray()
        output.header = msg.header
        output.image_width = msg.width
        output.image_height = msg.height

        try:
            image = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            if self._camera_role == "bottom":
                detections = [
                    detection
                    for detection in (self._detect_path(image), self._detect(image))
                    if detection is not None
                ]
            else:
                detections = self._detect_front_targets(image)
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().error(f"Bin target detection failed: {error}")
            self._detection_pub.publish(output)
            return

        output.detections.extend(detections)
        self._detection_pub.publish(output)

    def _detection_from_mask(
        self,
        class_name: str,
        mask: np.ndarray,
        confidence: float = 0.9,
    ) -> TargetDetection | None:
        points = cv2.findNonZero(mask)
        if points is None:
            return None

        x, y, width, height = cv2.boundingRect(points)
        if width == 0 or height == 0:
            return None
        moments = cv2.moments(mask)
        if moments["m00"] <= 0:
            return None

        center_u = moments["m10"] / moments["m00"]
        center_v = moments["m01"] / moments["m00"]
        result = TargetDetection()
        result.class_name = class_name
        result.confidence = confidence
        result.center_u_px = float(center_u)
        result.center_v_px = float(center_v)
        result.err_u_px = float(center_u - mask.shape[1] * 0.5)
        result.err_v_px = float(center_v - mask.shape[0] * 0.5)
        result.area_px = float(cv2.countNonZero(mask))
        return result

    def _detect_path(self, image: np.ndarray) -> TargetDetection | None:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        orange = (
            (hsv[:, :, 0] >= 5)
            & (hsv[:, :, 0] <= 25)
            & (hsv[:, :, 1] > 100)
            & (hsv[:, :, 2] > 80)
        ).astype(np.uint8) * 255
        orange = cv2.morphologyEx(
            orange,
            cv2.MORPH_CLOSE,
            cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)),
        )
        if cv2.countNonZero(orange) < 0.002 * image.shape[0] * image.shape[1]:
            return None
        return self._detection_from_mask("orange_path", orange)

    def _detect_front_targets(
        self,
        image: np.ndarray,
    ) -> list[TargetDetection]:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        masks = {
            "l_gate": (
                (hsv[:, :, 0] >= 130)
                & (hsv[:, :, 0] <= 165)
                & (hsv[:, :, 1] > 90)
                & (hsv[:, :, 2] > 50)
            ),
            "torpedo_target": (
                (hsv[:, :, 0] >= 40)
                & (hsv[:, :, 0] <= 85)
                & (hsv[:, :, 1] > 90)
                & (hsv[:, :, 2] > 50)
            ),
        }
        detections = []
        for class_name, condition in masks.items():
            mask = condition.astype(np.uint8) * 255
            mask = cv2.morphologyEx(
                mask,
                cv2.MORPH_CLOSE,
                cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)),
            )
            minimum_area = 0.003 if class_name == "l_gate" else 0.005
            if cv2.countNonZero(mask) >= minimum_area * image.shape[0] * image.shape[1]:
                detection = self._detection_from_mask(class_name, mask)
                if detection is not None:
                    detections.append(detection)

        red = (
            (
                (hsv[:, :, 0] <= 10)
                | (hsv[:, :, 0] >= 170)
            )
            & (hsv[:, :, 1] > 110)
            & (hsv[:, :, 2] > 70)
        ).astype(np.uint8) * 255
        contours, _ = cv2.findContours(
            red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        if contours:
            contour = max(contours, key=cv2.contourArea)
            if cv2.contourArea(contour) >= 0.001 * image.shape[0] * image.shape[1]:
                buoy_mask = np.zeros_like(red)
                cv2.drawContours(buoy_mask, [contour], -1, 255, -1)
                detection = self._detection_from_mask("red_buoy", buoy_mask)
                if detection is not None:
                    detections.append(detection)

        return detections

    def _detect(self, image: np.ndarray) -> TargetDetection | None:
        height, width = image.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(image, (7, 7), 0), cv2.COLOR_BGR2HSV)
        saturation = hsv[:, :, 1]
        value = hsv[:, :, 2]
        low_saturation = saturation < 80
        if int(np.count_nonzero(low_saturation)) < 100:
            return None

        threshold, _ = cv2.threshold(
            value[low_saturation].reshape(-1, 1),
            0,
            255,
            cv2.THRESH_BINARY + cv2.THRESH_OTSU,
        )
        white_mask = (
            (low_saturation & (value > max(int(threshold * 0.55), 65))).astype(
                np.uint8
            )
            * 255
        )
        white_mask = cv2.morphologyEx(
            white_mask,
            cv2.MORPH_CLOSE,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)),
        )
        white_mask = cv2.morphologyEx(
            white_mask,
            cv2.MORPH_OPEN,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)),
        )

        contours, _ = cv2.findContours(
            white_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        image_area = height * width
        candidates = []
        for contour in contours:
            if cv2.contourArea(contour) < 0.006 * image_area:
                continue
            hull = cv2.convexHull(contour)
            x, y, box_width, box_height = cv2.boundingRect(hull)
            if box_width == 0 or box_height == 0:
                continue
            aspect_ratio = box_width / box_height
            if 0.45 <= aspect_ratio <= 2.2:
                candidates.append((hull, x, y, box_width, box_height))

        red_mask = (
            (
                ((hsv[:, :, 0] < 15) | (hsv[:, :, 0] > 160))
                & (saturation > 70)
                & (value > 60)
            ).astype(np.uint8)
            * 255
        )
        for hull, x, y, box_width, box_height in sorted(
            candidates,
            key=lambda item: cv2.contourArea(item[0]),
            reverse=True,
        ):
            inside_bin = np.zeros_like(white_mask)
            cv2.drawContours(inside_bin, [hull], -1, 255, -1)
            erode_size = min(25, max(3, int(min(box_width, box_height) * 0.1) | 1))
            inside_bin = cv2.erode(
                inside_bin,
                cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE, (erode_size, erode_size)
                ),
            )
            marker_mask = cv2.bitwise_and(red_mask, inside_bin)
            marker_mask = cv2.morphologyEx(
                marker_mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)
            )

            center_x = x + box_width // 2
            center_y = y + box_height // 2
            radius = max(3, int(min(box_width, box_height) * 0.06))
            center_patch = marker_mask[
                max(0, center_y - radius) : min(height, center_y + radius + 1),
                max(0, center_x - radius) : min(width, center_x + radius + 1),
            ]
            center_fill = (
                cv2.countNonZero(center_patch) / center_patch.size
                if center_patch.size
                else 0.0
            )
            is_target_marker = (
                center_fill >= 0.08
                if self._target_marker == "X"
                else center_fill < 0.02
                and cv2.countNonZero(marker_mask) > 0.04 * cv2.contourArea(hull)
            )
            if not is_target_marker:
                continue

            moments = cv2.moments(marker_mask)
            if moments["m00"] <= 0:
                continue
            marker_x = moments["m10"] / moments["m00"]
            marker_y = moments["m01"] / moments["m00"]

            result = TargetDetection()
            result.class_name = "bin"
            result.confidence = 0.9
            result.center_u_px = float(marker_x)
            result.center_v_px = float(marker_y)
            result.err_u_px = float(marker_x - width * 0.5)
            result.err_v_px = float(marker_y - height * 0.5)
            result.area_px = float(cv2.contourArea(hull))
            return result

        return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BinDropTargetDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
