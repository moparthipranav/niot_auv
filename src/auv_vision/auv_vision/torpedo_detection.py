"""Classical colour-based detection for the red torpedo cutout panel."""

import math

import cv2
import numpy as np


def detect_torpedo_target(
    image,
    target_width_m=1.8,
    horizontal_fov=1.2,
    min_red_pixels=80,
):
    """Estimate the red panel center and range from one BGR camera frame."""
    if not math.isfinite(target_width_m) or target_width_m <= 0:
        raise ValueError('target_width_m must be a positive finite value')
    if not math.isfinite(horizontal_fov) or not 0 < horizontal_fov < math.pi:
        raise ValueError('horizontal_fov must be between 0 and pi radians')

    image_height, image_width = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    red_mask = cv2.bitwise_or(
        cv2.inRange(hsv, np.array((0, 80, 40)), np.array((15, 255, 255))),
        cv2.inRange(hsv, np.array((165, 80, 40)), np.array((179, 255, 255))),
    )
    red_mask = cv2.morphologyEx(
        red_mask, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8)
    )

    points = cv2.findNonZero(red_mask)
    if points is None or cv2.countNonZero(red_mask) < min_red_pixels:
        return None

    x, y, width, height = cv2.boundingRect(points)
    if width == 0 or height == 0:
        return None

    center_x = x + width / 2.0
    center_y = y + height / 2.0
    focal_length = image_width / (2.0 * math.tan(horizontal_fov / 2.0))
    return {
        'x': (center_x - image_width / 2.0) / (image_width / 2.0),
        'y': (center_y - image_height / 2.0) / (image_height / 2.0),
        'range': focal_length * target_width_m / width,
        'bbox': (x, y, width, height),
        'red_mask': red_mask,
    }


def annotate_torpedo_detection(image, detection):
    """Draw the detected panel extent and image-center error for debugging."""
    annotated = image.copy()
    image_height, image_width = annotated.shape[:2]
    cv2.line(
        annotated,
        (image_width // 2, 0),
        (image_width // 2, image_height),
        (255, 255, 255),
        1,
    )
    if detection is None:
        label = 'Torpedo cutout: NOT DETECTED'
    else:
        x, y, width, height = detection['bbox']
        cv2.rectangle(
            annotated, (x, y), (x + width, y + height), (0, 255, 0), 2
        )
        center = (int(x + width / 2), int(y + height / 2))
        cv2.drawMarker(
            annotated, center, (0, 255, 255), cv2.MARKER_CROSS, 18, 2
        )
        label = (
            f"Cutout x={detection['x']:.2f} "
            f"y={detection['y']:.2f} "
            f"range={detection['range']:.2f}m"
        )
    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 28), (0, 0, 0), -1)
    cv2.putText(
        annotated, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
        0.55, (0, 255, 255), 1, cv2.LINE_AA
    )
    return annotated
