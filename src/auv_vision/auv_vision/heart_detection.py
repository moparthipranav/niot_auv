"""Find the heart cutout and the edges of the torpedo board inside a YOLO box."""

import math

import cv2
import numpy as np


def _heart_template():
    t = np.linspace(0.0, 2.0 * math.pi, 120, endpoint=False)
    x = 16.0 * np.sin(t) ** 3
    y = -(13.0 * np.cos(t) - 5.0 * np.cos(2 * t) - 2.0 * np.cos(3 * t) - np.cos(4 * t))
    return (np.stack([x, y], axis=1) * 10.0).round().astype(np.int32).reshape(-1, 1, 2)


HEART = _heart_template()
MAX_SHAPE_DISTANCE = 0.25


def _crop(image, box, margin):
    """Return the box plus a margin (fraction of its size), and the crop's top-left corner."""
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) * margin, (y2 - y1) * margin
    left, top = max(0, int(x1 - dx)), max(0, int(y1 - dy))
    right = min(image.shape[1], int(math.ceil(x2 + dx)))
    bottom = min(image.shape[0], int(math.ceil(y2 + dy)))
    return image[top:bottom, left:right], left, top


def _masks(crop):
    """Split the crop into light and dark parts; no target colour is assumed."""
    lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB)
    for channel in cv2.split(lab):
        if np.ptp(channel) < 20:  # no contrast, so a threshold would only show noise
            continue
        channel = cv2.GaussianBlur(channel, (5, 5), 0)
        _, mask = cv2.threshold(channel, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        yield mask
        yield cv2.bitwise_not(mask)


def _is_heart(contour):
    """Match the outline to a heart, and require the notch to be at the top centre."""
    if cv2.matchShapes(HEART, contour, cv2.CONTOURS_MATCH_I1, 0.0) > MAX_SHAPE_DISTANCE:
        return False
    x, y, width, height = cv2.boundingRect(contour)
    hull = np.sort(cv2.convexHull(contour, returnPoints=False), axis=0)[::-1]
    defects = cv2.convexityDefects(contour, hull)
    if defects is None:
        return False
    _, _, deepest, depth = max(defects[:, 0], key=lambda d: d[3])
    notch_x, notch_y = contour[deepest][0]
    return (
        0.06 * height < depth / 256.0 < 0.5 * height
        and abs(notch_x - (x + width / 2.0)) < 0.2 * width
        and notch_y < y + 0.5 * height
    )


def find_heart(image, box):
    """Return the heart's (x, y, width, height) in image pixels, or None."""
    crop, left, top = _crop(image, box, 0.05)
    if min(crop.shape[:2]) < 20:
        return None
    best = None
    for mask in _masks(crop):
        contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if not 0.01 * mask.size < area < 0.7 * mask.size or min(cv2.boundingRect(contour)[2:]) < 12:
                continue
            if (best is None or area > best[0]) and _is_heart(contour):
                best = (area, cv2.boundingRect(contour))
    if best is None:
        return None
    x, y, width, height = best[1]
    return x + left, y + top, width, height


def find_board(image, box):
    """Return the board's corners (top-left, top-right, bottom-right, bottom-left), or None.

    None if the board is cut off by the image edge or does not look like a flat rectangle.
    """
    crop, left, top = _crop(image, box, 0.15)
    if min(crop.shape[:2]) < 20:
        return None
    box_area = (box[2] - box[0]) * (box[3] - box[1])
    best = None
    for mask in _masks(crop):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            hull = cv2.convexHull(contour)
            area = cv2.contourArea(hull)
            if not 0.6 * box_area < area < 1.2 * box_area or (best is not None and area <= best[0]):
                continue
            corners = cv2.approxPolyDP(hull, 0.03 * cv2.arcLength(hull, True), True)
            if len(corners) == 4 and cv2.contourArea(corners) > 0.9 * area:
                best = (area, corners.reshape(4, 2).astype(float))
    if best is None:
        return None
    corners = best[1] + (left, top)
    height, width = image.shape[:2]
    if (corners < 3).any() or (corners[:, 0] > width - 4).any() or (corners[:, 1] > height - 4).any():
        return None
    by_x = corners[np.argsort(corners[:, 0])]
    (tl, bl), (tr, br) = (side[np.argsort(side[:, 1])] for side in (by_x[:2], by_x[2:]))
    return np.array([tl, tr, br, bl])


def board_turn(corners, fx, cx):
    """Turn in radians, positive right, that would make the camera face the board squarely.

    Both side edges have the same real height, so the shorter-looking one is further away.
    The real size cancels out and is not needed.
    """
    top_left, top_right, bottom_right, bottom_left = corners
    left_height = max(1.0, bottom_left[1] - top_left[1])
    right_height = max(1.0, bottom_right[1] - top_right[1])
    left_x = (top_left[0] + bottom_left[0]) / 2.0 - cx
    right_x = (top_right[0] + bottom_right[0]) / 2.0 - cx
    deeper_on_right = fx / right_height - fx / left_height
    across = right_x / right_height - left_x / left_height
    return float(-math.atan2(deeper_on_right, across))
