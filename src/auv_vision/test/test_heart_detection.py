"""Heart and board-angle detection on rendered views of a board seen at an angle."""
import math

import cv2
import numpy as np
import pytest

from auv_vision.heart_detection import HEART, board_turn, find_board, find_heart

F, CX, CY = 620.5, 320.0, 240.0
BOARD_M = 0.6


def board_texture(shape='heart', board=(40, 40, 200), hole=(120, 90, 30)):
    texture = np.full((600, 600, 3), board, np.uint8)
    if shape == 'heart':
        cv2.fillPoly(texture, [(HEART * 0.8).astype(np.int32) + (300, 300)], hole)
    elif shape == 'upside_down':
        cv2.fillPoly(texture, [(HEART * -0.8).astype(np.int32) + (300, 300)], hole)
    elif shape == 'circle':
        cv2.circle(texture, (300, 300), 130, hole, -1)
    elif shape == 'square':
        cv2.rectangle(texture, (170, 170), (430, 430), hole, -1)
    return texture


def render(turn_deg=0.0, distance=1.5, right=0.0, texture=None, background=(120, 90, 30)):
    """Show the board; turn_deg > 0 means the vehicle must turn right to be square to it."""
    texture = board_texture() if texture is None else texture
    half = BOARD_M / 2.0
    angle = math.radians(turn_deg)
    pixels = []
    for x, y in ((-half, -half), (half, -half), (half, half), (-half, half)):
        depth = distance - x * math.sin(angle)  # right side nearer when a right turn is needed
        pixels.append((CX + F * (right + x * math.cos(angle)) / depth, CY + F * y / depth))
    pixels = np.array(pixels, np.float32)
    corners = np.array([(0, 0), (600, 0), (600, 600), (0, 600)], np.float32)
    image = np.full((480, 640, 3), background, np.uint8)
    cv2.warpPerspective(
        texture, cv2.getPerspectiveTransform(corners, pixels), (640, 480),
        dst=image, borderMode=cv2.BORDER_TRANSPARENT,
    )
    noise = np.random.default_rng(1).normal(0, 6, image.shape)
    image = cv2.GaussianBlur(np.clip(image + noise, 0, 255).astype(np.uint8), (3, 3), 0)
    return image, (*pixels.min(axis=0), *pixels.max(axis=0))


@pytest.mark.parametrize('turn', [-25, 0, 25])
@pytest.mark.parametrize('distance', [1.2, 2.5])
def test_finds_the_heart_centre(turn, distance):
    image, box = render(turn, distance, right=0.1)
    x, y, width, height = find_heart(image, box)
    assert x + width / 2 == pytest.approx(CX + F * 0.1 / distance, abs=8)
    assert y + height / 2 == pytest.approx(CY, abs=10)


@pytest.mark.parametrize('shape', ['upside_down', 'circle', 'square', 'none'])
def test_other_shapes_are_not_hearts(shape):
    image, box = render(texture=board_texture(shape))
    assert find_heart(image, box) is None


def test_works_for_a_light_board_too():
    texture = board_texture(board=(230, 230, 230), hole=(40, 30, 20))
    assert find_heart(*render(texture=texture)) is not None


@pytest.mark.parametrize('turn', [-25, -10, 0, 10, 25])
def test_board_turn_angle_and_direction(turn):
    image, box = render(turn, right=0.1)
    measured = math.degrees(board_turn(find_board(image, box), F, CX))
    assert measured == pytest.approx(turn, abs=5.0)


def test_board_cut_off_by_the_image_has_no_angle():
    image, box = render(right=0.6)
    assert find_board(image, np.clip(box, 0, (640, 480, 640, 480))) is None
