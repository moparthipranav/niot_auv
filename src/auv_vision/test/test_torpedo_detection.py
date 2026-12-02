import math
import unittest

import numpy as np

from auv_vision.torpedo_detection import detect_torpedo_target


class TestTorpedoDetection(unittest.TestCase):
    def test_detects_red_panel_offset_from_image_center(self):
        image = np.zeros((240, 320, 3), dtype=np.uint8)
        image[50:150, 40:120] = (0, 0, 255)

        detection = detect_torpedo_target(image)

        self.assertIsNotNone(detection)
        self.assertAlmostEqual(detection['x'], -0.5)
        self.assertAlmostEqual(detection['y'], -1.0 / 6.0)
        expected_fx = 320 / (2 * math.tan(1.2 / 2))
        self.assertAlmostEqual(
            detection['range'], expected_fx * 1.8 / 80
        )

    def test_no_red_panel_returns_no_detection(self):
        image = np.zeros((240, 320, 3), dtype=np.uint8)

        self.assertIsNone(detect_torpedo_target(image))


if __name__ == '__main__':
    unittest.main()
