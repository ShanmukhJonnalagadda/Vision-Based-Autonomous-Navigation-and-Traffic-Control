"""Synthetic offline checks, independent of any robot services."""
import unittest
import numpy as np
from ece625_lane_detector_wide import find_lane


def scene(dx=0, width=17, color=0):
    frame = np.full((480, 640, 3), 255, np.uint8)
    for y in range(300, 421):
        x = round(425 + 0.56 * (y - 400)) + dx
        frame[y, x-width//2:x-width//2+width] = color
    return frame


class TestRecovery(unittest.TestCase):
    def test_center(self):
        error, points, mask = find_lane(scene())
        self.assertEqual(error, 0)
        self.assertEqual(points[400], 425)
        self.assertEqual(mask.shape, (480, 640))
        self.assertEqual(mask.dtype, np.uint8)

    def test_offsets(self):
        for dx in (-15, 13, 90):
            self.assertEqual(find_lane(scene(dx))[0], dx)

    def test_blank(self):
        self.assertIsNone(find_lane(scene(color=255))[0])

    def test_bright_blue(self):
        self.assertIsNone(find_lane(scene(color=(255, 0, 0)))[0])

    def test_missing_near(self):
        image = scene()
        image[390:] = 255
        self.assertIsNone(find_lane(image)[0])

    def test_missing_support(self):
        image = scene()
        image[:360] = 255
        self.assertIsNone(find_lane(image)[0])

    def test_ambiguous(self):
        self.assertIsNone(find_lane(np.minimum(scene(), scene(50)))[0])

    def test_boundary(self):
        self.assertIsNone(find_lane(scene(108))[0])

    def test_width(self):
        for width in (4, 120):
            self.assertIsNone(find_lane(scene(width=width))[0])

    def test_wrong_size(self):
        with self.assertRaises(ValueError):
            find_lane(scene()[:240])


if __name__ == "__main__":
    unittest.main()
