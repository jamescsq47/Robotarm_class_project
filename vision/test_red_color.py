"""Check upright image coordinates and V1 signs without hardware."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "树莓派"))
from track_red_color import observe
from track_red_box import upright_points
from vision_uart import encode


class Orientation(unittest.TestCase):
    def test_mount(self):
        raw = np.zeros((480, 640, 3), np.uint8)
        raw[350:390, 100:180, 2] = 255
        record = observe(raw, 1, 1)
        self.assertLess(record["offset_x"], 0)
        self.assertEqual(record["center_px"], [109, 139])
        self.assertEqual(upright_points([139, 370], 90).tolist(), [109, 139])
        self.assertEqual(upright_points([139, 370], 270).tolist(), [370, 500])

    def test_rotated_box(self):
        upright = np.zeros((480, 640, 3), np.uint8)
        for left in (0, 90, 300, 510):
            upright.fill(0)
            upright[100:180, left:left+40, 2] = 255
            for degrees in (0, 90, 180, 270):
                raw = np.rot90(upright, degrees // 90).copy()
                record = observe(raw, 12, 1, degrees)
                self.assertEqual(record["center_px"], [left+19, 139])
                self.assertEqual(record["state"], "partial" if left == 0 else "locked")
                packet = encode(record, 1020).split()
                self.assertEqual(int(packet[3]), round((left-300)/320*1000))
                self.assertEqual(int(packet[5]), 39)

    def test_empty(self):
        self.assertEqual(observe(np.zeros((480,640,3), np.uint8), 1, 1)["state"], "missing")
