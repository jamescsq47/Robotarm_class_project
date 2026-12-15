"""Test the actual Pi detector and packets for the combined demo, without hardware."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "树莓派"))
from track_red_color import observe
from vision_uart import encode


class GotoPick(unittest.TestCase):
    def packet(self, sequence, rectangle=None):
        upright = np.zeros((640, 480, 3), np.uint8)
        if rectangle:
            x, y, w, h = rectangle
            upright[y:y+h, x:x+w, 2] = 255
        raw = np.rot90(upright).copy()
        return encode(observe(raw, sequence, 1.0), 1040)

    def test_hidden_heartbeat(self):
        # Same literal is fed to the STM32 UART2 decoder in test_robot.c.
        self.assertEqual(self.packet(14), b"V1 14 0 0 0 0 40 3587\r\n")

    def test_emerging_and_docking_across_rollover(self):
        self.assertEqual(self.packet(65534, (0, 90, 22, 55)).split()[2], b"1")
        for seq in (65535, 65536, 65537):
            fields = self.packet(seq, (145, 220, 56, 98)).split()
            self.assertEqual(int(fields[1]), seq & 0xffff)
            self.assertEqual(fields[2], b"2")
            self.assertLess(int(fields[3]), 0)
            self.assertLess(int(fields[4]), 0)
            self.assertEqual(int(fields[5]), 55)
        close = self.packet(65538, (40, 300, 400, 340))
        self.assertEqual(close.split()[1:7], [b"2", b"1", b"0", b"0", b"399", b"40"])
