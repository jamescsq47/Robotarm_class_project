"""Offline synthetic motion, detector and wire-format regression checks."""
import pathlib
import sys
import unittest
import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent / "树莓派"
sys.path.insert(0, str(ROOT))
from mission_camera import LiftCheck, packet, parse_reply
from track_red_box import BoxTracker
from mission_camera import MissionUART
from mission_preview import Viewer, encode_frame
from unittest.mock import Mock, patch
from urllib.request import urlopen
import json
import base64


class MissionCamera(unittest.TestCase):
    def setUp(self):
        self.check = LiftCheck()
        self.t = 0
        rng = np.random.default_rng(16)
        self.texture = rng.integers(0, 255, (640, 480), dtype=np.uint8)

    def frame(self, phase, rise=0, grip=0, background=0, visible=True):
        self.t += 60
        image = np.roll(self.texture, -background, axis=0).copy()
        image[:, 80:400] = 20
        y = 330-rise
        for x in (130, 310):
            image[370-grip:460-grip, x:x+40] = self.texture[370:460, x:x+40]
        image[y:y+160, 180:300] = self.texture[330:490, 180:300]
        self.record = dict(sequence=7, state="locked" if visible else "missing",
                           captured_monotonic_ms=self.t, offset_x=0, center_px=[240, y+80],
                           corners_px=[[180, y], [300, y], [300, y+160], [180, y+160]])
        return self.check.update(phase, self.record, image)

    def seed(self):
        self.assertEqual([self.frame("baseline") for _ in range(3)], [0, 0, 1])
        self.frame("pick")

    def test_uplift_and_drop(self):
        self.seed()
        for dy in range(0, 40, 2):
            proof = self.frame("lift", dy, dy)
        self.assertEqual(proof, 2)
        self.assertEqual(self.frame("verify", 40, 40), 2)
        self.assertEqual(self.frame("verify"), 0)

    def test_false_positive_rejection(self):
        for box, arm, bg, visible in [(1, 0, 0, True), (0, 1, 0, True), (1, 1, 1, True), (1, 1, 0, False)]:
            self.check = LiftCheck()
            self.seed()
            for dy in range(0, 40, 2):
                self.frame("lift", dy*box, dy*arm, dy*bg, visible)
            self.assertEqual(self.frame("verify", 40, 40), 0, (box, arm, bg, visible))

    def test_protocol(self):
        self.frame("out")
        self.assertEqual(packet(42, self.record, 100, 0), b"P1 42 7 2 0 0 120 40 0 41AC\r\n")
        self.assertEqual(packet(42, self.record, 400, 2).split()[-2], b"0")
        reply = b"S1 42 7 out BF79\r\n"
        self.assertEqual(parse_reply(reply, 65543), (42, "out"))
        self.assertIsNone(parse_reply(reply, 8))
        self.assertIsNone(parse_reply(reply.replace(b"42", b"43"), 7))

    def test_original_references(self):
        refs = [ROOT / name for name in ("red_box_reference.jpg", "red_box_reference_start.jpg")]
        for ref in refs:
            tracker = BoxTracker(*refs)
            gray = cv2.imdecode(np.frombuffer(ref.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
            _, result = tracker.update(gray, 1.0)
            self.assertIsNotNone(result, ref)

    def test_exact_uart_and_preview(self):
        self.frame("out")
        with patch("serial.Serial") as serial, patch("mission_camera.time.monotonic", return_value=.1):
            link = MissionUART("mock", center=0, hfov=48, flip=False)
            link.task = 42
            serial.return_value.read_until.return_value = b"S1 42 7 out BF79\r\n"
            link.publish(self.record, self.texture)
            self.assertEqual(self.record["uart_tx"], "P1 42 7 2 0 0 120 40 0 41AC")
            serial.return_value.write.assert_called_once_with((self.record["uart_tx"]+"\r\n").encode())
            self.assertEqual(self.record["uart_rx"], "S1 42 7 out BF79")
            self.assertTrue(self.record["ack"])
            serial.return_value.read_until.return_value = b""
            link.publish(self.record, self.texture)
            self.assertFalse(self.record["ack"])
            self.assertEqual(self.record["uart_rx"], "")
        viewer = Viewer()
        srv = viewer.serve(0)
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        url = f"http://127.0.0.1:{srv.server_port}"
        with urlopen(url, timeout=3) as response:
            self.assertIn(b"canvas", response.read())
        with urlopen(url+"/frame", timeout=3) as response:
            self.assertEqual(response.status, 204)
        raw = cv2.imencode(".jpg", self.texture)[1]
        viewer.publish(self.record, raw)
        viewer.publish(dict(self.record, sequence=8), raw)
        with urlopen(url+"/frame", timeout=3) as response:
            msg = json.load(response)
        self.assertEqual(msg["record"]["sequence"], 8)
        self.assertEqual(base64.b64decode(msg["jpeg"]), raw.tobytes())

    def test_usb_partial_and_recovery(self):
        self.frame("out")
        raw = (ROOT / "red_box_reference.jpg").read_bytes()
        line = encode_frame(self.record, raw)
        port = Mock(in_waiting=4096)
        port.read.side_effect = [b"junk\n", line[:190], line[190:]+b"\n", EOFError]
        viewer = Viewer()
        with self.assertRaises(EOFError):
            viewer.receive(port)
        self.assertEqual(viewer.latest[1:], (self.record, raw))
