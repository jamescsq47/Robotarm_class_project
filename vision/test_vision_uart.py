"""Offline checks. No camera, serial port or motor command required."""
import binascii
import io
import json
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "树莓派"))
from vision_uart import encode, forward, VisionUART
from unittest.mock import MagicMock, patch


class Protocol(unittest.TestCase):
    def test_live_pipe(self):
        line = json.dumps(dict(sequence=12, state="locked", offset_x=-0.25,
                               corners_px=[[0, 0], [0, 110], [88, 110], [88, 0]],
                               captured_monotonic_ms=60)) + "\n"
        port = MagicMock()
        port.read_until.return_value = b"OK V1 12\r\n"
        output = io.StringIO()
        with patch("serial.Serial", return_value=port), patch("vision_uart.time.monotonic", return_value=.1):
            link = VisionUART("/dev/serial0")
            forward(io.StringIO(line), link, output)
            self.assertEqual(output.getvalue(), line)
            port.write.assert_called_once_with(b"V1 12 2 -250 -64 88 40 6A52\r\n")
            self.assertEqual(link.failures, 0)
            port.read_until.return_value = b""
            with self.assertRaises(RuntimeError):
                forward(io.StringIO(line * 5), link, output)
            link.close()
            port.close.assert_called_once()

    def test_golden(self):
        record = dict(sequence=12, state="locked", offset_x=-0.25,
                      corners_px=[[0, 0], [0, 110], [88, 110], [88, 0]], captured_monotonic_ms=60)
        self.assertEqual(encode(record, 100), b"V1 12 2 -250 -64 88 40 6A52\r\n")
        self.assertEqual(encode(record, 100, flip=True).split()[3], b"250")
        self.assertEqual(encode(record, 100, center=-.25).split()[3], b"0")

    def test_lock_independent_of_latency(self):
        # The same 220 ms packet is verified by the STM32 host tests.
        demo = dict(sequence=13, state='locked', offset_x=0.25,
                    corners_px=[[0, 0], [88, 0], [88, 110], [0, 110]], captured_monotonic_ms=1000)
        self.assertEqual(encode(demo, 1220), b"V1 13 2 250 64 88 220 7BAE\r\n")
        record = dict(sequence=13, state="locked", offset_x=-0.25,
                      corners_px=[[0, 0], [0, 110], [88, 110], [88, 0]], captured_monotonic_ms=60)
        for delay in (179, 180, 181, 220, 300, 500, 999, 2000, -1):
            wire = encode(record, 60 + delay)
            expected = delay if 0 <= delay < 999 else 999
            self.assertEqual(wire.split()[2:7], [b"2", b"-250", b"-64", b"88", str(expected).encode()])
        record.update(state="partial", captured_monotonic_ms=None)
        self.assertEqual(encode(record, 500).split()[2:7], [b"1", b"-250", b"-64", b"88", b"999"])
        record.update(state="missing")
        self.assertEqual(encode(record, 500).split()[2:6], [b"0"] * 4)

    def test_two_recordings(self):
        logs = sorted((ROOT / "results").glob("*.jsonl"))
        self.assertGreaterEqual(len(logs), 2)
        for log in logs:
            counts = [0, 0, 0]
            for line in log.read_text(encoding="utf-8").splitlines():
                record = json.loads(line)
                now = (record["captured_monotonic_ms"] or 0) + (record["frame_ms"] or 999)
                wire = encode(record, now)
                payload, crc = wire.strip().rsplit(b" ", 1)
                self.assertEqual(binascii.crc_hqx(payload, 65535), int(crc, 16))
                fields = payload.split()
                self.assertEqual(len(fields), 7)
                self.assertTrue(wire.endswith(b"\r\n") and len(wire) <= 64)
                counts[int(fields[2])] += 1
            self.assertGreater(counts[2], 0)
            print(log.name, "missing, partial, locked:", counts)

    def test_reference_frame(self):
        import cv2
        import numpy as np
        from track_red_box import BoxTracker
        cv2.setNumThreads(2)
        root = ROOT / "树莓派"
        tracker = BoxTracker(root / "red_box_reference.jpg", root / "red_box_reference_start.jpg")
        image = cv2.imdecode(np.frombuffer((ROOT / "results/red-box-detection.jpg").read_bytes(),
                                           dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        # The repository screenshot is raw 1280x720, before display rotation.
        gray = cv2.resize(image[:, 160:1120], (640, 480), interpolation=cv2.INTER_AREA)
        self.assertEqual(gray.shape, (480, 640))
        mode, result = tracker.update(gray, 1.0)
        if result is None:
            mode, result = tracker.update(gray, 2.0)
        self.assertIsNotNone(result)
        self.assertEqual(tracker.update(gray, 2.1)[0], "flow")
        print("annotated frame offset", (239.5 - float(result[1][1])) / 240)


if __name__ == "__main__":
    unittest.main()
