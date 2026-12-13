"""Offline checks for the frames and geometry used by the bench instructions."""
import io
import unittest

from bench import decode, packet, points, reply


class BenchChecks(unittest.TestCase):
    def test_vendor_commands(self):
        for args, hex_frame in [
            ((5, 1), "80 06 05 01 74"), ((5, 0), "80 06 05 00 75"),
            ((2,), "80 06 02 78"), ((3,), "80 06 03 77"),
        ]:
            self.assertEqual(packet(*args), bytes.fromhex(hex_frame))

    def test_replies_recover_from_noise_and_keep_next_frame(self):
        good = packet(0x83, *b"001.235")
        damaged = good[:-1] + bytes([good[-1] ^ 1])
        port = io.BytesIO(b"noise" + damaged + good + packet(0x83, *b"002.4000"))
        self.assertEqual(reply(port, "stream", 0.5, lambda *args: None), 1.235)
        self.assertEqual(reply(port, "stream", 0.5, lambda *args: None), 2.4)

    def test_nonnumeric_error_and_ack(self):
        self.assertIsNone(decode(packet(0x83, *b"00A.200")))
        self.assertEqual(decode(packet(0x85, 1)), ("ack", 1))
        with self.assertRaisesRegex(ValueError, "ERR"):
            reply(io.BytesIO(packet(0x82, *b"ERR---12")), "single", 0.5, lambda *args: None)

    def test_map_axes(self):
        self.assertEqual(points(0.2, 0, (1, 0), (0, 2)), ((-0.8, 0), (-0.8, 2)))
        person, target = points(0.2, 90, (0, 1), (2, 0))
        for actual, expected in zip((*person, *target), (0, -0.8, 2, -0.8)):
            self.assertAlmostEqual(actual, expected)


if __name__ == "__main__":
    unittest.main()
