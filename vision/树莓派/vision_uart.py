"""One fresh camera measurement per request. No motor commands on this link."""
import argparse
import binascii
import json
import math
import sys
import time


def encode(record, now_ms, *, center=0.0, hfov=48.0, flip=False):
    """Return an ASCII frame, signed right positive in the upright image."""
    seq = int(record["sequence"]) & 0xffff
    captured = record.get("captured_monotonic_ms")
    age = now_ms - captured if captured is not None else math.inf
    state = {"locked": 2, "partial": 1}.get(record.get("state"), 0)
    err = bearing = width = 0
    # Report the detector's state independently of image latency. The MCU
    # checks freshness. V1 reserves 999 for unknown or saturated age.
    age = min(999, round(age)) if math.isfinite(age) and age >= 0 else 999
    if state:
        x = float(record["offset_x"])
        xs = [p[0] for p in record["corners_px"]]
        span = round(max(xs) - min(xs))
        if len(xs) != 4 or not -1 <= x <= 1 or not 1 <= span <= 960:
            state = 0
        else:
            # center is measured in the original, rotated tracker's coordinates.
            x = (x - center) * (-1 if flip else 1)
            err = round(x * 1000)
            bearing = round(math.degrees(math.atan(x * math.tan(math.radians(hfov / 2)))) * 10)
            width = span
    body = f"V1 {seq} {state} {err} {bearing} {width} {age}".encode("ascii")
    return body + f" {binascii.crc_hqx(body, 0xffff):04X}\r\n".encode("ascii")


class VisionUART:
    def __init__(self, device, *, failure_limit=5, **geometry):
        import serial
        self.port = serial.Serial(device, 115200, timeout=0.09, write_timeout=0.08, exclusive=True)
        self.port.reset_input_buffer()
        self.geometry = geometry
        self.last_report = -math.inf
        self.failures = 0
        self.failure_limit = failure_limit

    def publish(self, record):
        now = time.monotonic()
        packet = encode(record, now * 1000, **self.geometry)
        self.port.write(packet)
        # Never retransmit old bearings. Only one frame can be in flight.
        reply = self.port.read_until(b"\n", size=128).strip()
        expected = b"OK V1 " + packet.split()[1]
        if reply != expected:
            self.port.reset_input_buffer()
            self.failures += 1
        else:
            self.failures = 0
        if now - self.last_report >= 1 or self.failures == 1:
            self.last_report = now
            print(f"uart {packet.strip()!r} -> {reply!r}", file=sys.stderr, flush=True)
        if self.failure_limit is not None and self.failures >= self.failure_limit:
            raise RuntimeError("Five missing or invalid STM32 acknowledgements; check USART2 and firmware")
        return packet

    def close(self):
        self.port.close()


def forward(lines, link, output):
    """Pipe the original Pi tracker's JSONL through unchanged for its viewer."""
    for line in lines:
        if line.strip():
            link.publish(json.loads(line))
            output.write(line)
            output.flush()


def main():
    parser = argparse.ArgumentParser(description="Forward live track_red_box.py JSONL on the Pi to STM32")
    parser.add_argument("--uart", default="/dev/serial0")
    parser.add_argument("--center", type=float, default=0.0)
    parser.add_argument("--hfov", type=float, default=48.0)
    parser.add_argument("--flip", action="store_true")
    args = parser.parse_args()
    if not -0.5 <= args.center <= 0.5 or not 10 <= args.hfov <= 110:
        parser.error("Expected --center in [-0.5,0.5] and --hfov in [10,110]")
    link = VisionUART(args.uart, center=args.center, hfov=args.hfov, flip=args.flip)
    try:
        forward(sys.stdin, link, sys.stdout)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()
