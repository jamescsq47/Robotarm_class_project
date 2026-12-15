"""Track red regions in upright coordinates. UART is opt-in."""
import argparse
import json
import sys
import threading
import time
from pathlib import Path

import cv2
from red_region import red_region
from vision_uart import VisionUART


def observe(frame, sequence, captured, rotation=90):
    if rotation:
        frame = cv2.rotate(frame, {90: cv2.ROTATE_90_CLOCKWISE,
                                   180: cv2.ROTATE_180,
                                   270: cv2.ROTATE_90_COUNTERCLOCKWISE}[rotation])
    record = dict(sequence=sequence, mode="red", state="missing", offset_x=None,
                  rotation=rotation,
                  corners_px=None, center_px=None,
                  captured_monotonic_ms=captured * 1000 if captured > 0 else None)
    box = red_region(frame)
    if box:
        x, y, w, h = box
        rows, cols = frame.shape[:2]
        left, right = x, x + w - 1
        top, bottom = y, y + h - 1
        clipped = x == 0 or y == 0 or x+w == cols or y+h == rows
        record.update(state="partial" if clipped else "locked",
                      offset_x=round((left + right - cols + 1) / cols, 4),
                      center_px=[(left+right)//2, (top+bottom)//2],
                      corners_px=[[left, top], [right, top], [right, bottom], [left, bottom]])
    return record


class LiveSender:
    """Keep only the newest observation while waiting for an ACK."""
    def __init__(self, device, hfov=48.0):
        self.device = device
        self.hfov = hfov
        self.status = "waiting"
        self.last_tx = None
        self.pending = None
        self.ready = threading.Condition()
        self.stopped = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def publish(self, record):
        with self.ready:
            self.pending = record.copy()
            self.ready.notify()

    def run(self):
        link = None
        try:
            link = VisionUART(self.device, hfov=self.hfov, failure_limit=None)
            while True:
                with self.ready:
                    self.ready.wait_for(lambda: self.stopped or self.pending is not None)
                    if self.stopped:
                        return
                    current, self.pending = self.pending, None
                fields = link.publish(current).split()
                streak = (self.last_tx["streak"] if self.last_tx else 0) + 1
                self.last_tx = dict(seq=int(fields[1]), lock=int(fields[2]), age=int(fields[6]),
                                    streak=streak if fields[2] == b"2" and not link.failures else 0)
                self.status = "no_ack" if link.failures else "ok"
        except OSError as exc:
            print(f"UART unavailable: {exc}", file=sys.stderr, flush=True)
        finally:
            self.status = "offline"
            if link:
                link.close()

    def close(self):
        with self.ready:
            self.stopped = True
            self.ready.notify()
        self.thread.join(timeout=1)


def main():
    from track_red_box import LatestFrame
    parser = argparse.ArgumentParser()
    parser.add_argument("--uart")
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--rotation", type=int, choices=(0, 90, 180, 270), default=90,
                        help="Clockwise degrees from sensor image to upright view")
    parser.add_argument("--frames", type=int, default=0, help="0 for continuous capture")
    parser.add_argument("--raw-jpeg", type=Path, help="Save last original MJPEG frame without graphics")
    parser.add_argument("--hfov", type=float, help="Horizontal field of view after rotation, in degrees")
    args = parser.parse_args()
    if args.frames < 0 or (args.raw_jpeg and not args.frames):
        parser.error("--raw-jpeg requires a positive --frames count")
    if args.hfov is not None and not 10 <= args.hfov <= 110:
        parser.error("--hfov must be between 10 and 110")
    if args.uart and args.rotation in (0, 180) and args.hfov is None:
        parser.error("Specify the calibrated landscape --hfov for UART")
    cv2.setNumThreads(2)
    camera = cv2.VideoCapture(0, cv2.CAP_V4L2)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    camera.set(cv2.CAP_PROP_FPS, 30)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    if not camera.isOpened() or not camera.set(cv2.CAP_PROP_CONVERT_RGB, 0):
        camera.release()
        raise RuntimeError("MJPEG camera unavailable")
    stream = LatestFrame(camera)
    stream.thread.start()
    link = None
    seq = 0
    try:
        if args.uart:
            link = LiveSender(args.uart, args.hfov or 48.0)
        processed = 0
        while not args.frames or processed < args.frames:
            seq, captured, jpeg = stream.next(seq)
            if seq <= 10:
                continue
            frame = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
            if frame is None or frame.shape[:2] != (480, 640):
                raise RuntimeError("Invalid camera frame")
            record = observe(frame, seq, captured, args.rotation)
            processed += 1
            if args.raw_jpeg and processed == args.frames:
                args.raw_jpeg.write_bytes(jpeg.tobytes())
            if link:
                link.publish(record)
                record["uart_status"] = link.status
                record["tx"] = link.last_tx
            record["age_ms"] = round((time.monotonic()-captured)*1000) if captured > 0 else None
            if args.preview:
                data = json.dumps(record).encode() + b"\n" + jpeg.tobytes()
                sys.stdout.buffer.write(len(data).to_bytes(4, "big") + data)
                sys.stdout.buffer.flush()
            else:
                print(json.dumps(record), flush=True)
    finally:
        stream.stopped = True
        if link:
            link.close()
        stream.thread.join(timeout=1)


if __name__ == "__main__":
    main()
