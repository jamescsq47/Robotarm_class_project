"""PC bench for a default-address SEN0366; geometry can run without pyserial."""
import argparse
import csv
import math
import re
import sys
import time
from pathlib import Path

ADDRESS = 0x80
METRES = re.compile(rb"\d{3}\.\d{3,4}")


def packet(command, *args):
    body = bytes((ADDRESS, 6, command, *args))
    return body + bytes((-sum(body) & 255,))


def decode(frame):
    if len(frame) < 5 or frame[:2] != b"\x80\x06" or sum(frame) & 255:
        return None
    payload = frame[3:-1]
    if frame[2] == 0x85 and len(payload) == 1:
        return "ack", payload[0]
    if frame[2] in (0x82, 0x83):
        if METRES.fullmatch(payload):
            return ("single" if frame[2] == 0x82 else "stream"), float(payload)
        if len(payload) == 8 and payload.startswith(b"ERR"):
            return "error", payload.decode("ascii", "replace")
    return None


def reply(port, expected, timeout, log):
    deadline = time.monotonic() + timeout
    data = bytearray()
    while time.monotonic() < deadline:
        # Leave subsequent frames buffered for the next call.
        data.extend(port.read(1))
        while data:
            start = data.find(b"\x80\x06")
            if start < 0:
                data[:] = data[-1:] if data[-1:] == b"\x80" else b""
                break
            del data[:start]
            if len(data) < 3:
                break
            sizes = (5,) if data[2] == 0x85 else (11, 12)
            found = False
            for size in sizes:
                frame = bytes(data[:size])
                if len(frame) != size:
                    continue
                value = decode(frame)
                if value is None:
                    continue
                del data[:size]
                log("RX", frame, value[1])
                if value[0] == "error" and expected != "ack":
                    raise ValueError(f"Module returned {value[1]}")
                if value[0] == expected:
                    return value[1]
                found = True
                break
            if not found:
                if len(data) < max(sizes):
                    break
                del data[0]
    raise TimeoutError(f"No valid {expected} frame. Check COM, signal levels, TX/RX and power.")


def bench(port, log):
    def send(command, *args):
        frame = packet(command, *args)
        port.write(frame)
        port.flush()
        log("TX", frame, "")

    def light(on):
        send(5, int(on))
        if reply(port, "ack", 2, log) != 1:
            raise ValueError("Laser command rejected")

    print("on 开红点 | off 关红点 | one 单测 | stream 连测 6 秒 | q 退出")
    try:
        light(False)
        while True:
            cmd = input("> ").strip().lower()
            if cmd == "q":
                return
            if cmd in ("on", "off"):
                light(cmd == "on")
            elif cmd == "one":
                send(2)
                reply(port, "single", 2.5, log)
            elif cmd == "stream":
                send(3)
                end = time.monotonic() + 6
                while time.monotonic() < end:
                    reply(port, "stream", 2.5, log)
                light(False)
            else:
                print("可输入 on / off / one / stream / q")
    finally:
        try:
            light(False)
        except (OSError, TimeoutError, ValueError) as err:
            print(f"关灯未确认，请检查实物并断开模块电源。{err}", file=sys.stderr)


def points(offset, heading, car, target):
    if offset < 0 or not all(math.isfinite(v) for v in (offset, heading, *car, *target)):
        raise ValueError("Expected finite values and a nonnegative car-front offset")
    theta = math.radians(heading)
    person = (offset * math.cos(theta) - car[0], offset * math.sin(theta) - car[1])
    return person, (person[0] + target[0], person[1] + target[1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("ports")
    probe = sub.add_parser("laser")
    probe.add_argument("port")
    probe.add_argument("--log", type=Path, help="New CSV path; existing files are preserved")
    geo = sub.add_parser("points")
    geo.add_argument("--offset", required=True, type=float)
    geo.add_argument("--heading", required=True, type=float, help="degrees from magnetic north towards west")
    geo.add_argument("--car-shot", nargs=2, type=float, required=True, metavar=("N", "W"))
    geo.add_argument("--target-shot", nargs=2, type=float, required=True, metavar=("N", "W"))
    args = parser.parse_args()
    if args.action == "points":
        person, target = points(args.offset, args.heading, args.car_shot, args.target_shot)
        print("RETURN_NW_M %.3f %.3f" % person)
        print("SEARCH_NW_M %.3f %.3f" % target)
        return
    import serial
    from serial.tools import list_ports
    if args.action == "ports":
        for p in list_ports.comports():
            print(p.device, p.description)
        return
    with serial.Serial(args.port, 9600, timeout=0.05, write_timeout=1) as port:
        file = args.log.open("x", encoding="utf-8-sig", newline="") if args.log else None
        try:
            writer = csv.writer(file) if file else None
            if writer:
                writer.writerow(("time_s", "direction", "hex", "value"))
            def log(direction, frame, value):
                row = (round(time.time(), 3), direction, frame.hex(" "), value)
                print(*row)
                if writer:
                    writer.writerow(row)
                    file.flush()
            bench(port, log)
        finally:
            if file:
                file.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, EOFError, KeyboardInterrupt, ImportError) as err:
        sys.exit(f"Stopped: {err}")
