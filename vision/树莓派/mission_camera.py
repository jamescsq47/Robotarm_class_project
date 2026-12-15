"""P1/S1 mission extension to the existing two-reference Pi box tracker."""
import binascii
import sys
import time

import cv2
import numpy as np

from vision_uart import VisionUART, encode


def seal(body):
    return body + f" {binascii.crc_hqx(body, 0xffff):04X}\r\n".encode("ascii")


def packet(task, record, now_ms, proof, **geometry):
    fields = encode(record, now_ms, **geometry).split()[1:-1]
    if int(fields[-1]) > 250:
        proof = 0
    return seal(b" ".join([b"P1", str(task).encode(), *fields, str(proof).encode()]))


def parse_reply(reply, sequence):
    fields = reply.split()
    if len(fields) != 5 or fields[0] != b"S1" or seal(b" ".join(fields[:-1])) != reply:
        return None
    if not fields[1].isdigit() or int(fields[1]) > 999999999 or fields[2] != str(sequence & 65535).encode():
        return None
    if fields[3] not in b"idle ready heading out near dock baseline pick lift verify home_fix back done fault".split():
        return None
    return int(fields[1]), fields[3].decode("ascii")


class LiftCheck:
    """Compare box and nearby claw features against the start of lifting."""
    def __init__(self):
        self.base = None
        self.still = self.raised = 0
        self.seed = None
        self.confirmed = False
        self.last_time = -1

    def _seed(self, gray, corners):
        # Exclude the box with a margin larger than half the LK window.
        # Side bands should include the fingertips. Far corners are a
        # camera-motion reference and must not rise with the payload.
        x, y, w, h = cv2.boundingRect(corners)
        side = np.zeros_like(gray)
        pad = max(45, w // 2)
        side[max(y, 0):max(y+h, 0), max(x-pad, 0):max(x-14, 0)] = 255
        side[max(y, 0):max(y+h, 0), max(x+w+14, 0):max(x+w+pad, 0)] = 255
        outer = np.zeros_like(gray)
        outer[:, :45] = outer[:, -45:] = 255
        outer[:, max(x-pad, 0):max(x+w+pad, 0)] = 0
        # Wide close-ups can fill both side bands. Use the upper and
        # lower corners outside the gripper's travel as a second reference.
        for rows in (slice(0, max(0, y-45)), slice(max(0, y+h+45), None)):
            outer[rows, :65] = outer[rows, -65:] = 255
        groups = [cv2.goodFeaturesToTrack(gray, 50, .01, 6, mask=mask) for mask in (side, outer)]
        if any(g is None or len(g) < 4 for g in groups):
            self.seed = None
            return
        self.seed = gray.copy(), np.concatenate(groups), len(groups[0])

    def _together(self, gray, dx, rise):
        if self.seed is None:
            return False
        start, pts, n = self.seed
        moved, valid, err = cv2.calcOpticalFlowPyrLK(start, gray, pts, None, winSize=(21, 21), maxLevel=3)
        diff = (moved - pts).reshape(-1, 2)
        ok = (valid.ravel() > 0) & (err.ravel() < 25)
        # Require several separate tracks outside the outline moving with
        # the box, plus stationary features away from the arm.
        bg = diff[n:][ok[n:]]
        if len(bg) < 4 or np.median(np.linalg.norm(bg, axis=1)) > 5:
            return False
        flank = diff[:n][ok[:n]]
        return np.sum(np.linalg.norm(flank - [dx, -rise], axis=1) < max(9, rise*.35)) >= 4

    def update(self, phase, record, gray):
        if phase not in ("baseline", "pick", "lift", "verify"):
            self.__init__()
            return 0
        stamp = record.get("captured_monotonic_ms")
        if stamp is None or stamp <= self.last_time:
            return 0
        if stamp - self.last_time > 450:
            self.still = self.raised = 0
        self.last_time = stamp
        if record["state"] not in ("locked", "partial"):
            self.still = self.raised = 0
            # Disappearance alone never produces a positive result.
            return 2 if phase == "verify" and self.confirmed else 0
        xy = np.array(record["center_px"], dtype=float)
        corners = np.array(record["corners_px"], np.int32)
        h = float(np.ptp(corners[:, 1]))
        if phase == "baseline":
            if self.base is None or np.linalg.norm(xy-self.base) > 5 or abs(h-self.height) > self.height*.1:
                self.base, self.height, self.still = xy, h, 0
            self.still += 1
            return int(self.still >= 3)
        if self.base is None:
            return 0
        dx, dy = xy - self.base
        rise = -dy
        needed = max(24, .14*self.height)
        if phase in ("pick", "lift") and abs(dy) <= 6 and abs(dx) <= 10:
            self._seed(gray, corners)
        if rise < needed * .55:
            self.confirmed = False
        if phase == "lift" and not self.confirmed:
            plausible = abs(dx) <= max(45, self.height*.4) and .55*self.height < h < 1.65*self.height
            together = plausible and rise >= needed and self._together(gray, dx, rise)
            self.raised = self.raised+1 if together else 0
            self.confirmed = self.raised >= 3
        return 2 if phase in ("lift", "verify") and self.confirmed else 0


class MissionUART(VisionUART):
    def __init__(self, device, **geometry):
        super().__init__(device, **geometry)
        self.task, self.phase = 0, "idle"
        self.check = LiftCheck()

    def publish(self, record, gray):
        proof = 0
        stamp = record.get("captured_monotonic_ms")
        if stamp is not None and 0 <= time.monotonic()*1000 - stamp <= 250:
            upright = cv2.rotate(gray, cv2.ROTATE_90_CLOCKWISE)
            proof = self.check.update(self.phase, record, upright)
        now = time.monotonic()
        data = packet(self.task, record, now*1000, proof, **self.geometry)
        self.port.write(data)
        reply = self.port.read_until(b"\n", size=128)
        result = parse_reply(reply, record["sequence"])
        if result is None:
            self.port.reset_input_buffer()
            self.failures += 1
        else:
            if result[0] != self.task:
                self.check = LiftCheck()
            self.task, self.phase = result
            self.failures = 0
        if now - self.last_report >= 1 or self.failures == 1:
            self.last_report = now
            print(f"mission {data.strip()!r} -> {reply!r}", file=sys.stderr, flush=True)
        # May start before the F407. Never resend an old observation.
        record.update(task=self.task, phase=self.phase, proof=int(data.split()[-2]), ack=result is not None,
                      uart_tx=data.decode("ascii").rstrip("\r\n"),
                      uart_rx=reply.decode("ascii", errors="replace").rstrip("\r\n"))
