"""Track the Raspberry Pi box and emit one JSON result per processed frame."""

import argparse
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np


WIDTH, HEIGHT = 640, 480
CHECK_WIDTH, CHECK_HEIGHT = 120, 90
REFERENCE_CORNERS = np.float32([[48, 18.125], [266.125, 46.875], [244.25, 211.25], [13.625, 179.375]])
START_REFERENCE_CORNERS = np.float32([[107, 17], [108, 139], [18, 139], [15, 18]])
LK = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 15, 0.03))


class LatestFrame:
    """Keep one compressed frame so reacquisition cannot build up a queue."""

    def __init__(self, camera, mission=False):
        self.camera = camera
        self.mission = mission
        self.ready = threading.Condition()
        self.frame = None
        self.sequence = 0
        self.stopped = False
        self.thread = threading.Thread(target=self.capture, daemon=True)

    def capture(self):
        try:
            while not self.stopped:
                ok, frame = self.camera.read()
                if not ok:
                    break
                received = time.monotonic()
                timestamp = self.camera.get(cv2.CAP_PROP_POS_MSEC) / 1000
                # Some V4L2 backends expose no monotonic hardware timestamp.
                # Date those frames at dequeue, before any detector work.
                if self.mission and not (0 < timestamp <= received):
                    timestamp = received
                with self.ready:
                    self.sequence += 1
                    self.frame = (self.sequence, timestamp, frame)
                    self.ready.notify()
        finally:
            with self.ready:
                self.stopped = True
                self.ready.notify()
            self.camera.release()

    def next(self, sequence):
        with self.ready:
            if self.ready.wait_for(lambda: self.sequence > sequence or self.stopped, 3):
                if self.sequence > sequence:
                    return self.frame
        raise RuntimeError("Camera stopped delivering frames")


class BoxTracker:
    def __init__(self, reference_path, start_reference_path=None):
        self.corners = REFERENCE_CORNERS
        self.check_corners = np.float32([
            [0, 0], [CHECK_WIDTH - 1, 0], [CHECK_WIDTH - 1, CHECK_HEIGHT - 1], [0, CHECK_HEIGHT - 1]
        ])
        self.valid_pixels = np.ones((HEIGHT, WIDTH), dtype=np.uint8)
        self.detector = cv2.SIFT_create(nfeatures=500, contrastThreshold=0.025)
        self.references = [self.prepare_reference(reference_path, self.corners)]
        if start_reference_path is not None:
            self.references.append(self.prepare_reference(start_reference_path, START_REFERENCE_CORNERS))
        self.matcher = cv2.BFMatcher(cv2.NORM_L2)
        self.state = None
        self.next_search = 0.0
        self.full_search = False

    def prepare_reference(self, path, corners):
        reference = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
        if reference is None:
            raise ValueError(f"Cannot read the box reference: {path}")
        features, descriptors = self.detector.detectAndCompute(reference, self.box_mask(reference, corners))
        if descriptors is None:
            raise ValueError(f"The box reference has no usable features: {path}")
        model_transform = cv2.getPerspectiveTransform(corners, self.corners)
        points = np.float32([point.pt for point in features]).reshape(1, -1, 2)
        points = cv2.perspectiveTransform(points, model_transform)[0]
        check_transform = cv2.getPerspectiveTransform(corners, self.check_corners)
        appearance = self.detail(cv2.warpPerspective(reference, check_transform, (CHECK_WIDTH, CHECK_HEIGHT)))
        return points, descriptors, appearance[4:-4, 4:-4]

    @staticmethod
    def detail(patch):
        smooth = cv2.GaussianBlur(patch, (7, 7), 0)
        return patch.astype(np.float32) - smooth

    @staticmethod
    def box_mask(gray, quad):
        mask = np.zeros_like(gray)
        cv2.fillConvexPoly(mask, np.round(quad).astype(np.int32), 255)
        return cv2.erode(mask, np.ones((9, 9), dtype=np.uint8))

    def locate(self, gray, source, destination):
        if len(source) < 12:
            return None
        transform, mask = cv2.findHomography(source, destination, cv2.RANSAC, 2.5)
        if transform is None:
            return None
        inliers = mask.ravel().astype(bool)
        if inliers.sum() < max(12, 0.45 * len(source)):
            return None
        coverage = cv2.contourArea(cv2.convexHull(source[inliers])) / cv2.contourArea(self.corners)
        if coverage < 0.12:
            return None
        quad = cv2.perspectiveTransform(self.corners[None], transform)[0]
        if not np.isfinite(quad).all() or not cv2.isContourConvex(quad):
            return None
        area = cv2.contourArea(quad, oriented=True)
        if not 1400 < area < 0.90 * WIDTH * HEIGHT:
            return None
        projection = cv2.getPerspectiveTransform(quad, self.check_corners)
        pixels = cv2.warpPerspective(self.valid_pixels, projection, (CHECK_WIDTH, CHECK_HEIGHT))
        visible = pixels[4:-4, 4:-4].astype(bool)
        if visible.mean() < 0.55:
            return None
        patch = cv2.warpPerspective(gray, projection, (CHECK_WIDTH, CHECK_HEIGHT))
        # Keep masked pixels as explicit 2-D columns for OpenCV 5.
        observed = self.detail(patch)[4:-4, 4:-4][visible].reshape(-1, 1)
        if not any(
            cv2.matchTemplate(observed, expected[visible].reshape(-1, 1), cv2.TM_CCOEFF_NORMED)[0, 0] >= 0.32
            for _, _, expected in self.references
        ):
            return None
        center = cv2.perspectiveTransform(self.corners.mean(axis=0).reshape(1, 1, 2), transform)[0, 0]
        if not (0 <= center[0] < WIDTH and 0 <= center[1] < HEIGHT):
            return None
        return quad, center, transform, inliers

    def detect(self, gray, scale):
        search = gray if scale == 1 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        points, descriptors = self.detector.detectAndCompute(search, None)
        if descriptors is None or len(descriptors) < 2:
            return None
        for reference_points, reference_descriptors, _ in self.references:
            pairs = self.matcher.knnMatch(reference_descriptors, descriptors, k=2)
            matches = [near for near, far in pairs if near.distance < 0.78 * far.distance]
            if len(matches) >= 12:
                source = reference_points[[match.queryIdx for match in matches]]
                destination = np.float32([points[match.trainIdx].pt for match in matches]) / scale
                result = self.locate(gray, source, destination)
                if result is not None:
                    return result
        return None

    def follow(self, gray):
        previous, anchors, points, quad = self.state
        left, top, width, height = cv2.boundingRect(quad)
        left, right = max(0, left - 45), min(WIDTH, left + width + 45)
        top, bottom = max(0, top - 45), min(HEIGHT, top + height + 45)
        origin = np.float32([left, top])
        previous_roi, current_roi = previous[top:bottom, left:right], gray[top:bottom, left:right]
        relative = points - origin
        moved, forward, _ = cv2.calcOpticalFlowPyrLK(previous_roi, current_roi, relative, None, **LK)
        forward = forward.ravel().astype(bool)
        moved = moved[forward]
        if len(moved) < 12:
            return None
        returned, backward, _ = cv2.calcOpticalFlowPyrLK(current_roi, previous_roi, moved, None, **LK)
        consistent = backward.ravel().astype(bool) & (np.linalg.norm(returned - relative[forward], axis=2).ravel() < 1.3)
        anchors = anchors[forward][consistent]
        points = moved[consistent] + origin
        result = self.locate(gray, anchors, points.reshape(-1, 2))
        if result is None:
            return None
        inliers = result[3]
        if inliers.sum() >= 24:
            self.state = gray, anchors[inliers], points[inliers], result[0]
        else:
            self.set_tracking_points(gray, result)
        return result

    def update(self, gray, now):
        if self.state is not None:
            result = self.follow(gray)
            if result is not None:
                return "flow", result
            self.state = None
            return "lost", None
        if now < self.next_search:
            return "searching", None
        scale = 1 if self.full_search else 0.625
        result = self.detect(gray, scale)
        if result is None:
            self.full_search = not self.full_search
            self.next_search = time.monotonic() + 0.10
            return "searching", None
        self.full_search = False
        self.set_tracking_points(gray, result)
        return "detected", result

    def set_tracking_points(self, gray, result):
        self.state = None
        quad, _, transform, _ = result
        mask = self.box_mask(gray, quad)
        points = cv2.goodFeaturesToTrack(gray, maxCorners=42, qualityLevel=0.02, minDistance=6, mask=mask)
        if points is not None and len(points) >= 12:
            anchors = cv2.perspectiveTransform(points, np.linalg.inv(transform)).reshape(-1, 2)
            self.state = gray, anchors, points, quad


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, help="Use a single custom reference")
    parser.add_argument("--fps", type=int, choices=(30, 60), default=30)
    parser.add_argument("--frames", type=int, default=0, help="Stop after this many processed frames")
    parser.add_argument("--jpeg", type=Path, help="Save the final processed frame with its own result")
    parser.add_argument("--uart", help="Send observations to STM32, e.g. /dev/serial0")
    parser.add_argument("--mission", action="store_true", help="Use P1/S1 and verify box lift")
    parser.add_argument("--preview", nargs="?", type=int, const=8765, help="Read-only localhost HTTP port")
    parser.add_argument("--debug-usb", help="Separate Pi USB serial mirror, e.g. /dev/ttyUSB0")
    parser.add_argument("--debug-baud", type=int, default=921600)
    parser.add_argument("--quiet", action="store_true", help="Disable per-frame stdout JSON")
    parser.add_argument("--center", type=float, default=0.0, help="Calibrated offset_x at the gripper center")
    parser.add_argument("--hfov", type=float, default=48.0, help="Horizontal FOV after rotation, degrees")
    parser.add_argument("--flip", action="store_true", help="Invert left/right for a mirrored installation")
    args = parser.parse_args()
    if args.preview is not None and not 1 <= args.preview <= 65535:
        parser.error("Expected --preview port between 1 and 65535")
    if args.debug_usb:
        device = Path(args.debug_usb).resolve()
        if (not str(device).startswith(("/dev/ttyUSB", "/dev/ttyACM", "/dev/ttyGS")) or
                device == Path(args.uart or "/dev/serial0").resolve() or args.debug_baud <= 0):
            parser.error("Use a separate USB serial device, never the STM32 UART")
    if not -0.5 <= args.center <= 0.5 or not 10 <= args.hfov <= 110:
        parser.error("Expected --center in [-0.5,0.5] and --hfov in [10,110]")
    if args.frames < 0 or (args.jpeg and not args.frames):
        parser.error("--frames must be positive when saving a JPEG")

    cv2.setNumThreads(2)
    reference = Path(__file__).with_name("red_box_reference.jpg")
    start_reference = reference.with_name("red_box_reference_start.jpg")
    tracker = BoxTracker(args.reference) if args.reference else BoxTracker(reference, start_reference)
    camera = cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise RuntimeError("Could not open /dev/video0")
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    camera.set(cv2.CAP_PROP_FPS, args.fps)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    if not camera.set(cv2.CAP_PROP_CONVERT_RGB, 0):
        camera.release()
        raise RuntimeError("The camera needs to provide compressed MJPEG frames")
    stream = LatestFrame(camera, mission=args.mission)
    stream.thread.start()

    sequence = 0
    processed = 0
    link = None
    viewer = None
    try:
        if args.mission:
            from mission_camera import MissionUART
            link = MissionUART(args.uart or "/dev/serial0", center=args.center, hfov=args.hfov, flip=args.flip)
        elif args.uart:
            from vision_uart import VisionUART
            link = VisionUART(args.uart, center=args.center, hfov=args.hfov, flip=args.flip)
        if args.preview or args.debug_usb:
            from mission_preview import start
            viewer = start(args)
        while not args.frames or processed < args.frames:
            sequence, captured_at, frame = stream.next(sequence)
            if sequence <= max(6, args.fps // 3):
                continue
            started = time.monotonic()
            gray = cv2.imdecode(frame, cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.shape != (HEIGHT, WIDTH):
                raise RuntimeError("Expected a 640 x 480 MJPEG frame from /dev/video0")
            mode, result = tracker.update(gray, started)
            finished = time.monotonic()
            latency = (finished - captured_at) * 1000
            record = {
                "sequence": sequence, "mode": mode, "state": "missing", "offset_x": None,
                "center_px": None, "corners_px": None,
                "captured_monotonic_ms": round(captured_at * 1000, 2) if captured_at > 0 else None,
                "vision_ms": round((finished - started) * 1000, 2),
                "frame_ms": round(latency, 2) if 0 <= latency < 2000 else None,
            }
            overlay = None
            if args.jpeg and processed + 1 == args.frames:
                overlay = cv2.rotate(cv2.imdecode(frame, cv2.IMREAD_COLOR), cv2.ROTATE_90_CLOCKWISE)
            if result is not None:
                quad, center, _, _ = result
                oriented = np.column_stack((HEIGHT - 1 - quad[:, 1], quad[:, 0]))
                clipped = np.any(quad < 0) or np.any(quad >= [WIDTH, HEIGHT])
                offset = (HEIGHT - 1 - center[1] - (HEIGHT - 1) / 2) / (HEIGHT / 2)
                points = np.round(oriented).astype(np.int32)
                center_px = np.round([HEIGHT - 1 - center[1], center[0]]).astype(np.int32)
                record.update(
                    state="partial" if clipped else "locked", offset_x=round(float(offset), 4),
                    center_px=center_px.tolist(), corners_px=points.tolist(),
                )
                if overlay is not None:
                    color = (0, 160, 255) if clipped else (30, 245, 55)
                    cv2.polylines(overlay, [points], True, color, 4, cv2.LINE_AA)
            if args.mission:
                link.publish(record, gray)
            elif link is not None:
                link.publish(record)
            if viewer is not None:
                viewer.publish(record, frame)
            if not args.quiet:
                print(json.dumps(record), flush=True)
            if overlay is not None:
                cv2.line(overlay, (HEIGHT // 2, 0), (HEIGHT // 2, WIDTH - 1), (240, 240, 240), 2)
                status = f"{record['state']}   x={record['offset_x']}"
                cv2.putText(overlay, status, (12, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (20, 255, 80), 2)
                saved, encoded = cv2.imencode(".jpg", overlay)
                if not saved:
                    raise RuntimeError(f"Could not write {args.jpeg}")
                args.jpeg.write_bytes(encoded.tobytes())
            processed += 1
    except KeyboardInterrupt:
        pass
    finally:
        stream.stopped = True
        stream.thread.join(timeout=1)
        if link is not None:
            link.close()


if __name__ == "__main__":
    main()
