"""Find the reference controller on the Pi with ORB or SIFT and geometric verification."""
import argparse
from pathlib import Path
import sys
from time import perf_counter
from statistics import median

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "packages"))
import cv2
import numpy as np


# Outline of the controller face in the reference photo. Excludes the dotted stand.
FACE = np.int32([(307, 481), (379, 384), (408, 371), (465, 375),
                 (535, 397), (547, 414), (478, 420), (453, 465),
                 (417, 530), (427, 607), (398, 602), (326, 538), (307, 510)])


def locate(image, detector, matcher, template_points, descriptors):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    keypoints, current = detector.detectAndCompute(gray, None)
    if current is None or len(current) < 2:
        return None, 0
    good = [a for a, b in matcher.knnMatch(descriptors, current, k=2)
            if a.distance < 0.76 * b.distance]
    # Keep one reference point per scene point.
    unique = {m.trainIdx: m for m in sorted(good, key=lambda m: -m.distance)}
    if len(unique) < 8:
        return None, 0
    src = np.float32([template_points[m.queryIdx].pt for m in unique.values()])
    dst = np.float32([keypoints[m.trainIdx].pt for m in unique.values()])
    transform, inliers = cv2.estimateAffinePartial2D(src, dst, ransacReprojThreshold=4)
    count = int(inliers.sum()) if inliers is not None else 0
    if transform is None or count < 8 or count < 0.45 * len(src):
        return None, count
    support = src[inliers.ravel().astype(bool)]
    if cv2.contourArea(cv2.convexHull(support)) < 400:
        return None, count
    corners = np.float32([[[301, 367], [552, 367], [552, 623], [301, 623]]])
    return cv2.transform(corners, transform)[0].round().astype(int), count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--method", choices=["orb", "sift"], default="orb")
    parser.add_argument("images", nargs="+", type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(4)
    orb = args.method == "orb"
    detector = cv2.ORB_create(1800) if orb else cv2.SIFT_create(1800)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING if orb else cv2.NORM_L2)
    template = cv2.imread(str(ROOT / "controller-in-20261126-132538.jpg"), 0)
    mask = np.zeros_like(template)
    cv2.fillPoly(mask, [FACE], 255)
    points, descriptors = detector.detectAndCompute(template, mask)
    for path in args.images:
        times = []
        for _ in range(6):
            start = perf_counter()
            image = cv2.imread(str(path))
            corners, count = locate(image, detector, matcher, points, descriptors)
            times.append(1000 * (perf_counter() - start))
        if corners is not None:
            cv2.polylines(image, [corners.astype(np.int32)], True, (0, 255, 0), 4)
        label = "Controller" if corners is not None else "No match"
        cv2.putText(image, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 210, 0), 2)
        cv2.imwrite(str(path.with_stem(path.stem + "-" + args.method)), image)
        print(f"{args.method} {path.name}: {label}, inliers={count}, "
              f"median={median(times):.1f} ms, range={min(times):.1f}-{max(times):.1f} ms",
              flush=True)


if __name__ == "__main__":
    main()
