"""Find the largest compact red region in a BGR camera frame."""
import cv2


def red_region(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 135, 60), (10, 255, 255))
    mask |= cv2.inRange(hsv, (168, 135, 60), (179, 255, 255))
    # Break thin wires before filling small holes in the printed box face.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, None)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, None, iterations=2)
    _, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    best = None
    largest = 59
    for x, y, w, h, area in stats[1:]:
        if area <= largest or min(w, h) < 6:
            continue
        if max(w, h) > 3 * min(w, h) or area < 0.4 * w * h:
            continue
        largest = area
        best = tuple(map(int, (x, y, w, h)))
    return best
