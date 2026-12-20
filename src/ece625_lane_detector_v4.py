import cv2

from ece625_detector_v4 import detect_colors_v4
from ece625_lane_detector_wide import find_lane


def find_lane_v3(frame):

    frame = cv2.resize(frame, (640, 480))

    _, detected = detect_colors_v4(frame)

    cleaned = frame.copy()

    for color, blob in detected.items():

        if color not in ("GREEN", "BLUE", "RED"):
            continue

        x, y, w, h = map(int, blob["bbox"])

        margin = 2

        x1 = max(0, x - margin)
        y1 = max(0, y - margin)

        x2 = min(640, x + w + margin)
        y2 = min(480, y + h + margin)

        cleaned[y1:y2, x1:x2] = 255

    error, positions, mask = find_lane(cleaned)

    return error, positions, mask, cleaned
