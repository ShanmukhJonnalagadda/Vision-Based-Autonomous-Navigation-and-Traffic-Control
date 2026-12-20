import cv2
import numpy as np
import time

from ece625_color_identification import (
    detect_colors,
    CAMERA_URL
)

RED_MIN_AREA = 65
TOTAL_FRAMES = 30

kernel = np.ones((3, 3), np.uint8)

old_red_count = 0
new_red_count = 0
all_colors_count = 0
ready_count = 0


def improved_red(frame):

    image = cv2.resize(frame, (640, 480))

    hsv = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2HSV
    )

    mask1 = cv2.inRange(
        hsv,
        np.array([0, 140, 65]),
        np.array([10, 255, 255])
    )

    mask2 = cv2.inRange(
        hsv,
        np.array([170, 140, 65]),
        np.array([179, 255, 255])
    )

    mask = cv2.bitwise_or(mask1, mask2)

    # Original detection region.
    mask[:96, :] = 0
    mask[:, :224] = 0

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        kernel
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        kernel
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    candidates = []

    for contour in contours:

        area = cv2.contourArea(contour)

        if area < RED_MIN_AREA:
            continue

        x, y, w, h = cv2.boundingRect(contour)

        if w < 6 or h < 6:
            continue

        aspect_ratio = w / h

        extent = area / (w * h)

        # Reject elongated and irregular objects.
        if not 0.5 <= aspect_ratio <= 2.0:
            continue

        if extent < 0.45:
            continue

        candidates.append({
            "area": area,
            "bbox": [x, y, w, h],
            "center_x": x + w / 2,
            "bottom_y": y + h
        })

    if not candidates:
        return None, mask

    best = max(
        candidates,
        key=lambda item: item["area"]
    )

    return best, mask




def detect_colors_v3(frame):

    _, detected = detect_colors(frame)

    red, mask = improved_red(frame)

    detected.pop("RED", None)

    if red is not None:
        detected["RED"] = red

    annotated = cv2.resize(frame, (640, 480))

    colors = {
        "GREEN": (0, 255, 0),
        "BLUE": (255, 0, 0),
        "RED": (0, 0, 255)
    }

    for name, blob in detected.items():

        x, y, w, h = blob["bbox"]

        cv2.rectangle(
            annotated,
            (x, y),
            (x+w, y+h),
            colors[name],
            2
        )

        cv2.putText(
            annotated,
            name,
            (x, max(15, y-8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            colors[name],
            2
        )

    return annotated, detected
