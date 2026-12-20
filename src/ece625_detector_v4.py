import cv2
import numpy as np

from ece625_detector_v3 import (
    detect_colors_v3,
    CAMERA_URL
)

KERNEL = np.ones((3, 3), np.uint8)


def improved_blue(frame):

    image = cv2.resize(frame, (640, 480))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array([95, 110, 65]),
        np.array([125, 255, 255])
    )

    mask[:96, :] = 0
    mask[:, :224] = 0

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, KERNEL
    )

    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE, KERNEL
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    candidates = []

    for contour in contours:

        area = cv2.contourArea(contour)

        if area < 65:
            continue

        x, y, w, h = cv2.boundingRect(contour)

        if w < 6 or h < 6:
            continue

        aspect = w / h
        extent = area / (w * h)

        if not 0.5 <= aspect <= 2.0:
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
        return None

    return max(
        candidates,
        key=lambda item: item["area"]
    )


def detect_colors_v4(frame):

    _, detected = detect_colors_v3(frame)

    # Remove the old unreliable blue detection.
    detected.pop("BLUE", None)

    blue = improved_blue(frame)

    if blue is not None:
        detected["BLUE"] = blue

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
