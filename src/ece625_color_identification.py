import cv2
import numpy as np
import time

CAMERA_URL = "http://127.0.0.1:8080?action=stream"

WIDTH = 640
HEIGHT = 480
MIN_AREA = 90
TEST_FRAMES = 30

COLOR_RANGES = {
    "GREEN": [
        ((38, 75, 15), (90, 255, 255))
    ],

    "BLUE": [
        ((95, 70, 30), (135, 255, 255))
    ],

    "RED": [
        ((0, 140, 65), (10, 255, 255)),
        ((170, 140, 65), (179, 255, 255))
    ]
}

DRAW_COLORS = {
    "GREEN": (0, 255, 0),
    "BLUE": (255, 0, 0),
    "RED": (0, 0, 255)
}

KERNEL = np.ones((3, 3), np.uint8)


def detect_colors(frame):

    frame = cv2.resize(frame, (WIDTH, HEIGHT))

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # Search the right-hand side of the image.
    x1 = int(WIDTH * 0.35)
    y1 = int(HEIGHT * 0.20)

    roi = hsv[y1:HEIGHT, x1:WIDTH]

    detected = {}

    for color, ranges in COLOR_RANGES.items():

        mask = np.zeros(roi.shape[:2], dtype=np.uint8)

        for lower, upper in ranges:

            partial_mask = cv2.inRange(
                roi,
                np.array(lower, dtype=np.uint8),
                np.array(upper, dtype=np.uint8)
            )

            mask = cv2.bitwise_or(mask, partial_mask)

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

        if not contours:
            continue

        contour = max(contours, key=cv2.contourArea)

        area = cv2.contourArea(contour)

        if area < MIN_AREA:
            continue

        x, y, w, h = cv2.boundingRect(contour)

        x += x1
        y += y1

        detected[color] = {
            "area": round(area, 1),
            "bbox": [x, y, w, h],
            "center_x": x + w / 2,
            "bottom_y": y + h
        }

        cv2.rectangle(
            frame,
            (x, y),
            (x + w, y + h),
            DRAW_COLORS[color],
            2
        )

        cv2.putText(
            frame,
            color,
            (x, max(20, y - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            DRAW_COLORS[color],
            2
        )

    return frame, detected


def run_test(test_name, expected):

    print("\n" + "=" * 55)
    print("TEST:", test_name)
    print("EXPECTED:", ", ".join(expected) or "NONE")
    print("=" * 55)

    input("Arrange the blocks and press ENTER: ")

    cap = cv2.VideoCapture(CAMERA_URL)

    if not cap.isOpened():
        cap.release()
        raise RuntimeError("Cannot open MasterPi camera")

    counts = {color: 0 for color in COLOR_RANGES}

    valid_frames = 0
    attempts = 0
    processed = None

    try:

        while valid_frames < TEST_FRAMES and attempts < 90:

            attempts += 1
            ret, frame = cap.read()

            if not ret:
                print("WARNING: Camera frame unavailable")
                time.sleep(0.1)
                continue

            processed, detected = detect_colors(frame)

            valid_frames += 1

            for color in detected:
                counts[color] += 1

            names = ", ".join(detected.keys()) or "NONE"

            print(
                f"Frame {valid_frames:02d}: "
                f"Detected = {names}"
            )

            for color, details in detected.items():

                print(
                    f"  {color}: "
                    f"Area={details['area']} | "
                    f"BBox={details['bbox']} | "
                    f"Bottom_Y={details['bottom_y']}"
                )

            time.sleep(0.1)

    finally:
        cap.release()

    if valid_frames != TEST_FRAMES:
        print("INCOMPLETE: Insufficient camera frames")
        return False

    print("\n===== TEST RESULTS =====")

    passed = True

    for color, count in counts.items():

        rate = 100 * count / valid_frames

        print(
            f"{color}: "
            f"{count}/{valid_frames} "
            f"({rate:.1f}%)"
        )

        if color in expected and rate < 90:
            passed = False

        if color not in expected and count > 0:
            passed = False

    filename = f"color_test_{test_name.lower()}.jpg"

    if processed is not None:
        if cv2.imwrite(filename, processed):
            print("Image saved:", filename)

    print("RESULT:", "PASS" if passed else "FAIL")

    return passed


def main():

    print("=" * 55)
    print("ECE 625 - MASTERPI COLOR IDENTIFICATION")
    print("STATIONARY CAMERA TEST")
    print("NO MOTOR COMMANDS")
    print("=" * 55)

    tests = [
        ("NO_BLOCK", []),
        ("GREEN", ["GREEN"]),
        ("BLUE", ["BLUE"]),
        ("RED", ["RED"]),
        ("ALL_COLORS", ["GREEN", "BLUE", "RED"])
    ]

    results = {}

    for name, expected in tests:
        results[name] = run_test(name, expected)

    print("\n===== FINAL SUMMARY =====")

    for name, passed in results.items():

        print(
            f"{name}: "
            f"{'PASS' if passed else 'FAIL'}"
        )

    if all(results.values()):
        print("\nCOLOR IDENTIFICATION: SUCCESS")
    else:
        print("\nCOLOR IDENTIFICATION: NEEDS CALIBRATION")


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        print("\nExperiment stopped by user")

    except Exception as error:
        print("\nERROR:", error)

