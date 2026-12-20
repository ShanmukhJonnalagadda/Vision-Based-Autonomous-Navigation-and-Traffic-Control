import cv2
import numpy as np
import math
import time
import csv
import subprocess

from datetime import datetime
from ece625_phase1_motion_test import stop
from ece625_lane_detector_v4 import find_lane_v3
from ece625_detector_v4 import detect_colors_v4

URL = "http://127.0.0.1:8080/?action=snapshot"

REFERENCE = 425.0
TOLERANCE = 10.0
KP = 0.15

MIN_LATERAL = 23.0
MAX_LATERAL = 25.0
MAX_ERROR = 60.0

NORMAL = 40.0
SLOW = 30.0

BLUE_START = 350.0
BLUE_END = 390.0

RED_START = 390.0
RED_STOP = 425.0

MIN_FORWARD = 20.0

ROWS = (320, 340, 350, 360, 370, 400)

LOG = (
    "ece625_integrated_v22_dryrun_"
    + datetime.now().strftime("%Y%m%d_%H%M%S")
    + ".csv"
)


def clip(x):
    return max(0.0, min(1.0, x))


def lateral_control(error):

    if abs(error) <= TOLERANCE:
        return 0.0

    magnitude = min(
        MAX_LATERAL,
        MIN_LATERAL
        + KP * (abs(error) - TOLERANCE)
    )

    return math.copysign(magnitude, error)


class TrafficController:

    def __init__(self):

        self.state = "WAIT_GREEN"
        self.confirmation = 0
        self.blue_complete = False
        self.red_approach = False
        self.speed = 0.0

    def halt(self, reason):

        self.state = "STOPPED"
        self.speed = 0.0

        return 0.0, reason

    def update(self, found):

        if self.state == "STOPPED":
            return 0.0, "Stop latched"

        g = found.get("GREEN")
        b = found.get("BLUE")
        r = found.get("RED")

        if r is not None and r >= RED_STOP:

            return self.halt(
                "Red stopping threshold"
            )

        if self.state == "WAIT_GREEN":

            ordered = (
                g is not None
                and b is not None
                and r is not None
                and g > b + 5
                and b > r + 5
            )

            if ordered:
                self.confirmation += 1
            else:
                self.confirmation = 0

            if self.confirmation < 3:
                return 0.0, "Confirming arrangement"

            self.speed = NORMAL
            self.state = "NORMAL"

        if r is None:
            return self.halt("Red marker lost")

        target = NORMAL
        state = "NORMAL"
        reason = "Normal traffic speed"

        if not self.blue_complete:

            if b is None:
                return self.halt("Blue marker lost")

            ratio = clip(
                (b - BLUE_START)
                / (BLUE_END - BLUE_START)
            )

            target = NORMAL - (
                NORMAL - SLOW
            ) * ratio

            if b >= BLUE_END:

                self.blue_complete = True
                target = SLOW
                state = "SLOW"
                reason = "Blue slowdown complete"

            elif b >= BLUE_START:

                state = "BLUE_APPROACH"
                reason = "Blue proportional slowdown"

        else:

            target = SLOW
            state = "SLOW"
            reason = "Reduced traffic speed"

        if r >= RED_START:
            self.red_approach = True

        if self.red_approach:

            ratio = clip(
                (r - RED_START)
                / (RED_STOP - RED_START)
            )

            target = min(
                target,
                SLOW * (1.0 - ratio)
            )

            state = "RED_APPROACH"
            reason = "Red proportional deceleration"

            if target < MIN_FORWARD:

                return self.halt(
                    "Red low-duty safety cutoff"
                )

        self.speed = min(self.speed, target)
        self.state = state

        return self.speed, reason


def decision(error, speed):

    if speed <= 0:
        return "STOP", 0.0, 0.0

    if error is None:
        return "STOP", 0.0, 0.0

    if abs(error) > MAX_ERROR:
        return "STOP", 0.0, 0.0

    if abs(error) > TOLERANCE:

        return (
            "CORRECT",
            lateral_control(error),
            0.0
        )

    return "FORWARD", 0.0, speed


def self_test():

    c = TrafficController()

    initial = {
        "GREEN": 362,
        "BLUE": 300,
        "RED": 272
    }

    assert c.update(initial)[0] == 0
    assert c.update(initial)[0] == 0
    assert c.update(initial)[0] == 40

    assert c.update({
        "BLUE": 370,
        "RED": 285
    })[0] == 35

    assert c.update({
        "BLUE": 390,
        "RED": 300
    })[0] == 30

    assert c.update({
        "RED": 395.8333333333333
    })[0] > 24.99

    assert c.update({
        "RED": 425
    })[0] == 0

    assert c.update(initial)[0] == 0

    assert decision(5, 40) == (
        "FORWARD", 0.0, 40
    )

    action, ux, uy = decision(25, 40)

    assert action == "CORRECT"
    assert ux > 0 and uy == 0

    assert decision(-25, 0) == (
        "STOP", 0.0, 0.0
    )

    assert decision(None, 40) == (
        "STOP", 0.0, 0.0
    )

    loss = TrafficController()

    for _ in range(3):
        loss.update(initial)

    assert loss.update({
        "BLUE": 350
    })[0] == 0

    print("TRAFFIC 40-30-0 SELF-TEST: PASS")
    print("LANE CORRECTION SELF-TEST: PASS")
    print("STOP PRIORITY SELF-TEST: PASS")
    print("MARKER LOSS SELF-TEST: PASS")


def capture():

    data = subprocess.check_output([
        "curl",
        "--max-time", "3",
        "-fsS",
        URL
    ], timeout=4)

    frame = cv2.imdecode(
        np.frombuffer(data, np.uint8),
        cv2.IMREAD_COLOR
    )

    if frame is None:
        raise RuntimeError("Camera failure")

    return cv2.resize(frame, (640, 480))



def perceive(frame):

    error, positions, mask, cleaned = find_lane_v3(frame)

    annotated, detected = detect_colors_v4(frame)

    found = {
        color: float(blob["bottom_y"])
        for color, blob in detected.items()
    }

    cv2.line(
        annotated,
        (int(REFERENCE), 280),
        (int(REFERENCE), 460),
        (0, 255, 255),
        2
    )

    for y, x in positions.items():

        if x is not None:

            cv2.circle(
                annotated,
                (int(x), y),
                4,
                (0, 255, 0),
                -1
            )

    return error, found, annotated


def main():

    print("=" * 45)
    print("ECE625 V22 INTEGRATED AUTONOMOUS SYSTEM")
    print("LANE FOLLOWING + TRAFFIC CONTROL")
    print("DRY RUN ONLY")
    print("=" * 45)

    print("INITIAL STOP:", stop())

    try:

        self_test()

        controller = TrafficController()

        with open(LOG, "w", newline="") as f:

            writer = csv.writer(f)

            writer.writerow([
                "frame",
                "lane_error",
                "green_y",
                "blue_y",
                "red_y",
                "traffic_state",
                "traffic_speed",
                "action",
                "ux",
                "uy",
                "reason"
            ])

            for i in range(10):

                frame = capture()

                error, found, annotated = (
                    perceive(frame)
                )

                speed, reason = (
                    controller.update(found)
                )

                action, ux, uy = decision(
                    error, speed
                )

                if (
                    error is None
                    or abs(error) > MAX_ERROR
                ):

                    speed, reason = controller.halt(
                        "Unsafe lane measurement"
                    )

                    action, ux, uy = (
                        "STOP", 0.0, 0.0
                    )

                assert abs(ux) + abs(uy) <= 40

                print(
                    f"FRAME {i+1} | "
                    f"ERROR={error} | "
                    f"G={found.get('GREEN')} | "
                    f"B={found.get('BLUE')} | "
                    f"R={found.get('RED')} | "
                    f"STATE={controller.state} | "
                    f"SPEED={speed:.2f} | "
                    f"ACTION={action} | "
                    f"UX={ux:.2f} | UY={uy:.2f}"
                )

                writer.writerow([
                    i + 1,
                    error,
                    found.get("GREEN"),
                    found.get("BLUE"),
                    found.get("RED"),
                    controller.state,
                    speed,
                    action,
                    ux,
                    uy,
                    reason
                ])

                f.flush()

                cv2.imwrite(
                    "ece625_integrated_v22.jpg",
                    annotated
                )

                if controller.state == "STOPPED":
                    break

                time.sleep(0.10)

        print("\n===== V15 DRY RUN COMPLETE =====")
        print("FINAL TRAFFIC STATE:", controller.state)
        print("CSV LOG:", LOG)
        print("NO NONZERO MOTOR COMMANDS SENT")

    except KeyboardInterrupt:

        print("OPERATOR STOP")

    except Exception as exc:

        print("ERROR:", repr(exc))

    finally:

        print("FINAL STOP:", stop())


if __name__ == "__main__":
    main()
