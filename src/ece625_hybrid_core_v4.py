import cv2
import time
import csv
from datetime import datetime

from ece625_color_identification import (
    detect_colors,
    CAMERA_URL
)

NORMAL = 40.0
SLOW = 30.0

BLUE_START_Y = 350.0
BLUE_SLOW_Y = 390.0

RED_START_Y = 390.0
RED_STOP_Y = 425.0
RED_MIN_DUTY = 22.0

CONFIRM = 3
FRAMES = 5


def clip(value):
    return max(0.0, min(1.0, value))


def blue_control(y):

    ratio = clip(
        (y - BLUE_START_Y) /
        (BLUE_SLOW_Y - BLUE_START_Y)
    )

    return NORMAL - (NORMAL - SLOW) * ratio


def red_control(y):

    ratio = clip(
        (y - RED_START_Y) /
        (RED_STOP_Y - RED_START_Y)
    )

    return SLOW * (1.0 - ratio)


class HybridController:

    def __init__(self):

        self.state = "WAIT_GREEN"
        self.speed = 0.0
        self.confirmation = 0
        self.blue_complete = False
        self.red_approach = False
        self.reason = "Waiting for initial arrangement"

    def stop(self, reason):

        self.state = "STOPPED"
        self.speed = 0.0
        self.reason = reason

        return self.speed

    def update(self, found):

        if self.state == "STOPPED":
            return 0.0

        green = found.get("GREEN")
        blue = found.get("BLUE")
        red = found.get("RED")

        # Immediate red proximity safety override.

        if red is not None and red >= RED_STOP_Y:

            return self.stop(
                "Red stopping threshold reached"
            )

        # Confirm the initial spatial arrangement.

        if self.state == "WAIT_GREEN":

            ordered = (
                green is not None
                and blue is not None
                and green > blue + 5
                and (red is None or blue > red + 5)
            )

            if ordered:
                self.confirmation += 1
            else:
                self.confirmation = 0

            if self.confirmation < CONFIRM:

                self.speed = 0.0
                self.reason = "Confirming block order"

                return self.speed

            self.state = "NORMAL"
            self.speed = NORMAL

        # Red must remain visible after activation.

        if red is None and (
            self.blue_complete or self.red_approach
        ):

            return self.stop("Red marker lost")

        target = NORMAL
        next_state = "NORMAL"
        reason = "Normal speed"

        # Blue proportional slowdown.

        if not self.blue_complete:

            if blue is None:

                return self.stop(
                    "Blue lost before slowdown completed"
                )

            target = blue_control(blue)

            if blue >= BLUE_SLOW_Y:

                self.blue_complete = True
                target = SLOW
                next_state = "SLOW"
                reason = "Blue slowdown completed"

            elif blue > BLUE_START_Y:

                next_state = "BLUE_APPROACH"
                reason = "Proportional blue slowdown"

        else:

            target = SLOW
            next_state = "SLOW"
            reason = "Maintaining reduced speed"

        # Red proportional deceleration.

        if red is None and self.blue_complete:

            return self.stop("Red marker lost after blue")

        if red is not None and red >= RED_START_Y:

            self.red_approach = True

        if self.red_approach:

            target = min(
                target,
                red_control(red)
            )

            next_state = "RED_APPROACH"
            reason = "Proportional red deceleration"

        # Prevent unintended acceleration.

        # Stop explicitly before motor duty becomes ineffective.
        if self.red_approach and min(self.speed, target) <= RED_MIN_DUTY:

            return self.stop(
                "Red low-duty cutoff reached"
            )

        self.speed = min(self.speed, target)

        self.state = next_state
        self.reason = reason

        return self.speed



def self_test():

    c = HybridController()

    initial = {
        "GREEN": 194,
        "BLUE": 148,
        "RED": 118
    }

    assert c.update(initial) == 0
    assert c.update(initial) == 0
    assert c.update(initial) == 40

    assert c.update({
        "BLUE": 370,
        "RED": 200
    }) == 35

    assert c.update({
        "BLUE": 390,
        "RED": 220
    }) == 30

    assert c.update({
        "RED": 257
    }) == 30

    assert c.update({
        "RED": 397
    }) == 24

    assert c.update({
        "RED": 401
    }) == 0

    assert c.state == "STOPPED"
    assert c.update(initial) == 0

    safety = HybridController()
    assert safety.update({"RED": 425}) == 0
    assert safety.state == "STOPPED"

    loss = HybridController()

    for _ in range(CONFIRM):
        loss.update(initial)

    assert loss.update({"BLUE": 300}) == 40

    assert loss.update({
        "BLUE": 390,
        "RED": 300
    }) == 30

    assert loss.update({}) == 0
    assert loss.state == "STOPPED"

    print("V4 SELF-TEST: PASS")
    print("Normal command: PASS")
    print("Blue proportional slowdown: PASS")
    print("Reduced command 30: PASS")
    print("Red proportional deceleration: PASS")
    print("Red stopping cutoff: PASS")
    print("Stop latch: PASS")
    print("Marker-loss safety: PASS")
