import time
import math
import csv
import signal
import hashlib

from datetime import datetime

from ece625_hybrid_core_v4 import (
    HybridController,
    self_test
)

from ece625_integrated_v22 import (
    capture,
    perceive
)

from ece625_phase1_motion_test import (
    motion,
    stop
)

# ==========================================
# CONTROLLER PARAMETERS
# ==========================================

REFRESH = 0.10

# Simple P steering controller
KP_PATH = 0.003
DEAD_ZONE = 5.0

MAX_STEERING = 0.08

# Provisional steering direction
STEERING_SIGN = 1.0

NORMAL_SPEED = 40.0
SLOW_SPEED = 30.0

STARTUP_TOLERANCE = 15.0
MAX_PATH_ERROR = 35.0

ACCEL_RATE = 40.0

# Initial bounded ground validation
MOTION_LIMIT = 8.5
MAX_PERCEPTION_TIME = 0.15
MAX_CONTROL_TIME = 0.20

ROTATION_RESERVE = 126.0

filename = (
    "hybrid_v4_path_following_"
    + datetime.now().strftime("%Y%m%d_%H%M%S")
    + ".csv"
)


# ==========================================
# SAFETY FUNCTIONS
# ==========================================

def terminate(signum, frame):

    raise SystemExit("Termination requested")




def verify_stop():

    response = stop()

    print("MOTOR STOP:", response)

    if not response or response[0] is not True:

        raise RuntimeError("Motor stop failed")


def clip(value, low, high):

    return max(low, min(high, value))


# ==========================================
# PROPORTIONAL PATH FOLLOWING
# ==========================================

def path_controller(error):

    if abs(error) <= DEAD_ZONE:
        return 0.0

    effective_error = math.copysign(
        abs(error) - DEAD_ZONE,
        error
    )

    steering = (
        STEERING_SIGN
        * KP_PATH
        * effective_error
    )

    return clip(
        steering,
        -MAX_STEERING,
        MAX_STEERING
    )


# ==========================================
# CAMERA PERCEPTION
# ==========================================

def measure():

    start = time.monotonic()

    frame = capture()

    error, found, annotated = perceive(frame)

    fingerprint = hashlib.sha256(
        frame.tobytes()
    ).hexdigest()

    latency = time.monotonic() - start

    if latency > MAX_PERCEPTION_TIME:

        raise RuntimeError(
            "Camera processing too slow"
        )

    return error, found, latency, fingerprint


def valid_start(error, found):

    return (
        error is not None
        and math.isfinite(error)
        and abs(error) <= STARTUP_TOLERANCE
        and "GREEN" in found
        and "BLUE" in found
        and found["GREEN"] > found["BLUE"] + 5
        and (
            "RED" not in found
            or found["BLUE"] > found["RED"] + 5
        )
    )


# ==========================================
# ORIGINAL V4 TRAFFIC CONTROLLER
# ==========================================

def run():

    verify_stop()

    self_test()

    controller = HybridController()

    print("ORIGINAL V4 TRAFFIC SELF-TEST: PASS")

    assert path_controller(0) == 0
    assert path_controller(5) == 0
    assert abs(path_controller(100)) <= MAX_STEERING

    print("P PATH CONTROLLER SELF-TEST: PASS")

    print("\nPHYSICAL SETUP")
    print("GREEN = 100 cm")
    print("BLUE  = 140 cm")
    print("RED   = 240 cm")
    print("BLACK TAPE ON RIGHT")

    print("\n===== STATIONARY PREFLIGHT =====")

    # Separate controller used only for preflight.
    # Prevent startup with unsafe traffic conditions.
    preview = HybridController()

    for i in range(5):

        error, found, latency, fingerprint = measure()

        valid = valid_start(error, found)

        preview_speed = float(preview.update(found))

        print(
            f"FRAME={i+1} | "
            f"PATH ERROR={error} | "
            f"COLORS={found} | "
            f"TRAFFIC TARGET={preview_speed} | "
            f"PASS={valid}"
        )

        if not valid:

            print("PREFLIGHT FAILED")
            return

        if preview.state == "STOPPED":

            print("TRAFFIC PREFLIGHT FAILED")
            print("REASON:", preview.reason)
            return

        time.sleep(REFRESH)

    if preview.state != "NORMAL" or preview_speed != 40:

        print("NORMAL STARTING STATE NOT CONFIRMED")
        return

    print("\nPREFLIGHT PASSED")

    print("Keep the path clear.")
    print("Keep the physical power switch accessible.")

    if input(
        "Type RUN to start: "
    ).strip().upper() != "RUN":

        print("Cancelled")
        return

    error, found, _, _ = measure()

    if not valid_start(error, found):

        print("STARTING CONDITIONS CHANGED")
        return

    # Fresh original V4 controller for actual motion
    controller = HybridController()

    previous_speed = 0.0

    previous_fingerprint = None
    unchanged_since = None

    observed_commands = []
    errors = []
    correction_errors = []

    history = [controller.state]

    normal_seen = False
    slow_seen = False
    red_stop = False

    active = False

    termination = "BOUNDED TRIAL COMPLETE"

    with open(filename, "w", newline="") as file:

        writer = csv.writer(file)

        writer.writerow([
            "Time_s",
            "Green_Y",
            "Blue_Y",
            "Red_Y",
            "State",
            "Traffic_Target",
            "Path_Error",
            "Forward_Command",
            "Steering_Command",
            "Reason"
        ])

        start = time.monotonic()

        while True:

            cycle = time.monotonic()
            elapsed = cycle - start

            if elapsed >= MOTION_LIMIT:

                termination = "Motion time limit"
                break

            error, found, latency, fingerprint = measure()

            green = found.get("GREEN")
            blue = found.get("BLUE")
            red = found.get("RED")

            # ==================================
            # PATH SAFETY
            # ==================================

            if error is None or not math.isfinite(error):

                termination = "Black path lost"
                break

            errors.append(abs(error))

            if abs(error) > MAX_PATH_ERROR:

                termination = "Unsafe path deviation"
                break

            # Camera freshness protection

            if fingerprint == previous_fingerprint:

                if unchanged_since is None:

                    unchanged_since = cycle

                elif active and (
                    cycle - unchanged_since > 0.35
                ):

                    termination = "Stale camera frame"
                    break

            else:

                unchanged_since = None

            previous_fingerprint = fingerprint

            # ==================================
            # ORIGINAL V4 PROPORTIONAL CONTROL
            # ==================================

            previous_state = controller.state

            target = float(
                controller.update(found)
            )

            if not math.isfinite(target):

                termination = "Invalid traffic target"
                break

            if controller.state != previous_state:

                history.append(controller.state)

                print(
                    "STATE CHANGE:",
                    previous_state,
                    "->",
                    controller.state
                )

            # Traffic stop always has priority

            if controller.state == "STOPPED":

                termination = controller.reason

                red_stop = controller.reason in (
                    "Red stopping threshold reached",
                    "Red low-duty cutoff reached"
                )

                writer.writerow([
                    round(elapsed, 3),
                    green,
                    blue,
                    red,
                    controller.state,
                    target,
                    error,
                    0,
                    0,
                    termination
                ])

                file.flush()

                break

            if target <= 0:

                if active:

                    termination = "Traffic command zero"
                    break

                if elapsed > 0.6:

                    termination = "Green not confirmed"
                    break

                speed = 0.0
                steering = 0.0

            else:

                active = True

                # ==================================
                # SIMPLE P PATH CORRECTION
                # ==================================

                steering = path_controller(error)

                speed_limit = max(
                    0.0,
                    40.0
                    - ROTATION_RESERVE * abs(steering)
                )

                # Smooth forward acceleration.
                # Traffic reductions apply immediately.

                speed = min(
                    target,
                    speed_limit,
                    previous_speed + ACCEL_RATE * REFRESH
                )

                # Never rotate in place

                if speed < 20.0:

                    steering = 0.0

                # Stop if tracking persistently worsens

                # Evaluate convergence only during
                # sustained active steering correction.

                if abs(steering) > 0 and speed >= 20:

                    if (
                        correction_errors
                        and error * correction_errors[-1] <= 0
                    ):
                        correction_errors.clear()

                    correction_errors.append(error)

                    if len(correction_errors) >= 9:

                        old_error = sum(
                            abs(e)
                            for e in correction_errors[-6:-3]
                        ) / 3

                        new_error = sum(
                            abs(e)
                            for e in correction_errors[-3:]
                        ) / 3

                        print(
                            f"CONVERGENCE | "
                            f"OLD={old_error:.2f} | "
                            f"NEW={new_error:.2f}"
                        )

                        if (
                            new_error > 20
                            and new_error >= old_error - 1
                        ):

                            termination = (
                                "Active path correction not converging"
                            )

                            break

                else:

                    correction_errors.clear()

            speed = round(
                clip(speed, 0, 40),
                2
            )

            steering = round(
                steering,
                4
            )

            # Enforce actual Mecanum motor capacity
            # after rounding both commands.

            available = max(
                0.0,
                40.0 - ROTATION_RESERVE * abs(steering)
            )

            speed = min(
                speed,
                math.floor(available * 100) / 100
            )

            if speed < 20.0:
                steering = 0.0

            # No direct sideways movement

            lateral = 0.0

            if (
                speed
                + ROTATION_RESERVE * abs(steering)
                > 40.001
            ):

                termination = "Motor allocation limit"
                break

            if time.monotonic() - start >= MOTION_LIMIT:

                break

            if time.monotonic() - cycle > MAX_CONTROL_TIME:

                termination = "Control deadline exceeded"
                break

            response = motion(
                lateral,
                speed,
                steering
            )

            if not response or response[0] is not True:

                termination = "Motor command rejected"
                break

            previous_speed = speed

            observed_commands.append(speed)

            if target == 40 and speed == 40:

                normal_seen = True

            if (
                target == 30
                and speed == 30
                and controller.blue_complete
                and not controller.red_approach
            ):

                slow_seen = True

            print(
                f"T={elapsed:.2f}s | "
                f"G={green} | "
                f"B={blue} | "
                f"R={red} | "
                f"STATE={controller.state} | "
                f"ERROR={error:.1f} | "
                f"TARGET={target:.2f} | "
                f"FORWARD={speed:.2f} | "
                f"STEERING={steering:.4f}",
                flush=True
            )

            writer.writerow([
                round(elapsed, 3),
                green,
                blue,
                red,
                controller.state,
                target,
                error,
                speed,
                steering,
                controller.reason
            ])

            file.flush()

            cycle_time = time.monotonic() - cycle

            if cycle_time > MAX_CONTROL_TIME:

                termination = "Control deadline exceeded"
                break

            time.sleep(
                max(0, REFRESH - cycle_time)
            )

    verify_stop()

    print("\n===== FINAL RESULTS =====")

    print("STATE SEQUENCE:", " -> ".join(history))

    print("COMMAND UPDATES:", len(observed_commands))

    print("NORMAL 40 EXECUTED:", normal_seen)
    print("BLUE 30 EXECUTED:", slow_seen)
    print("RED STOP TRIGGERED:", red_stop)

    print("BLUE COMPLETED:", controller.blue_complete)
    print("RED APPROACH:", controller.red_approach)

    print("SIDEWAYS MOVEMENT: DISABLED")

    if errors:

        mae = sum(errors) / len(errors)

        rmse = math.sqrt(
            sum(e*e for e in errors) / len(errors)
        )

        print("MAE:", round(mae, 3), "px")
        print("RMSE:", round(rmse, 3), "px")
        print("MAX ERROR:", max(errors), "px")

    print("TERMINATION:", termination)

    print(
        "COMPLETE 40-30-0 SEQUENCE:",
        "PASS" if (
            normal_seen and slow_seen and red_stop
        ) else "INCOMPLETE"
    )

    print("CSV LOG:", filename)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGHUP, terminate)
    print("==========================================")
    print("ECE625 ORIGINAL V4 + BLACK PATH FOLLOWING")
    print("PROPORTIONAL FEEDBACK CONTROL")
    print("CONTINUOUS FORWARD MOVEMENT")
    print("NO SIDEWAYS MOVEMENT")
    print("NO ROTATION IN PLACE")
    print("==========================================")
    
    try:
    
        run()
    
    except KeyboardInterrupt:
    
        print("OPERATOR STOP")
    
    except Exception as exc:
    
        print("ERROR:", repr(exc))
    
    finally:
    
        verify_stop()
