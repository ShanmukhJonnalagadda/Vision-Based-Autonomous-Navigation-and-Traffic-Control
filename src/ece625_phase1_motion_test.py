#!/usr/bin/env python3

import json
import sys
import time
import urllib.request

RPC_URL = "http://127.0.0.1:9030/"
counter = 0


def rpc(method, params):
    global counter
    counter += 1

    payload = json.dumps({
        "jsonrpc": "2.0",
        "method": method,
        "params": params,
        "id": counter
    }).encode()

    request = urllib.request.Request(
        RPC_URL,
        data=payload,
        headers={"Content-Type": "application/json"},
        method="POST"
    )

    with urllib.request.urlopen(
        request,
        timeout=0.35
    ) as response:
        data = json.load(response)

    if "error" in data:
        raise RuntimeError(data["error"])

    result = data.get("result")

    if (
        not isinstance(result, list)
        or not result
        or result[0] is not True
    ):
        raise RuntimeError(result)

    return result


def motion(ux, uy, omega):
    return rpc(
        "SetECE625Motion",
        [ux, uy, omega]
    )


def stop():
    try:
        return motion(0, 0, 0)
    except Exception:
        print("WARNING: New STOP failed. Trying original STOP.")
        return rpc("SetTrafficSpeed", [0])


def test_motion(name, ux, uy, omega):
    print("\n----------------------------------")
    print("TEST:", name)
    print("COMMAND:", ux, uy, omega)

    answer = input(
        "Type RUN to execute this test: "
    ).strip()

    if answer != "RUN":
        raise KeyboardInterrupt

    print("MOVEMENT START")

    try:
        print("RPC:", motion(ux, uy, omega))
        time.sleep(0.55)
    finally:
        print("STOP:", stop())

    result = input(
        "Did the wheels rotate? "
        "(YES/NO/UNSURE): "
    ).strip().upper()

    return result


def main():
    if "--check" in sys.argv:
        print("NEW RPC ZERO TEST:", motion(0, 0, 0))
        return

    print("====================================")
    print("ECE625 HARDWARE CHARACTERIZATION")
    print("ALL FOUR WHEELS MUST BE RAISED")
    print("====================================")

    print("INITIAL STOP:", stop())

    ready = input(
        "Wheels raised and power switch accessible? "
        "Type READY: "
    ).strip()

    if ready != "READY":
        print("Test cancelled.")
        return

    tests = [
        ("RIGHT LATERAL", 25, 0, 0),
        ("LEFT LATERAL", -25, 0, 0),
        ("CLOCKWISE", 0, 0, 0.20),
        ("COUNTERCLOCKWISE", 0, 0, -0.20)
    ]

    results = []

    try:
        for name, ux, uy, omega in tests:
            observation = test_motion(
                name, ux, uy, omega
            )

            results.append((name, observation))

    except KeyboardInterrupt:
        print("\nTest cancelled by operator.")

    finally:
        try:
            print("\nFINAL STOP:", stop())
        except Exception as exc:
            print("STOP FAILED:", exc)
            print("USE PHYSICAL POWER SWITCH.")
            raise

    print("\n====================================")
    print("MOTION TEST SUMMARY")
    print("====================================")

    for name, observation in results:
        print(f"{name:22s}: {observation}")

    print("Tests completed:", len(results), "/ 4")
    print("Wheel rotation does not prove ground movement.")
    print("====================================")


if __name__ == "__main__":
    main()
