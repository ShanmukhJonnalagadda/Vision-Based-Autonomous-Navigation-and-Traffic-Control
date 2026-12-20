# MasterPi lane detector | Offline reconstruction

This is newly written code for offline study. The exact original file was absent from the saved project archive. The 17 published trials were recorded with the original controller and cannot validate this reconstruction. The CSV logs contain measurements, not the camera frames needed to rerun detection.

## Run the tests

Extract the ZIP, open a terminal in the extracted folder and use Python 3 with NumPy 1.20 or later.

```bash
python -m pip install numpy
python -m unittest -v test_recovery
```

The tests use synthetic frames. They cover centering, signed offsets, missing and ambiguous paths, a blue stripe, missing supporting rows, boundary contact, line width and invalid image size. No robot connection is needed.

## What was recovered

The archived ece625_lane_detector_v4.py masks colored markers and calls find_lane(cleaned). The reconstructed function returns the signed pixel error, a dictionary keyed by scan row, and a binary mask. An invalid detection returns None for the error. The reference is x = 425 at y = 400.

Earlier development notes describe six expected row centers, a widened ±110 px search window, grayscale and saturation thresholds, a 3 × 3 opening, 60% column occupancy, widths of 6–100 px, and support from at least three rows spanning 20 px.

## What remains uncertain

The nine-row band, inclusive endpoints, edge handling and exclusion of the near row from the support count are reconstruction choices. NumPy color conversion may round differently from OpenCV. The code has no geometric consistency check across rows, so unrelated dark objects may produce a false detection.

Keep this version separate from the historical controller, for example under offline_reconstruction/. Do not use it to drive motors. The archive lacks the original service setup and the reconstruction has not been tested against the robot, its camera or the full control loop.
