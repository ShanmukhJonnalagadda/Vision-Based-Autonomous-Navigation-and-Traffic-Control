# MasterPi autonomous navigation and traffic control

A Raspberry Pi 5 guides a Hiwonder MasterPi along a black path while responding to three colored markers. Green enables normal travel, blue initiates a slowdown and red triggers a stop. We tested the system on a structured indoor course at George Mason University for ECE 625.

[Technical paper](docs/paper.pdf) · [Slides](docs/slides.pdf) · [Trial summary](results/trial_summary.csv) · [Final log](results/logs/hybrid_v4_path_following_20250329_081133.csv)

![Tracking error during the selected run](results/02_path_error.png)

## Two decisions from one camera

1. **Which way should the robot steer?** OpenCV identifies colored regions in HSV space. The lane detector masks those regions before measuring the black path. A proportional controller uses the path offset to steer while moving forward. A ±5 pixel dead zone suppresses corrections near the reference.
2. **How fast should it move?** A state machine confirms the marker order and uses the markers' vertical image positions to adjust the forward command. The red approach ends at a low command cutoff. The robot does not measure a 60 cm range directly.

![Forward command through the traffic sequence](results/01_forward_command.png)

## Selected run 081133

| Measurement | Result |
|---|---:|
| Logged samples including final stop | 68 |
| Mean absolute path error | 5.007 px |
| Root mean square path error | 5.811 px |
| Maximum absolute path error | 13 px |
| Observed physical stopping clearance | 60 cm |

The clearance was measured separately. Path errors are image coordinates and command values are uncalibrated. The 17 development runs used different settings and durations. The selected run illustrates performance under one setup. Some failure events may fall outside logged samples.

## Verify the results offline

Run `python verify.py` from the repository root with Python 3. No robot or third-party packages are required. Each row prints the trial ID, sample count, MAE, RMSE, peak absolute error and final state. The script checks row counts and all three error metrics against the summary.

[Plots](results/) 01–06 use recorded samples, 07–09 illustrate theoretical control laws and 10 compares development runs. Log filenames reflect the robot clock.

## Hardware and software

The [controller](src/ece625_hybrid_v4_path_following.py) combines [traffic logic](src/ece625_hybrid_core_v4.py) and [camera processing](src/ece625_integrated_v22.py). A main guard was added around signal registration and startup to prevent execution on import.

**Hardware setup is incomplete.** The archived source lacks `ece625_lane_detector_wide.py`, which must provide `find_lane(frame)` returning error, positions and mask. The original robot also used NumPy, OpenCV, curl, a local camera service on port 8080 and a customized MasterPi RPC service on port 9030 supporting SetECE625Motion and SetTrafficSpeed. Vendor service files are excluded. These scripts can actuate motors. Verify calibration, stop behavior and the watchdog with wheels raised before any floor test.

## Team

- **Sai Shanmukhnath Jonnalagadda** developed the Python vision pipeline, HSV detection, proportional control, gain tuning, dead zone and state machine.
- **Chetan Vallabhaneni** handled hardware setup, reference tracking, motor integration, trial data collection, simulation and performance analysis.

Both authors integrated and tested the system and prepared the paper and slides.
