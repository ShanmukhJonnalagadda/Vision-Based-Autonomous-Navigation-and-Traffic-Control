# Vision-Based Autonomous Navigation and Traffic Control

A Hiwonder MasterPi robot follows a black path and responds to colored markers using a single camera and a Raspberry Pi 5. On an indoor course at George Mason University, the robot tracked the path, slowed for blue and stopped at red with **60 cm of observed clearance**. The featured run recorded a **mean absolute tracking error of 5.007 pixels**.

**[View or download the robot demonstration (MP4, 2.07 MB)](./ECE%20625%20VIDEO.mp4)**

[Technical paper](docs/paper.pdf) · [Presentation](docs/slides.pdf) · [17-trial summary](results/trial_summary.csv) · [Featured run CSV](results/logs/hybrid_v4_path_following_20250329_081133.csv)

## How the robot navigates

The camera supplies two measurements for each control update. The horizontal position of the black path determines steering. The vertical positions of the colored markers determine the forward command.

### Steering from path error

OpenCV detects the markers in HSV color space. The vision pipeline masks those regions before locating the black path, so the colored blocks do not contribute to the path estimate. The controller compares the detected path position with a reference and adjusts steering as the robot moves.

The proportional controller ignores offsets within **±5 pixels** to avoid reacting to small fluctuations. Outside this band, it applies a gain of **0.003** to the excess error and limits the steering command to **±0.08** before accounting for forward motion. For example, a +13 px offset leaves 8 px beyond the dead zone and produces a steering request of +0.024.

![Path tracking error over time for run 081133](results/02_path_error.png)

### Forward motion from traffic markers

A finite-state machine uses the markers’ vertical image coordinates as a cue for approach. The thresholds below depend on the camera position and course setup.

| Marker | Controller response |
| --- | --- |
| Green | Confirm the starting marker order for three consecutive updates, then set the normal forward target to 40. |
| Blue | Reduce the target from 40 to 30 as the marker moves from image row 350 to 390. Hold 30 after the slowdown. |
| Red | Reduce the target starting at row 390. Stop when the target reaches the low-duty cutoff or the marker reaches row 425. |

The forward values are uncalibrated motor commands. The controller also stops if it loses the red marker after completing the blue slowdown or beginning the red approach.

![Forward command during startup, normal travel, slowdown and stopping](results/01_forward_command.png)

## Experimental results

The [log for run 081133](results/logs/hybrid_v4_path_following_20250329_081133.csv) shows the first blue slowdown at 1.803 s. The robot reached the reduced command at 2.807 s and held it until the red approach began at 6.616 s. At 6.716 s, the low-duty cutoff triggered a stop with the red marker at row 402, before the row-425 threshold.

| Measurement | Run 081133 |
| --- | ---: |
| Logged samples, including the stop | 68 |
| Mean absolute path error (MAE) | 5.007 px |
| Root mean square path error (RMSE) | 5.811 px |
| Maximum absolute path error | 13 px |
| Physical stopping clearance, measured separately | 60 cm |

The team measured clearance on the course. The camera controller does not estimate distance in centimeters. The 17 development trials used different settings and durations, so this run illustrates one configuration. Some failures may have occurred between logged samples.

[Browse all 10 plots](results/) · [Compare development trials](results/10_trial_comparison.png) · [Read the plotting notes](results/README.txt)

Plots 01–06 use recorded samples. Plots 07–09 illustrate the theoretical control laws. Plot 10 compares the development runs.

## Verify the results offline

With Git and Python 3 installed, run the following commands. Verification uses only the Python standard library and requires no robot.

```bash
git clone https://github.com/ShanmukhJonnalagadda/Vision-Based-Autonomous-Navigation-and-Traffic-Control.git
cd Vision-Based-Autonomous-Navigation-and-Traffic-Control
python verify.py
```

Use `python3 verify.py` if your system names the Python 3 executable `python3`.

The [verification script](verify.py) reads each [trial log](results/logs/) and checks its sample count, MAE, RMSE and maximum absolute error against the [summary](results/trial_summary.csv). A successful check ends with these two lines.

```text
081133 68 5.007 5.811 13.000 STOPPED
Verified 17 trials
```

Verification confirms that the summary matches the CSV data. The last column reports each trial’s final logged state. Several development trials ended before the red stop.

## Hardware and source code

The robot used a Raspberry Pi 5, a Hiwonder MasterPi chassis and a camera. The software used Python, NumPy, OpenCV, curl, a camera stream on port 8080 and a customized MasterPi RPC service on port 9030.

| Source | Responsibility |
| --- | --- |
| [Path-following controller](src/ece625_hybrid_v4_path_following.py) | Combine steering and forward commands, enforce motion limits and log each update. |
| [Traffic controller](src/ece625_hybrid_core_v4.py) | Confirm marker order, manage state transitions and compute the forward target. |
| [Camera processing](src/ece625_integrated_v22.py) | Capture frames and combine marker detection with path measurements. |

**Hardware reproduction requires additional files.** The archive is missing `ece625_lane_detector_wide.py`, which must expose `find_lane(frame)` and return the error, positions and mask. The vendor service files are also excluded. The custom RPC service must support `SetECE625Motion` and `SetTrafficSpeed`.

The controller can actuate the motors. Before a floor test, secure the robot with all wheels raised and check calibration, steering direction, stop behavior and the watchdog.

## Offline Lane Detector Reconstruction

The original lane detector was unavailable in the archived
hardware implementation. An offline reconstruction was developed
using documented calibration parameters and detection logic.

- [Reconstructed Lane Detector](offline_reconstruction/ece625_lane_detector_wide.py)
- [Automated Tests](offline_reconstruction/test_recovery.py)
- [Recovery Documentation](offline_reconstruction/RECOVERY.md)

All 10 synthetic tests passed. Hardware validation remains
outstanding. The original 17 experimental trials were recorded
using the original implementation.

## Team

**ECE 625 Robotics · George Mason University**

- **Sai Shanmukhnath Jonnalagadda** developed the Python vision pipeline, HSV marker detection, proportional steering controller and traffic state machine, and tuned the gain and dead zone.
- **Chetan Vallabhaneni** handled hardware setup, reference tracking, motor integration, trial data collection, simulation and performance analysis.

Both authors integrated and tested the system and prepared the technical paper and presentation.

## License

[MIT License](LICENSE)
