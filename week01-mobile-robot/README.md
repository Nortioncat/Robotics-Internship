# Week 1 — Mobile Robot Simulation and Basic Programming

## YUVA Robotics Engineering Internship

### 1. Project Overview

This project implements a simulated differential-drive E-puck mobile robot using Webots R2025a and Python 3.12.

The robot is programmed to follow a square trajectory with four sides of 0.25 metres each.

Two control approaches were investigated:

- Time-based control using predetermined movement durations.
- Encoder-based control using wheel position feedback.

The encoder-based controller was further calibrated to improve turning accuracy.

### 2. Software Requirements

- Linux Mint 22.3
- Webots R2025a
- Python 3.12
- Python standard library (`math`)
- Optional development libraries: NumPy, SciPy, SymPy, Matplotlib

The Webots Python controller uses Webots' `controller` module. The four optional development libraries are not required to execute the current square-path controller.

### 3. Project Structure

```text
week01-mobile-robot/
├── controllers/
│   └── square_path/
│       ├── square_path.py
│       ├── square_path_time_based.py
│       └── square_path_calibrated.py
├── worlds/
│   └── week01.wbt
├── docs/
│   ├── screenshots/
│   └── results/
└── README.md
```

### 4. Running the Simulation

1. Install Webots R2025a.
2. Open Webots.
3. Select File → Open World.
4. Open `worlds/week01.wbt`.
5. Verify that the E-puck's controller field is `square_path`.
6. Reset and run the simulation.
7. Observe the robot completing a square-shaped trajectory.

The controller outputs progress information to the Webots console.

### 5. Robot Parameters

| Parameter | Value |
|---|---|
| Wheel radius (assumed) | 0.0205 m |
| Initial axle-length parameter | 0.052 m |
| Calibrated axle-length parameter | 0.0585 m |
| Desired side length | 0.25 m |
| Maximum commanded wheel speed | 3.0 rad/s |
| Encoder tolerance | 0.02 rad |

The calibrated axle-length value is an experimentally adjusted control parameter.

### 6. Control Methodology

**Time-based control:** Wheel speeds are applied for predetermined durations calculated from robot geometry.

**Encoder-based control:** Wheel position sensors measure angular displacement. The controller continuously adjusts wheel velocities based on the remaining error.

**Calibration:** A single-turn experiment identified an approximately 80° rotation instead of the intended 90°. Adjusting the effective axle-length parameter to 0.0585 m improved the measured turn to approximately 89.62°.

### 7. Experimental Results

| Controller | Approximate return-to-start error |
|---|---|
| Time-based | 10.6 cm |
| Encoder-based, before calibration | 12.7 cm |
| Encoder-based, after calibration | 1.01 mm |

Three repeatability trials of the calibrated controller produced approximately 1.01 mm final-position error based on the rounded Scene Tree coordinate values.

These measurements represent return-to-start positional error, not maximum deviation from the desired square trajectory. Final-heading error has not yet been quantified.

### 8. Challenges and Solutions

**Controller discovery:** Webots initially searched for the Python controller in the wrong project directory. This was resolved by organizing the world and controller under the same Webots project.

**Movement accuracy:** Time-based control produced position and heading errors. Encoder feedback was introduced to improve wheel displacement control.

**Turning accuracy:** The original axle-length estimate produced under-rotation. Single-turn calibration improved the heading change.

### 9. Limitations

- Wheel encoder feedback does not directly measure global position.
- Wheel slip and contact dynamics can still affect movement.
- The controller relies on calibrated geometric parameters.
- The reported final-position error is limited by screenshot coordinate precision.
- Full trajectory tracking and final-heading error require additional measurement.

### 10. Conclusion

The project demonstrates mobile robot simulation, differential-drive programming, encoder feedback, parameter calibration, and repeatability testing using Webots R2025a.

The calibrated controller successfully completed the predefined square-path sequence and returned close to its starting position under the tested simulation conditions.

