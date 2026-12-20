# Week 02 – Robotic Arm Kinematics Modeling and Simulation

### YUVA Robotics Engineering Internship

![Python](https://img.shields.io/badge/Python-3.x-blue)
![Webots](https://img.shields.io/badge/Simulation-Webots-orange)
![DOF](https://img.shields.io/badge/DOF-2-purple)
![Status](https://img.shields.io/badge/Status-Enhanced%20validation-brightgreen)

---

## Project Overview

This project was developed as part of Week 02 of my
YUVA Robotics Engineering Internship.

The project focuses on the mathematical modeling,
design, simulation and experimental validation of
a two-degree-of-freedom (2-DOF) planar robotic
manipulator using Webots and Python.

The robotic arm consists of two revolute joints
and two rigid links. Analytical forward and inverse
kinematics algorithms were implemented to achieve
Cartesian position-based control of the end effector.

The system was validated using joint position sensors
and direct Supervisor-based position measurements. The enhanced validation adds
repeated trials, signed residuals, numerical verification, convergence and settling analysis.

## Simulation Preview

![Robotic Arm Simulation](results/screenshots/03_supervisor_position_validation.webp)

*Successful Cartesian positioning and independent
end-effector position validation in Webots.*

---

## Project Objectives

- Understand robotic manipulator kinematics.
- Derive and implement forward kinematics.
- Derive and implement inverse kinematics.
- Construct a custom two-link robotic arm in Webots.
- Implement rotational motor control.
- Integrate joint position sensors.
- Achieve Cartesian target-based positioning.
- Analyze the theoretical reachable workspace.
- Reject mathematically unreachable targets.
- Validate end-effector positions using Supervisor.
- Automate experimental testing and CSV data logging.

---

## Tools and Technologies

| Tool | Application |
|---|---|
| Webots | Robotic simulation and physical modeling |
| Python 3 | Kinematic algorithms and controller |
| math | Trigonometric calculations |
| csv | Experimental data logging |
| pathlib | File and directory management |
| Matplotlib | Experimental graphs |
| Git and GitHub | Version control and documentation |

---

## Robotic Arm Specifications

| Parameter | Specification |
|---|---|
| Configuration | 2R planar manipulator |
| Degrees of freedom | 2 |
| Joint type | Revolute |
| Link 1 length | 0.20 m |
| Link 2 length | 0.15 m |
| Link 1 mass | 0.12 kg |
| Link 2 mass | 0.08 kg |
| Motion plane | X-Y |
| Joint rotation axis | Z |
| Maximum theoretical reach | 0.35 m |
| Minimum theoretical reach | 0.05 m |
| Motor velocity | 1 rad/s |
| Maximum motor torque | 5 Nm |
| Simulation timestep | 32 ms |
| Position tolerance | 1 mm |
| Baseline settling wait (V1) | 3 seconds |
| Enhanced position threshold | 1 mm |
| Enhanced joint threshold | 0.1° |
| Observed enhanced confirmation period | 0.512 s |

---

## Mathematical Modeling

### Forward Kinematics

Forward kinematics determines the Cartesian position
of the end effector from the known joint angles.

$$
x=L_1\cos\theta_1+L_2\cos(\theta_1+\theta_2)
$$

$$
y=L_1\sin\theta_1+L_2\sin(\theta_1+\theta_2)
$$

Where:

- L1 and L2 represent the link lengths.
- theta1 represents the shoulder angle.
- theta2 represents the relative elbow angle.
- x and y represent the end-effector position.

### Forward Kinematics Validation

![Forward Kinematics](results/screenshots/04_forward_kinematics_validation.webp)

### Inverse Kinematics

Inverse kinematics calculates the required joint
angles for a specified Cartesian target.

$$
c=\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2}
$$

$$
\theta_2=\cos^{-1}(c)
$$

$$
\theta_1=\operatorname{atan2}(y,x)-
\operatorname{atan2}(L_2\sin\theta_2,
L_1+L_2\cos\theta_2)
$$

The implemented solver uses the positive inverse
cosine branch and includes numerical reachability
checking.

### Inverse Kinematics Validation

![Inverse Kinematics](results/screenshots/05_inverse_kinematics_terminal.webp)

---

## Workspace Analysis

The theoretical maximum reach is:

$$
R_{max}=L_1+L_2=0.35\text{ m}
$$

The theoretical minimum reach is:

$$
R_{min}=|L_1-L_2|=0.05\text{ m}
$$

The geometric reachable workspace satisfies:

$$
0.05\leq\sqrt{x^2+y^2}\leq0.35
$$

![Workspace Analysis](results/graphs/06_workspace_analysis.png)

The theoretical workspace excludes physical
collision and ground-clearance restrictions.

---

## Controller Architecture

```mermaid
flowchart TD
    A[Cartesian Target] --> B{Reachable?}
    B -- No --> C[Reject Target]
    B -- Yes --> D[Inverse Kinematics]
    D --> E[Joint Motor Commands]
    E --> F[Allow Arm to Settle]
    F --> G[Joint Sensor Measurements]
    F --> H[Supervisor Measurements]
    G --> I[Forward Kinematics]
    I --> J[Position Error Calculation]
    H --> J
    J --> K[Determine Test Result]
    K --> L[Export Results to CSV]
    C --> L
```

The controller calculates joint angles for each
reachable Cartesian target, commands the motors,
allows the arm to settle and records the resulting
position measurements.

---

## Simulation Development

### Joint Motion Validation

The initial simulation successfully achieved
shoulder and elbow angles of 30 and 45 degrees.

![Joint Motion](results/screenshots/01_joint_motion_validation.webp)

### Cartesian Position Control

The inverse kinematics algorithm was integrated
with the Webots motor controller to reach desired
Cartesian coordinates automatically.

![Cartesian Control](results/screenshots/02_inverse_kinematics_validation.webp)

### Supervisor-Based Validation

The Webots Supervisor API retrieves the simulated
positions of the shoulder and end-effector nodes.

Subtracting the shoulder position from the
end-effector position provides a direct
shoulder-relative simulation measurement.

This measurement is compared with the analytical
forward kinematics estimate.

---

## Original Baseline Experimental Results (V1)

Six target configurations were evaluated using
the automated simulation controller.

| Test | X (m) | Y (m) | Measured Error (um) | Result |
|---|---:|---:|---:|---|
| T1 | 0.25 | 0.20 | 1.328328 | PASS |
| T2 | 0.20 | 0.25 | 1.291191 | PASS |
| T3 | 0.15 | 0.25 | 1.277879 | PASS |
| T4 | 0.30 | 0.10 | 1.334533 | PASS |
| T5 | 0.35 | 0.00 | 1.378027 | PASS |
| T6 | 0.40 | 0.20 | N/A | REJECTED |

All five reachable targets were successfully
achieved within the specified 1 mm tolerance.

The unreachable target was correctly rejected
before issuing motor commands.

### Performance Summary

| Metric | Result |
|---|---:|
| Total experimental targets | 6 |
| Reachable targets passed | 5/5 |
| Unreachable targets rejected | 1/1 |
| Reachable-target success rate | 100% |
| Failed reachable targets | 0 |
| Mean FK error | 0.094014 um |
| Mean Supervisor error | 1.321992 um |
| Minimum measured error | 1.277879 um |
| Maximum measured error | 1.378027 um |
| Supervisor RMSE | 1.322463 um |
| Acceptance tolerance | 1000 um |

These results represent positioning performance
within the configured simulation environment.

### Position Error Analysis

![Position Error](results/graphs/03_position_error.png)

### Joint Angle Analysis

![Joint Angles](results/graphs/04_joint_angles.png)

### Target versus Measured Coordinates

- [X Coordinate Comparison](results/graphs/01_target_vs_measured_x.png)
- [Y Coordinate Comparison](results/graphs/02_target_vs_measured_y.png)

### Automated Test Outcomes

![Test Outcomes](results/graphs/05_test_outcomes.png)

![Automated Testing](results/screenshots/06_automated_testing_results.webp)

Original baseline metrics above are preserved from the original submitted report. The currently supplied baseline CSV contains only T1 and T2, and its T1 value differs slightly from the original report; it must not be used to reconstruct all baseline summary statistics. Preserve the complete original dataset locally if available.

Baseline dataset links:

- [Baseline CSV](results/kinematics_test_results.csv)
- [Archived V1 CSV](baseline_v1/kinematics_test_results_v1.csv)

---

## Enhanced Experimental Validation (V2)

The Week 1 evaluator requested more precise error calculations and independent
verification of results. Both requests were addressed by recording signed
Cartesian and joint-angle residuals and independently recomputing the logged
numeric results. Repeated trials and transient measurements provide additional evidence. The same five reachable
targets were each evaluated five times; the sixth target was rejected by the
reachability check.

![Enhanced simulation output](results/screenshots/09_enhanced_experimental_validation.webp)

| Metric | Verified enhanced result |
|---|---:|
| Total outcome records | 26 |
| Reachable target evaluations | 25 |
| Reachable passed / failed | 25 / 0 |
| Reachable-target success rate | 100% |
| Correctly rejected unreachable target | 1 |
| Time-series samples | 1,104 |
| Numerical verification discrepancies | 0 |
| Mean measured error | 1.264276 µm |
| Min / max measured error | 0.775893 / 1.879062 µm |
| RMSE | 1.309888 µm |
| Sample standard deviation | 0.349720 µm |
| Mean FK error | 0.642014 µm |
| Mean FK–Supervisor discrepancy | 1.015514 µm |
| Mean settling time | 0.869 s |
| Mean total elapsed time | 1.381 s |

All error magnitudes represent simulated geometry, not physical hardware
accuracy. Measured Cartesian residuals use target minus measured coordinates;
the target-relative scatter deliberately uses measured minus target.
The mean signed X/Y/Z residuals are −0.976027 / +0.493770 / 0 µm.
Mean absolute joint residuals are 0.000073864° (shoulder) and
0.000108678° (elbow).

### Repeated-trial performance

| Target | Trials | Mean Cartesian error (µm) | RMS dispersion (µm) | Mean settling (s) |
|---|---:|---:|---:|---:|
| T1 | 5 | 1.325116 | 0.000009 | 1.088 |
| T2 | 5 | 1.753504 | 0.307074 | 0.602 |
| T3 | 5 | 0.814560 | 0.379626 | 0.608 |
| T4 | 5 | 1.344803 | 0.318760 | 0.838 |
| T5 | 5 | 1.083398 | 0.026394 | 1.210 |

RMS dispersion measures spread about the centroid of each group, not error
from the intended target. Observations may overlap in the scatter figure.

### Enhanced graphs

![Cartesian convergence, corrected positive log axis](results/graphs/enhanced/01_error_convergence.png)

- [Signed coordinate residuals](results/graphs/enhanced/02_directional_errors.png)
- [Signed joint residuals](results/graphs/enhanced/03_joint_angle_errors.png)
- [Error distribution](results/graphs/enhanced/04_error_distribution.png)
- [Repeatability dispersion](results/graphs/enhanced/05_repeatability_dispersion.png)
- [Target-relative scatter](results/graphs/enhanced/06_repeatability_scatter.png)
- [Settling times](results/graphs/enhanced/07_settling_time.png)
- [Analytical model versus Supervisor geometry](results/graphs/enhanced/08_model_discrepancy.png)
- [Baseline versus enhanced comparison](results/graphs/enhanced/09_baseline_vs_enhanced.png)

### Numerical verification and reproducibility

![Independent verification](results/screenshots/10_independent_verification_trials.webp)

- [Enhanced trial summary](results/enhanced/enhanced_test_results.csv)
- [Convergence data](results/enhanced/convergence_data.csv)
- [Independent verification records](results/enhanced/independent_verification.csv)
- [Verification and repeatability summary](results/enhanced/verification_summary.txt)
- [Statistical-output screenshot](results/screenshots/11_statistical_error_analysis.webp)
- [Repeatability-validation screenshot](results/screenshots/12_repeatability_validation.webp)
- [Graph-generation screenshot](results/screenshots/13_enhanced_graph_generation.webp)

The original verification records report zero discrepancies. The revision also
recomputed forward kinematics and residuals for the 25 final reachable trial
rows and all 1,104 convergence rows directly from the supplied data; the
numbers agreed within an absolute tolerance of 1e−12 in the respective units.

Regenerate the two corrected graphs from the project root without running
Webots or modifying experimental CSVs:

```bash
python3 analysis/regenerate_corrected_graphs.py
```

### Baseline versus enhanced

| Metric | Baseline (n = 5) | Enhanced (n = 25) |
|---|---:|---:|
| Mean measured error (µm) | 1.321992 | 1.264276 |
| Maximum measured error (µm) | 1.378027 | 1.879062 |
| RMSE (µm) | 1.322463 | 1.309888 |

The enhanced validation increases reachable trial coverage by 5× and
quantifies repeatability and convergence. Different initial states, trial
counts and settling criteria mean this is not a controlled accuracy
comparison. The observed maximum increased despite a small decrease in
mean and RMSE.

---

## Engineering Challenges and Solutions

Several practical implementation challenges were
encountered during development:

| Challenge | Solution |
|---|---|
| Missing world file header | Corrected VRML_SIM header |
| Controller not detected | Corrected project directory structure |
| Physics configuration warnings | Configured explicit link masses |
| Incorrect joint geometry | Corrected hinge and endpoint positions |
| Joint 2 stuck at 13.35 degrees | Revised mechanical model |
| Camera navigation | Adjusted viewpoint |
| Single-step execution | Enabled continuous simulation |

### Before Geometry Correction

![Geometry Error](results/screenshots/07_joint_geometry_error.webp)

### After Geometry Correction

![Corrected Geometry](results/screenshots/08_corrected_arm_geometry.webp)

Following the geometry corrections, both joints
successfully reached their commanded positions.

---

## Project Directory Structure

The paths below reflect the existing repository organization. The original baseline files and controller are retained. The separate correction script updates plots 01 and 09 without changing the original data or analysis scripts.

```text
week02-robot-arm/
|
|-- controllers/
|   |-- forward_kinematics.py
|   |-- inverse_kinematics.py
|   |-- arm_controller/
|       |-- arm_controller.py
|
|-- worlds/
|   |-- two_link_arm.wbt
|
|-- docs/
|   |-- Week_02_Technical_Report_Submission.pdf
|   |-- Week_02_Technical_Report_Enhanced.pdf
|
|-- baseline_v1/
|   |-- arm_controller_v1.py
|   |-- kinematics_test_results_v1.csv
|   |-- Week_02_Technical_Report_v1.pdf
|
|-- analysis/
|   |-- generate_enhanced_graphs.py
|   |-- verify_results.py
|   |-- regenerate_corrected_graphs.py
|-- results/
|   |-- kinematics_test_results.csv
|   |-- enhanced/
|   |   |-- enhanced_test_results.csv
|   |   |-- convergence_data.csv
|   |   |-- independent_verification.csv
|   |   |-- verification_summary.txt
|   |-- graphs/
|   |   |-- enhanced/  # Nine enhanced PNG graphs
|   |-- screenshots/
|
|-- README.md
```

---

## Installation and Usage

### Prerequisites

- Webots
- Python 3
- Git (optional)
- Matplotlib, NumPy and pandas (for corrected graph generation)

Download Webots from:

https://cyberbotics.com/

### Run Forward Kinematics

Open a terminal inside the Week 02 project folder.

```bash
python3 controllers/forward_kinematics.py
```

### Run Inverse Kinematics

```bash
python3 controllers/inverse_kinematics.py
```

### Run the Webots Simulation

1. Launch Webots.
2. Select File > Open World.
3. Open `worlds/two_link_arm.wbt`.
4. Start continuous real-time simulation.
5. Observe the automated target configurations.
6. Review the experimental console output.
7. Locate the generated CSV file inside `results/`.

The controller automatically evaluates all six
experimental targets.

**Note:** Running the automated controller again
may overwrite the existing experimental CSV file.
Preserve the original dataset before repeating
the experiment.

---

## Technical Report

The complete technical report includes:

- Mathematical derivations
- Robotic arm design specifications
- Simulation implementation
- Controller architecture
- Engineering troubleshooting
- Experimental methodology
- Recorded results
- Analytical graphs
- Performance evaluation
- Limitations and conclusions
- Technical references

[View revised Week 02 Technical Report](docs/Week_02_Technical_Report_Enhanced.pdf)

[Original baseline report](docs/Week_02_Technical_Report_Submission.pdf)

---

## Project Limitations

- Validation was performed entirely in simulation.
- Only one inverse kinematics branch was implemented.
- Internal self-collision was disabled.
- V1 tested each reachable target once; V2 evaluated each five times in simulation.
- Different initial states and stop criteria limit controlled comparisons and generalization.
- The supplied baseline CSV is incomplete; original PDF aggregates are retained as historical evidence.
- Collision-aware trajectory planning was not implemented.
- Physical hardware accuracy was not evaluated.

The micrometre-scale simulated residual errors
should not be interpreted as real-world robotic
hardware positioning accuracy.

---

## Future Improvements

- Implement both inverse kinematics solution branches.
- Introduce collision-aware motion planning.
- Implement synchronized joint trajectories.
- Explore advanced feedback control.
- Extend the manipulator to additional degrees of freedom.
- Integrate a functional gripper.
- Expand repeated accuracy and repeatability tests with controlled initial conditions, noise models and physical trials.
- Develop and validate a physical prototype.

---

## Learning Outcomes

Through this project, I gained practical experience in:

- Robotic manipulator mathematics
- Forward and inverse kinematics
- Workspace and singularity analysis
- Webots robot construction
- Python-based robotic control
- Joint sensor feedback
- Supervisor-based simulation measurements
- Mechanical model debugging
- Automated experimental validation
- Engineering data analysis
- Technical documentation

---

## References

1. [Modern Robotics – Lynch and Park](https://modernrobotics.northwestern.edu/)
2. [Webots Reference Manual](https://cyberbotics.com/doc/reference/index)
3. [Webots Supervisor API](https://cyberbotics.com/doc/reference/supervisor)
4. [Webots Motor Reference](https://cyberbotics.com/doc/reference/motor)
5. [Python Documentation](https://docs.python.org/3/)

---

## Author

**YUVA Robotics Engineering Intern**

Robotics Engineering Internship – Week 02

---

## Project Status

- [x] Mathematical modeling
- [x] Forward kinematics
- [x] Inverse kinematics
- [x] Webots robotic arm construction
- [x] Cartesian position control
- [x] Supervisor validation
- [x] Automated experimental testing
- [x] Experimental data analysis
- [x] Original baseline technical report
- [x] Enhanced repeated-trial validation
- [x] Independent numerical verification and time-series analysis
- [x] Revised enhanced technical report
- [x] Repository update and official submission

**Week 02 – Enhanced technical validation and revised report complete.**
