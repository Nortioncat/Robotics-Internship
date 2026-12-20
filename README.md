
# Robotics Engineering Internship – YUVA

![Python](https://img.shields.io/badge/Python-3.x-blue)
![Webots](https://img.shields.io/badge/Simulation-Webots-orange)
![Domain](https://img.shields.io/badge/Domain-Robotics-purple)
![Status](https://img.shields.io/badge/Internship-In_Progress-green)

## About This Repository

This repository documents my learning journey,
technical assignments, simulation projects and
experimental results during the YUVA Robotics
Engineering Internship.

The projects focus on developing practical skills
in robotics, mathematical modeling, simulation,
robot programming and engineering validation.

Each weekly assignment includes its own source
code, simulation files, technical documentation
and experimental evidence.

## Weekly Project Progress

| Week | Project | Status |
|---|---|---|
| 01 | [Mobile Robot Simulation and Programming](week01-mobile-robot/) | Completed |
| 02 | [Robotic Arm Kinematics Modeling and Simulation](week02-robot-arm/) | Enhanced validation completed |

Additional weekly projects will be added as
the internship progresses.

---

## Week 01 – Mobile Robot Simulation

### Project Overview

Development and simulation of a differential-drive
E-puck mobile robot using Webots and Python.

### Key Achievements

- Webots simulation environment setup
- Differential-drive robot programming
- Time-based motion control
- Wheel encoder feedback control
- Square-path navigation
- Turning parameter calibration
- Experimental validation

The calibrated controller achieved an approximate
return-to-start position error of 1 mm in the
recorded simulation trials.

[Explore Week 01 Project](week01-mobile-robot/)

---

## Week 02 – Robotic Arm Kinematics

### Project Overview

Mathematical modeling, simulation and experimental
validation of a two-degree-of-freedom planar
robotic manipulator.

![Two-link robotic arm during enhanced experimental validation](week02-robot-arm/results/screenshots/09_enhanced_experimental_validation.webp)

### Key Achievements

- Analytical forward kinematics
- Analytical inverse kinematics
- Custom two-link robotic arm construction
- Cartesian target positioning through inverse kinematics and joint control
- Joint position sensor integration
- Supervisor-based position validation
- Workspace and reachability analysis
- Automated experimental testing with five repetitions per reachable target
- Independent numerical verification of recorded results
- Signed Cartesian and joint-angle error analysis, convergence and repeatability
- CSV data logging and graphical analysis

### Enhanced Experimental Performance (V2)

| Metric | Result |
|---|---:|
| Reachable targets tested | 5 |
| Repetitions per reachable target | 5 |
| Reachable trials passed | 25/25 |
| Unreachable targets correctly rejected | 1/1 |
| Reachable-trial success rate | 100% |
| Mean simulated positioning error | 1.264 µm |
| Maximum simulated positioning error | 1.879 µm |
| RMSE | 1.310 µm |
| Sample standard deviation | 0.350 µm |
| Convergence samples | 1,104 |
| Numerical verification discrepancies | 0 |
| Position acceptance tolerance | 1 mm |

These results describe the configured simulation,
not real-world hardware positioning accuracy. The original
single-trial baseline (V1) is documented separately in the
technical report; the two protocols use different trial counts
and settling criteria.

### Response to Week 01 Evaluation Feedback

The Week 01 evaluator requested more precise error calculations
and independent verification of results. Week 02 addresses these
through signed residuals, Euclidean position errors, RMSE,
repeated trials, direct Supervisor measurements and separate
numerical checks of the recorded calculations. These checks
verify consistency within the simulation rather than physical
robot accuracy.

[Explore Week 02 Project](week02-robot-arm/)

[View enhanced Week 02 Technical Report](week02-robot-arm/docs/Week_02_Technical_Report_Enhanced.pdf)

[Enhanced experimental results](week02-robot-arm/results/enhanced/enhanced_test_results.csv) · [Independent verification](week02-robot-arm/results/enhanced/independent_verification.csv)

---

## Tools and Technologies

- Python 3
- Webots
- Linux Mint
- Git and GitHub
- Matplotlib
- Mathematical modeling
- Robotics simulation
- Engineering data analysis

## Skills Developed

- Mobile robot kinematics
- Robotic manipulator kinematics
- Forward and inverse kinematics
- Motor control
- Sensor feedback
- Simulation-based validation
- Workspace analysis
- Engineering troubleshooting
- Technical report writing
- Version control

## Repository Organization

Each weekly project is maintained in a separate
directory containing its relevant source code,
simulation worlds, documentation, results and
individual README.

## Internship Progress

- [x] Week 01 – Mobile Robot Simulation
- [x] Week 02 – Robotic Arm Kinematics and enhanced experimental validation

## References

- [Webots Documentation](https://cyberbotics.com/doc/guide/index)
- [Modern Robotics](https://modernrobotics.northwestern.edu/)
- [Python Documentation](https://docs.python.org/3/)
- [GitHub Documentation](https://docs.github.com/)

## Author

YUVA Robotics Engineering Intern

This repository is maintained as an educational
and technical portfolio throughout the internship.

---

**Robotics Engineering Internship | YUVA**
