# ANKA V3 — Autonomous Quadcopter Pick-and-Place with Adaptive Payload Compensation

![GNU Octave](https://img.shields.io/badge/GNU%20Octave-Simulation-0790C0)
![Robotics](https://img.shields.io/badge/Robotics-Aerial%20Manipulation-blue)
![Control](https://img.shields.io/badge/Control-Adaptive%20PD%20%2B%20DOB-purple)
![Validation](https://img.shields.io/badge/Validation-Simulation%20Only-orange)

**ANKA V3** is a physics-based autonomous aerial manipulation project developed in GNU Octave. It investigates how a quadcopter equipped with a vacuum gripper can pick up, transport and release objects of unknown mass while maintaining flight stability and accurate three-dimensional trajectory tracking.

Rather than assuming that the payload mass is known in advance, the flight controller estimates the total system mass online and adapts its thrust and inertia compensation accordingly. The final system integrates disturbance estimation, autonomous mission supervision, bounded pickup retries and a three-dimensional mission visualisation framework.

> This project is a numerical simulation. No physical quadcopter flight tests or hardware validation have been conducted.

## Project objectives

- Estimate unknown payload mass online from simulated thrust and acceleration measurements.
- Compensate for changes in mass and rotational inertia during attachment and release.
- Generate smooth three-dimensional flight trajectories.
- Model vacuum pressure, suction forces, geometric contact and payload attachment.
- Execute feedback-driven autonomous pick-and-place missions.
- Investigate robustness to measurement noise, wind disturbances and manipulation faults.
- Evaluate performance quantitatively and visualise recorded mission behaviour.

## Video demonstrations

The animations are driven by recorded numerical simulation data, not predefined flight animations.

| Scenario | 3D mission animation | Telemetry dashboard |
| --- | --- | --- |
| Nominal mission | [Watch video](https://drive.google.com/file/d/18u7Jg6mtSF0LwbtJbBqvPL4CQdi12kVi/view?usp=drive_link) | [Watch video](https://drive.google.com/file/d/18u7Jg6mtSF0LwbtJbBqvPL4CQdi12kVi/view?usp=drive_link) |
| Wind disturbance | [Watch video](https://drive.google.com/file/d/1_pKjk1WPekQZehpmXQ5PGd3Sgazkm_66/view?usp=drive_link) | [Watch video](https://drive.google.com/file/d/1G2NijwQswXcKDce4z8vLrgzodPJQ57ZU/view?usp=drive_link) |
| Temporary contact failure | [Watch video](https://drive.google.com/file/d/1CUV3odIkkNv9VihCF5rL6qmNM5WdmajP/view?usp=drive_link) | [Watch video](https://drive.google.com/file/d/1WgBwVtHzqzdWmc1P-XaNYEbRxl5hz9h1/view?usp=drive_link) |

### Failure and recovery demonstrations

| Scenario | Video |
| --- | --- |
| Nominal operation | [Watch](https://drive.google.com/file/d/19HSb3CLYMwxsWzpoOdNHefw9Wcf-HTVe/view?usp=drive_link) |
| Temporary contact failure | [Watch](https://drive.google.com/file/d/1ncK-5opyFZTPhuYahNBSLU2s51EUW66V/view?usp=drive_link) |
| Permanent contact failure | [Watch](https://drive.google.com/file/d/1JghdZu3HQba8HbPqmv7lWS1YL8m4xmG6/view?usp=drive_link) |
| Temporary pump failure | [Watch](https://drive.google.com/file/d/1dVWMdT6uep8Kns0rvhAvkycahqSiZFg5/view?usp=drive_link) |
| Permanent pump failure | [Watch](https://drive.google.com/file/d/14aMck47Ts4cpl3qQq5mhLJ1N7JpU30fv/view?usp=drive_link) |

## System architecture

```mermaid
flowchart TD
    FSM[Autonomous mission supervisor / FSM] --> TG[Quintic trajectory generator]
    TG --> PC[Adaptive PD position controller]
    PC --> AC[Adaptive attitude controller]
    PC --> MA[Motor allocation]
    AC --> MA
    MA --> MOTOR[Four-rotor model]
    MOTOR --> DYN[Nonlinear 6-DOF dynamics]
    FSM --> GRIP[Vacuum gripper and contact model]
    GRIP --> DYN
    WIND[External wind disturbance] --> DYN
    DYN --> MEAS[Simulated measurements]
    MEAS --> RLS[RLS mass estimator]
    RLS --> PC
    RLS --> INERTIA[Payload-dependent inertia estimate]
    INERTIA --> AC
    MEAS --> DOB[Tuned disturbance observer]
    DOB --> PC
    MEAS --> PC
    MEAS --> AC
    MEAS --> FSM
    GRIP --> FSM
    DYN --> LOG[Simulation logging]
    FSM --> LOG
    GRIP --> LOG
    LOG --> VIS[3D animation and telemetry dashboard]
```

*Conceptual architecture; the diagram describes subsystem relationships rather than exact software call signatures.*

| Subsystem | Implementation approach |
| --- | --- |
| Flight dynamics | Nonlinear Newton–Euler rigid-body model, 6 degrees of freedom and 12 state variables |
| Actuation | Individual rotor thrust and reaction torque, X-configuration motor allocation and actuator limits |
| Mass estimation | Recursive Least Squares (RLS) with forgetting factor and bounded estimates |
| Adaptive control | Cascaded PD position and attitude control using estimated mass and derived inertia |
| Disturbance rejection | Tuned acceleration-based Disturbance Observer (DOB) |
| Trajectory generation | Quintic polynomial interpolation with continuous position, velocity and acceleration |
| Manipulation | First-order vacuum pressure dynamics, suction-force model and geometric contact validation |
| Mission autonomy | Feedback-driven finite state machine, timeouts, bounded retries and recovery verification |
| Visualisation | 3D quadcopter and payload animation, synchronised telemetry and recovery playback |

The true payload mass is used by the simulated physical environment. The adaptive flight controller uses the estimated mass rather than receiving the true mass directly. Payload inertia is derived from the mass estimate and assumed payload geometry, not independently identified as an arbitrary inertia tensor.

### Representative model parameters

| Parameter | Value |
| --- | ---: |
| Unloaded mass, including gripper | 1.2 kg |
| Configured payload mass range | 0–0.5 kg |
| Arm length | 0.25 m |
| Maximum total thrust | 30 N |
| Suction cup diameter | 30 mm |
| Maximum vacuum pressure difference | 40 kPa |
| Simulation time step | 0.01 s |
| RLS forgetting factor | 0.98 |
| Final DOB time constant | 0.04 s |
| Maximum pickup retries | 2 |

These are representative simulation parameters, not calibrated physical hardware specifications.

## Autonomous mission sequence

```mermaid
flowchart LR
    H[Hover] --> A[Approach]
    A --> D[Pickup descent]
    D --> G[Contact and attachment]
    G --> E[Mass estimation]
    E --> L[Lift]
    L --> T[Transport]
    T --> P[Delivery descent]
    P --> R[Release]
    R --> B[Return]
    B --> C[Mission complete]
    G -->|Recoverable pickup fault| Q{Retry budget available?}
    Q -->|Yes| A
    Q -->|No| F[Abort and recovery assessment]
```

This simplified diagram illustrates the nominal sequence and bounded pickup retries. Actual transitions depend on the measured simulation state, contact and pressure feedback, settling criteria and timeouts. Recovery is evaluated separately from successful mission completion.

## Repository structure

```text
ANKA_V3/
├── controllers/       # Flight controllers, motor allocation and disturbance compensation
├── estimation/        # Online parameter estimation
├── experiments/       # Validation scripts and mission simulation functions
├── mission/           # Mission management and trajectory generation
├── models/            # Dynamics, motors, payload, vacuum and contact models
├── results/           # Recorded experimental data
├── visualization/     # 3D animation, telemetry and recovery visualisation
├── parameters.m       # Simulation parameter configuration
└── README.md
```

The tree describes the principal local project components; additional repository files may also be present.

## Getting started

### Requirements

- [GNU Octave](https://octave.org/download) with a working graphics environment for plots and animations.
- Git, for cloning the repository.
- [Git LFS](https://git-lfs.com/) if downloading the large recorded `.mat` results stored through LFS.

### Clone the repository

```bash
git lfs install
git clone https://github.com/danchanlar/Autonomous-Quadcopter-Pick-Place-with-Adaptive-Payload-Compensation-.git
cd Autonomous-Quadcopter-Pick-Place-with-Adaptive-Payload-Compensation-
git lfs pull
```

Open GNU Octave, set its current directory to the repository root, then execute:

```octave
clear;
clc;
close all;
addpath(genpath(pwd));
```

### Run a nominal autonomous mission

```octave
RA = run_mission_retries(0.4, 0.05, 1, false, 0, 0);
animate_mission_3d(RA, 2);
```

### Run a mission with wind disturbance

```octave
RB = run_mission_retries(0.4, 0.05, 1, false, 0.5, 0);
animate_mission_dashboard(RB, 2);
```

### Demonstrate a temporary contact failure

```octave
RC = run_mission_retries(0.4, 0.05, 1, false, 0, 1);
animate_mission_dashboard(RC, 3);
```

### Reproduce a recorded recovery scenario

```octave
S = load('results/experiment_12_5_1.mat');
animate_mission_recovery(S.R{3}, 3, 'Permanent contact failure');
```

The recorded result file is required for this example. The animation speed changes playback only, not the numerical simulation.

### Execute the final statistical validation

```octave
test_final_robustness
```

This is the full 81-mission batch and may take substantially longer than a single mission. Preserve existing results if you wish to compare a new run with the original validation.

## Experimental development

The project was developed progressively, retaining failed experiments as evidence of limitations and the motivation for subsequent design changes.

| Experiment | Objective | Main documented outcome |
| --- | --- | --- |
| 1 | Online RLS mass estimation | Convergence after payload attachment and release |
| 2 | Adaptive altitude control | 89.03% altitude RMSE reduction versus fixed-mass PD |
| 3–6 | 6-DOF dynamics, motion, allocation and attitude | Fundamental model and controller validation |
| 7 | 3D position control | 17.223 mm final position error |
| 8–8.1 | Adaptive 3D flight | Baseline acceleration-limit issue identified and corrected |
| 9–9.1 | Smooth quintic trajectories | Adaptive 3D tracking RMSE of 0.053185 m |
| 10–10.2 | Gripper, contact and safety | 7/7 contact tests and 8/8 gripper safety tests passed |
| 11 | Fully autonomous mission | Feedback-driven pickup, delivery and return |
| 12.1 | Unknown payload robustness | 5/5 missions completed |
| 12.2–12.2.1 | Sensor noise and revised stability detection | Improved from 21/30 to 30/30 with the earlier controller |
| 12.3–12.3.4 | Wind, PID, DOB and tuning | Tuned adaptive PD + DOB V5.1 selected |
| 12.4 | Controller comparison | Six controller configurations compared |
| 12.5–12.5.1 | Fault handling and bounded retries | Temporary and persistent fault scenarios evaluated |
| 12.6 | Final statistical robustness | 54/81 missions completed and passed acceptance criteria |

### Controller evolution

The original adaptive PD controller compensated for payload changes but exhibited persistent horizontal error under wind disturbances. An intermediate adaptive PID controller introduced integral action, but this was insufficient to meet the mission's positioning requirements under the tested wind conditions. The final configuration returned to adaptive PD control with a tuned DOB (V5.1), integrated with the revised mission supervisor and bounded retry logic.

## Final robustness evaluation — Experiment 12.6

The final controller configuration was frozen before the validation experiment. A full factorial design covered:

| Factor | Tested values |
| --- | --- |
| Unknown payload mass | 0.15, 0.30, 0.45 kg |
| Acceleration noise standard deviation | 0.05, 0.20, 0.50 m/s² |
| Wind amplitude limit | 0, 0.25, 0.50 N |
| Matched random seeds | 201, 202, 203 |
| Total trials | 81 |

The wind parameter represents a simulated force amplitude, not a measured wind speed. Seeds were reused across parameter combinations, so the 81 trials should not be treated as 81 statistically independent observations.

### Mission outcomes

| Outcome | Result |
| --- | ---: |
| Successful missions | 54/81 |
| Overall success rate | 66.67% |
| Performance acceptance among completed missions | 100% |
| Failed missions | 27 |
| Missions involving retries | 15 |
| Verified recovery among failed missions | 12/27 |
| Recorded payload losses | 0 |
| Recorded ground violations | 0 |
| Recorded motor saturation events | 0 |

### Observed success by noise level

| Acceleration noise SD | Successful missions | Success rate |
| --- | ---: | ---: |
| 0.05 m/s² | 27/27 | 100% |
| 0.20 m/s² | 27/27 | 100% |
| 0.50 m/s² | 0/27 | 0% |
| **Overall** | **54/81** | **66.67%** |

All 54 lower-noise trials succeeded across the tested payload masses and wind amplitudes. All 27 highest-noise trials failed. The exact tolerance boundary between 0.20 and 0.50 m/s² remains untested.

### Performance of the 54 completed missions

| Metric | Mean | Standard deviation | Maximum |
| --- | ---: | ---: | ---: |
| Mission duration (s) | 62.0781 | 3.6824 | 71.2700 |
| 3D tracking RMSE (m) | 0.035624 | 0.003126 | 0.041207 |
| Altitude RMSE (m) | 0.011677 | 0.004404 | 0.017471 |
| Mass estimation RMSE (kg) | 0.027366 | 0.011319 | 0.042417 |
| Wind estimation RMSE (N) | 0.082555 | 0.049969 | 0.142612 |
| Final position error (m) | 0.015500 | 0.005444 | 0.024513 |
| Geometric release-position error (m) | 0.009592 | 0.005907 | 0.020206 |
| Final velocity (m/s) | 0.024192 | 0.011891 | 0.048632 |
| Holding-force margin (N) | 7.9945 | 2.7401 | 11.7437 |
| Maximum motor speed (rad/s) | 626.399 | 31.415 | 665.346 |
| Maximum thrust (N) | 15.7100 | 1.5738 | 17.6658 |

The average geometric release-position error was below 1 cm. This measures release geometry in simulation, not the final resting position of a physical object. Performance statistics are conditional on successful mission completion.

## Limitations and future work

- **High measurement noise:** the final architecture is sensitive to acceleration noise. Observer filtering and noise-adaptive bandwidth are potential improvements; causal contributions require further diagnostic tests.
- **Failure recovery:** only 12 of 27 failed final trials achieved verified recovery. Emergency recovery with an attached payload requires further development.
- **Model fidelity:** rigid-body, point-mass payload and simplified suction/contact assumptions omit several physical effects, including impact and settling dynamics.
- **Statistical scope:** only discrete parameter combinations and three matched seeds per combination were evaluated. No universal safety or reliability guarantee is implied.
- **Physical deployment:** calibrated sensors, motor and gripper characterisation, perception-based localisation, ROS 2 integration, hardware-in-the-loop testing and controlled physical validation remain future directions.

The earlier noise-only robustness experiment used a different controller architecture. Its 30/30 result should not be interpreted as the noise tolerance of the final DOB-based system.

## Technical documentation

The ANKA V3 technical report documents the mathematical derivations, software development stages, experiments, controller revisions, failure analysis and visualisation framework. The repository scripts and recorded data complement the report and support reproducibility.

## Author

**Danai Chanlaridou**  
[GitHub — danchanlar](https://github.com/danchanlar)

## License

No license is asserted by this README. Refer to the repository's license file, if one has been added, for reuse and distribution terms.
