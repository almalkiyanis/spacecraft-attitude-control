# Spacecraft Attitude Control - Roadmap

A forward-looking development plan. Detailed completed checklists have been moved to [MILESTONES.md](MILESTONES.md) and experimental evidence to [VALIDATION.md](VALIDATION.md), so this file stays focused on what's next.

## Current status

| # | Milestone | Status |
|---|---|---|
| 0 | Foundations | ✅ Complete |
| 1 | SO(3) rotation utilities | ✅ Complete |
| 2 | Quaternion algebra | ✅ Complete |
| 3 | Attitude representation conversions | ✅ Complete |
| 4 | Attitude kinematics | ✅ Complete |
| 5 | Rigid-body rotational dynamics | ✅ Complete |
| 6 | Numerical propagation | ✅ Complete |
| 7 | Generalized numerical propagation | ✅ Complete |
| 7.5 | Early 3D attitude replay | ✅ Complete |
| 8 | Space environment models | ✅ Complete |
| Viz II | Orbital replay and telemetry | ✅ Complete |
| 9 | Sensor models and PATATA-2 characterization | ✅ Complete |
| 10 | Attitude determination | ⏳ Next |
| 11 | State estimation | Planned |
| 12-15 | Guidance, control, actuators and modes | Planned |
| 16-18 | Integrated ADCS, robustness and visualization | Planned |

The full checklists and validation history are in [Completed milestones](MILESTONES.md), including [sensor models](MILESTONES.md#milestone-9---sensor-models) and [the orbital viewer checkpoint](MILESTONES.md#visualization-checkpoint-ii---orbital-and-environmental-replay).

Milestone 9 added six CTest targets containing **55 GoogleTest cases**. The latest reported local run passed **19/19 CTest targets**. PATATA-2 produced synchronized truth and sensor data over three orbits (6,001 samples); [its characterization](VALIDATION.md#patata-2-sensor-characterization) agrees with the configured noise levels. The optional hardware effects and independent sensor rates are deferred.

The [v0.1.0 release](https://github.com/almalkiyanis/spacecraft-attitude-control/releases/tag/v0.1.0) covers the original propagation core. The target for `v0.2.0` remains environment, sensors, attitude determination and estimation. The viewer is still a truth-only offline replay, not yet a display of estimated attitude or sensor measurements.

---

## Immediate next task

Milestone 10: attitude determination.

1. Derive the two-vector attitude geometry in the project's passive convention, with reference directions in I and measured directions in B.
2. Implement and validate TRIAD with known attitudes, quaternion double-cover-aware comparisons, and collinear or near-collinear observation handling.
3. Formulate Wahba's weighted attitude problem and implement QUEST or an equivalent eigenvalue-based method.
4. Use the PATATA-2 magnetometer and Sun direction measurements with their inertial references; normalize vector observations appropriately. Compare reconstructed attitude with simulation truth using unsigned principal rotation-angle error. True attitude, true angular velocity and logged true biases are evaluation data, not estimator inputs.
5. Quantify the effect of noise and vector geometry; prepare the interfaces for Milestone 11.

The v0.2.0 target is reached after the environment, sensor, attitude determination and state-estimation stages.

---

## Future milestones

## Milestone 10 - Attitude determination

**Status: NEXT**

- TRIAD and two-vector attitude reconstruction.
- Wahba's problem and QUEST (or an equivalent eigenvalue-based method).
- Noisy vector observations and degenerate/near-collinear cases.
- Validate double-cover-aware attitude error and compare methods against truth.

## Milestone 11 - State estimation

**Status: PLANNED**

- Linear Kalman-filter fundamentals, then nonlinear attitude estimation.
- Quaternion-based multiplicative extended Kalman filter (MEKF), with gyro-bias estimation where appropriate.
- Prediction/update timing, covariance handling and sensor fusion.
- Compare attitude and bias estimation with truth, test innovation and covariance consistency, and assess noise sensitivity.

Target release: `v0.2.0 - environment, sensors and attitude estimation`.

## Milestone 12 - Guidance and reference maneuvers

**Status: PLANNED**

- Inertial and orbital-frame pointing references.
- Reference attitude, angular rate and quaternion maneuver interpolation.
- Validate frame conventions, interpolation endpoints, sign continuity and maneuver feasibility assumptions.

## Milestone 13 - Ideal torque attitude control

**Status: PLANNED**

- Attitude error quaternion, shortest-rotation convention and angular-rate error.
- Quaternion PD feedback with ideal torque commands; derive and test stability/settling for representative cases.
- Assess overshoot, settling time, pointing error and control effort; optional linearized/LQR comparison later.

## Milestone 14 - Actuator models

**Status: PLANNED**

- Reaction wheel torque, stored momentum, actuator limits and coupled spacecraft/wheel dynamics.
- Magnetorquer dipole commands and the torque constraint from the local magnetic field.
- Validate command signs, angular momentum accounting, saturation and achievable torque.

## Milestone 15 - Operational attitude control modes

**Status: PLANNED**

- B-dot magnetic detumbling, wheel-based pointing and momentum unloading.
- Mode switching and saturation-aware allocation.
- Compare detumbling time, pointing performance and wheel momentum evolution in reproducible scenarios.

Target release: `v0.3.0 - guidance, actuators and attitude control`.

## Milestone 16 - Closed-loop ADCS integration

**Status: PLANNED**

- Connect environment, truth propagation, sensor models, estimator, guidance, controller and actuators.
- Support multiple sampling rates and deterministic logging of truth, estimated state, commands and measurements.
- Validate detumbling, slew acquisition and fine pointing with noisy measurements and actuator limits.

## Milestone 17 - Robustness and Monte Carlo validation

**Status: PLANNED**

- Vary initial attitude/rates, physical parameters, biases, sensor noise, disturbances and actuator limits.
- Use repeatable random seeds, quantitative performance metrics and scenario pass/fail criteria.
- Assess parameter sensitivity, estimator consistency, pointing accuracy and control effort; document failures and model limitations.

## Milestone 18 - Interactive 3D simulator and final validation

**Status: PLANNED**

- Expand the early attitude replay into an interactive visualization for the integrated ADCS.
- Display spacecraft attitude, reference frames, orbit where available, target/reference attitude, angular velocity, sensor/estimation data and actuator telemetry.
- Provide scenario selection, replay controls and synchronized diagnostic plots; keep numerical truth in the C++ core.
- Verify frame conventions and replay consistency with known cases; assess reproducibility, performance, documentation and regression coverage across the full stack.

Target release: `v1.0.0 - integrated ADCS simulation and visualization`.

---

## Portfolio target

The final repository should demonstrate that each major subsystem has been:

1. mathematically defined,
2. implemented,
3. independently validated,
4. integrated,
5. documented.

The repository should allow a technical reviewer to inspect:

- frame and attitude conventions,
- SO(3) implementation,
- quaternion algebra,
- analytical validation cases,
- rigid-body dynamics,
- sensor models,
- attitude determination / estimation,
- actuator models,
- controllers,
- closed-loop performance,
- Monte Carlo results,
- validated 3D simulation and telemetry replay.

---

## Goal

Develop a C++ spacecraft Attitude Determination and Control System (ADCS) simulation, using Python for analysis and validation.

The project is also intended to serve as a long-term learning and portfolio project for GNC/AOCS, spacecraft dynamics, scientific C++, estimation and control.

## Development philosophy

Learn --> derive --> implement --> validate --> document --> commit.

The project should progress by small validated milestones rather than by adding large amounts of functionality at once.

Target workload: approximately 5-8 hours per week.

---

## Technical decisions

- C++ is the simulation core.
- Python is used mainly for validation, plotting, analysis and later Monte Carlo studies.
- Svelte/Three.js (Vite) provide offline trajectory visualization; numerical truth remains in the C++ core. Viewer unit tests use the native Node.js test runner.
- Eigen is used for vectors and matrices. A custom Vector3 implementation will not be created.
- GoogleTest + CTest are used for unit testing.
- CMake is used for project configuration and builds.
- Attitude/frame conventions are documented explicitly in `docs/conventions.md`.
- Mathematical correctness and validation take priority over feature count.
- New C++ abstractions are added only when there is a real use case for them.

---

## Main phases

1. Attitude representations and SO(3)
2. Rigid-body attitude dynamics
3. Numerical propagation
4. Environment and sensor models
5. Attitude determination
6. State estimation
7. Actuators
8. Attitude control
9. Closed-loop ADCS simulation
10. Validation, Monte Carlo and documentation
11. Interactive 3D visualization and telemetry replay

---

## Learning resources

### Phase 1 - Attitude representations

Completed / used:

- Modern Robotics - Chapter 3
  - 3.2.1 Rotation Matrices
  - 3.2.2 Angular Velocities
  - 3.2.3 Exponential Coordinates of Rotation
- Hanspeter Schaub - Attitude Dynamics Fundamentals
  - Sections 1.1 through 1.2.4
  - Rotating frames
  - Direction cosine matrices
  - Euler angles
  - Principal rotation parameters
  - Quaternions / Euler parameters

### Phase 2+

Planned:

- University of Colorado Boulder - Spacecraft Dynamics and Control
- Markley & Crassidis - Fundamentals of Spacecraft Attitude Determination and Control
- MIT Underactuated Robotics - selected control topics later in the project
- Kalman and Bayesian Filters in Python - selected estimation topics later in the project

---
