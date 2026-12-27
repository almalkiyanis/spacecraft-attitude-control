# Spacecraft Attitude Control

A C++17 spacecraft **Attitude Determination and Control System (ADCS)** simulator, built from first principles, with Python for validation and analysis.

The goal is a complete closed-loop ADCS simulation (dynamics, sensors, estimation, actuators and control) where each subsystem is mathematically defined, implemented, independently validated and documented before being integrated.

> **Status:** numerical propagation in progress (Milestone 6). Attitude representations, attitude kinematics, coupled rigid-body dynamics and fixed-step Euler and RK4 integrators are implemented and unit-tested. Both integrators have been checked against analytical solutions and their expected convergence orders. A fixed-step simulator now produces complete timestamped trajectories with either method, and a CSV exporter saves them for post-processing. Next up: runnable simulation examples, Python plots and conservation checks. See the [roadmap](docs/ROADMAP.md).

---

## Highlights

- **Explicit, documented conventions.** Frames, passive vs active rotations, Hamilton scalar-first quaternions, angular velocity and quaternion kinematics are all defined in [`docs/conventions.md`](docs/conventions.md). Every function follows that document.
- **Validation first.** Tests check mathematical properties (orthogonality, `det(R) = +1`, norm preservation, non-commutativity, double cover), not only hand-picked values.
- **Verified attitude kinematics.** DCM and quaternion derivatives are tested against finite differences at non-identity attitudes. Analytical constant-rate propagation is checked against rotation matrices, norm preservation, time composition and reversibility.
- **Validated rotational dynamics.** Inertia-tensor validation, angular momentum, rotational kinetic energy and Euler's rigid-body equations are implemented in a separate dynamics module. Cholesky factorization solves the angular-acceleration system without explicitly inverting the inertia tensor.
- **Validated numerical propagation.** Forward Euler and fourth-order Runge-Kutta advance the coupled attitude and angular-rate state, with quaternion renormalization. Analytical benchmarks verify first- and fourth-order attitude convergence, respectively, and RK4's improved accuracy in the tested scenario.
- **Trajectory simulation.** A selectable Euler/RK4 simulation loop returns the initial state and every propagated state, with timestamps in seconds. Tests verify sampling, zero-step behavior and a complete forced-motion trajectory against its analytical solution.
- **Precision-preserving CSV export.** A stable eight-column schema records time, scalar-first attitude and body-frame angular velocity. Floating-point output uses `max_digits10` and a locale-independent decimal point; tests check exact numerical round trips for representative values.
- **Industry-style tooling.** Eigen, CMake, GoogleTest and CTest.

---

## Conventions at a glance

| Item | Convention |
|---|---|
| Frames | `I` inertial (fixed), `B` body |
| Attitude | Passive DCM `R_BI`: `v_B = R_BI v_I`, chained as `R_CI = R_CB R_BI` |
| Quaternion | Hamilton, scalar-first `q = [q0, q1, q2, q3]`, unit norm for attitudes |
| `q_BI` | `v_B = q_BI ⊗ v_I ⊗ q_BI*` (mirrors `R_BI`) |
| Angular velocity | `ω_B`: body rate relative to `I`, expressed in `B` (what a gyro measures) |
| Kinematics | `Ṙ_BI = -[ω_B]× R_BI`, `q̇_BI = -½ (0, ω_B) ⊗ q_BI` |
| Dynamics | `I_B ω̇_B = τ_B - ω_B × (I_B ω_B)`, with constant body-frame inertia about the center of mass |
| Units | SI units internally (radians, seconds, kg·m², N·m); degrees only at user-facing I/O |

`q` and `-q` represent the same attitude. Attitude comparisons account for this explicitly; future control laws must do likewise. Full details and derivations are in [`docs/conventions.md`](docs/conventions.md).

---

## Progress

| # | Milestone | Status |
|---|---|---|
| 0 | Foundations: frames, SO(3), conventions, toolchain | ✅ Complete |
| 1 | SO(3) utilities: `skew`, Rodrigues axis-angle → rotation matrix | ✅ Complete |
| 2 | Quaternion algebra: Hamilton product, conjugate, inverse, normalization | ✅ Complete |
| 3 | Representation conversions: quaternion ↔ rotation matrix, axis-angle, Euler angles | ✅ Complete |
| 4 | Attitude kinematics: DCM/quaternion derivatives, analytical constant-body-rate propagation | ✅ Complete |
| 5 | Rigid-body dynamics: Euler equations, torque-free motion and coupled state | ✅ Complete |
| 6 | Numerical propagation: Euler, RK4, simulation loop, CSV output, Python plots | 🔄 In progress (core implementation complete; analysis pending) |
| — | Environment & sensors · TRIAD / QUEST · EKF / MEKF · reaction wheels & magnetorquers · PD / B-dot / LQR · closed-loop & Monte Carlo | ⏳ Later phases |

Milestone 3 is complete: bidirectional quaternion/rotation-matrix and quaternion/axis-angle conversions, double-cover-aware attitude comparison (`Quaternion::representsSameRotation()`), and ZYX Euler-angle conversions. Unit tests cover round trips, quaternion/matrix composition, small-angle and near-180° cases, both Euler gimbal-lock configurations, non-canonical Euler inputs and invalid inputs. See the [conventions](docs/conventions.md) for the active/passive interpretation and canonical angle ranges.

Milestone 4 is complete: `rotationMatrixDerivative()`, `Quaternion::derivative()` and `Quaternion::propagateConstantRate()` implement the passive attitude kinematics. Tests cover zero rate and zero time step, tangent-space orthogonality, derivative magnitude, finite-difference consistency, invalid inputs, analytical propagation, composition and reversibility. State coupling and general numerical integration are implemented in the subsequent milestones.

Milestone 5 is complete: `isValidInertiaTensor()`, `angularMomentum()`, `rotationalKineticEnergy()` and `angularVelocityDerivative()` implement rigid-body dynamics in `sac::dynamics`. `RigidBodyState` combines a unit attitude quaternion with body-frame angular velocity, and `stateDerivative()` returns their coupled differential equations in `RigidBodyStateDerivative`. The 38 rigid-body unit tests cover inertia validation, known physical cases, gyroscopic coupling, instantaneous conservation laws, the mechanical power balance, coupled state derivatives and invalid inputs.

Milestone 6 is in progress: `eulerStep()` and `rk4Step()` in `sac::propagation` advance the coupled state using a constant body-frame torque over each step. Euler normalizes the output attitude; RK4 also normalizes the intermediate attitudes before derivative evaluation. The 22 integrator tests cover stationary and zero-time states, analytical and known-step solutions, forced motion, timestep refinement, accuracy comparison and invalid inputs. At the same timestep of 0.1 s, RK4 has less than 1/100000 of Euler's attitude coefficient error in the tested constant-torque benchmark.

The new `simulate()` function selects Euler or RK4 through `IntegrationMethod` and returns a `std::vector<SimulationSample>` containing the initial state and all subsequent propagated states. Nine simulator tests verify the sample count and timestamps, zero-step preservation, stationary trajectories, the complete analytical constant-torque trajectory, quaternion unit norm and input validation.

The new `writeTrajectoryCsv()` exports the timestamped trajectory to an eight-column CSV (`time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z`). Three CSV tests verify the expected file contents, exact recovery of representative double-precision values and error handling for an invalid output path. The developer reported all six CTest executables passing after the CSV implementation (34 propagation tests in total: 22 integrator, 9 simulator and 3 CSV tests). Runnable simulation examples, Python visualization and broader trajectory-level conservation checks remain pending.

---

## Repository layout

```
include/sac/attitude/   Attitude representation and kinematics headers
include/sac/dynamics/   Rigid-body rotational dynamics header (RigidBody.hpp)
include/sac/propagation/ Integrator, simulator and CSV export interfaces
src/attitude/           Attitude implementations
src/dynamics/           Rigid-body dynamics implementation
src/propagation/        Euler and RK4 integrators, trajectory simulator, CSV export
tests/attitude/         Rotation and quaternion unit tests
tests/dynamics/         Rigid-body dynamics unit tests
tests/propagation/      Integrator, convergence, simulator and CSV export tests
docs/conventions.md     Mathematical and physical conventions
docs/ROADMAP.md         Milestones, validation plan and learning resources
```

---

## Build and test

**Requirements:** a C++17 compiler, CMake ≥ 3.20, Eigen 3 and GoogleTest.

On Ubuntu / WSL2:

```bash
sudo apt install build-essential cmake libeigen3-dev libgtest-dev

git clone https://github.com/almalkiyanis/spacecraft-attitude-control.git
cd spacecraft-attitude-control

cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

---

## References

- H. Schaub, *Attitude Dynamics Fundamentals*
- K. Lynch & F. Park, *Modern Robotics*, ch. 3
- F. L. Markley & J. L. Crassidis, *Fundamentals of Spacecraft Attitude Determination and Control* (upcoming phases)

---

## Author

**Yanis Al Malki**: 

- Physics graduate (Magistère de Physique Fondamentale, Université Paris-Saclay)

- MSc student in Space Science and Technology at Universidad de Alcalá, focusing on GNC/AOCS.
