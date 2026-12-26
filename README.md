# Spacecraft Attitude Control

A C++17 spacecraft **Attitude Determination and Control System (ADCS)** simulator, built from first principles, with Python for validation and analysis.

The goal is a complete closed-loop ADCS simulation (dynamics, sensors, estimation, actuators and control) where each subsystem is mathematically defined, implemented, independently validated and documented before being integrated.

> **Status:** early development. Attitude representations, differential attitude kinematics (DCM and quaternion) and analytical constant-body-rate propagation are implemented and unit-tested. The coupled rigid-body attitude and angular-rate dynamics are implemented and unit-tested at the differential level. Next up: numerical time integration and trajectory validation. See the [roadmap](docs/ROADMAP.md).

---

## Highlights

- **Explicit, documented conventions.** Frames, passive vs active rotations, Hamilton scalar-first quaternions, angular velocity and quaternion kinematics are all defined in [`docs/conventions.md`](docs/conventions.md). Every function follows that document.
- **Validation first.** Tests check mathematical properties (orthogonality, `det(R) = +1`, norm preservation, non-commutativity, double cover), not only hand-picked values.
- **Verified attitude kinematics.** DCM and quaternion derivatives are tested against finite differences at non-identity attitudes. Analytical constant-rate propagation is checked against rotation matrices, norm preservation, time composition and reversibility.
- **Validated rotational dynamics.** Inertia-tensor validation, angular momentum, rotational kinetic energy and Euler's rigid-body equations are implemented in a separate dynamics module. Cholesky factorization solves the angular-acceleration system without explicitly inverting the inertia tensor.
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
| 6 | Numerical propagation: Euler, RK4, CSV output, Python plots | ⏳ Next |
| — | Environment & sensors · TRIAD / QUEST · EKF / MEKF · reaction wheels & magnetorquers · PD / B-dot / LQR · closed-loop & Monte Carlo | ⏳ Later phases |

Milestone 3 is complete: bidirectional quaternion/rotation-matrix and quaternion/axis-angle conversions, double-cover-aware attitude comparison (`Quaternion::representsSameRotation()`), and ZYX Euler-angle conversions. Unit tests cover round trips, quaternion/matrix composition, small-angle and near-180° cases, both Euler gimbal-lock configurations, non-canonical Euler inputs and invalid inputs. See the [conventions](docs/conventions.md) for the active/passive interpretation and canonical angle ranges.

Milestone 4 is complete: `rotationMatrixDerivative()`, `Quaternion::derivative()` and `Quaternion::propagateConstantRate()` implement the passive attitude kinematics. Tests cover zero rate and zero time step, tangent-space orthogonality, derivative magnitude, finite-difference consistency, invalid inputs, analytical propagation, composition and reversibility. State coupling and general-purpose numerical integrators are reserved for Milestones 5 and 6.

Milestone 5 is complete: `isValidInertiaTensor()`, `angularMomentum()`, `rotationalKineticEnergy()` and `angularVelocityDerivative()` implement rigid-body dynamics in `sac::dynamics`. `RigidBodyState` combines a unit attitude quaternion with body-frame angular velocity, and `stateDerivative()` returns their coupled differential equations in `RigidBodyStateDerivative`. The 38 rigid-body unit tests cover inertia validation, known physical cases, gyroscopic coupling, instantaneous conservation laws, the mechanical power balance, coupled state derivatives and invalid inputs. All three CTest executables pass. Finite-time trajectory validation and numerical integration are the next milestone.

---

## Repository layout

```
include/sac/attitude/   Attitude representation and kinematics headers
include/sac/dynamics/   Rigid-body rotational dynamics header (RigidBody.hpp)
src/attitude/           Attitude implementations
src/dynamics/           Rigid-body dynamics implementation
tests/attitude/         Rotation and quaternion unit tests
tests/dynamics/         Rigid-body dynamics unit tests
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
