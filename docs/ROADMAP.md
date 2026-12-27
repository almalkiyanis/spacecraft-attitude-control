# Spacecraft Attitude Control - Roadmap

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

# Current status

## Milestone 0 - Foundations

**Status: COMPLETE**

Goal:

Build a mathematically and computationally consistent foundation for attitude representation.

Completed topics:

- [x] Reference frames
- [x] Right-handed coordinate systems
- [x] Passive vs active rotations
- [x] SO(3)
- [x] Rotation matrices
- [x] Direction Cosine Matrix convention
- [x] Angular velocity convention
- [x] Axis-angle representation
- [x] Skew-symmetric cross-product matrix
- [x] Rodrigues' formula
- [x] Quaternion convention
- [x] Hamilton product convention
- [x] Scalar-first component ordering
- [x] Relationship between frame transformations and active rotations
- [x] Double-cover property of quaternions

Documentation:

- [x] `docs/conventions.md`

Development environment:

- [x] WSL2 / Ubuntu
- [x] GCC / G++
- [x] CMake
- [x] Git / GitHub over SSH
- [x] VS Code
- [x] Eigen
- [x] GoogleTest
- [x] CTest

---

## Milestone 1 - SO(3) rotation utilities

**Status: COMPLETE**

Implemented:

- [x] `skew(v)`
- [x] `axisAngleToRotationMatrix(axis, angle)`
- [x] Axis normalization / invalid-axis handling
- [x] Separation between `.hpp` interface and `.cpp` implementation
- [x] `sac::attitude` namespace

Validated with unit tests:

- [x] Zero angle produces the identity matrix
- [x] `R^T R = I`
- [x] `det(R) = +1`
- [x] 90 degree rotation around z gives the expected result
- [x] Rotation preserves vector norm
- [x] Skew matrix reproduces the vector cross product
- [x] Non-normalized input axes are handled correctly

Build/test status:

- [x] `test_rotation`
- [x] CTest integration
- [x] Tests passing
- [x] Changes committed and pushed to GitHub

---

## Milestone 2 - Quaternion algebra

**Status: COMPLETE**

Design decisions:

- [x] Custom `Quaternion` class
- [x] Explicit scalar-first storage
- [x] Hamilton multiplication convention
- [x] Immutable/value-style API
- [x] Constructor does not force unit norm
- [x] General mathematical quaternions are allowed
- [x] No exact `operator==` for floating-point comparison
- [x] No addition/subtraction/scalar operators until a real use case appears

Implemented:

- [x] Identity quaternion
- [x] Component accessors
- [x] `norm()`
- [x] `squaredNorm()`
- [x] `isUnit()`
- [x] `conjugate()`
- [x] General `inverse()`
- [x] `normalized()`
- [x] Hamilton product
- [x] `isApprox()`

Validated with unit tests:

- [x] Identity quaternion
- [x] Norm / squared norm
- [x] Unit-quaternion detection
- [x] Conjugation
- [x] Normalization
- [x] General inverse
- [x] `q * q^-1 = identity`
- [x] Hamilton product
- [x] Non-commutativity of quaternion multiplication
- [x] Approximate coefficient comparison

Build/test status:

- [x] `test_quaternion`
- [x] `test_rotation`
- [x] 100% CTest pass rate
- [x] Changes committed / ready to remain part of main development history

---

# Completed attitude representation phase

## Milestone 3 - Attitude representation conversions

**Status: COMPLETE**

Goal:

Connect the mathematical attitude representations already implemented and prove that they are mutually consistent.

### Theory to consolidate

- Quaternion as principal rotation representation
- Quaternion <-> rotation matrix relationship
- Passive DCM vs active rotation matrix interpretation
- Double-cover property: `q` and `-q`
- Euler-angle sequence conventions
- Euler-angle singularities / gimbal lock

### Implementation

Quaternion-related:

- [x] Quaternion --> active rotation matrix
- [x] Active rotation matrix --> quaternion
- [x] Axis-angle --> quaternion
- [x] Quaternion --> axis-angle
- [x] Rotation-equivalence helper: `representsSameRotation()`

Frame/attitude interpretation:

- [x] Document active/passive interpretation and inverse conversion via transpose (matrix) or conjugate (unit quaternion)
- [x] Document the representation conventions in `docs/conventions.md`

Euler angles:

- [x] Choose and document the primary Euler sequence: ZYX (3-2-1)
- [x] Euler angles --> rotation matrix: `eulerZYXToRotationMatrix()`
- [x] Rotation matrix --> Euler angles: `rotationMatrixToEulerZYX()`
- [x] Document and test both gimbal-lock configurations (pitch = ±pi/2)

### Required validation

- [x] `q --> R --> q` round trip
- [x] `R --> q --> R` round trip
- [x] Rotation-matrix conversion near pi about all principal axes
- [x] Reject non-orthogonal matrices, reflections and non-finite inputs
- [x] Double-cover-aware comparison tests committed to the repository
- [x] `q` and `-q` produce the same rotation matrix
- [x] Axis-angle and quaternion produce the same rotation matrix
- [x] Known 90 degree rotations around principal axes
- [x] Composition through quaternions matches composition through matrices
- [x] Rotation matrices remain in SO(3)
- [x] Euler-angle conversion reproduces known cases
- [x] Euler round trips within and outside the canonical range
- [x] Reject non-finite Euler angles and invalid matrices
- [x] Gimbal-lock behavior is explicitly documented and tested at both signs
- [x] Both CTest executables pass (`test_rotation` and `test_quaternion`)

### Important comparison rule

Quaternion coefficient equality and attitude equality are different concepts.

`isApprox()` compares quaternion coefficients only.

`representsSameRotation()` implements a double-cover-aware comparison of unit quaternions, using the smaller of the distances between their normalized coefficient vectors and their negatives. Its tolerance is a coefficient-space distance, not an angle in radians.

---

# Completed attitude kinematics phase

## Milestone 4 - Attitude kinematics

**Status: COMPLETE**

Theory:

- DCM differential kinematics
- Quaternion differential kinematics
- Angular velocity expressed in body and inertial frames
- Consistency with the passive `R_BI` convention
- Unit-quaternion geometry: the tangent space of S^3 and derivative norm
- Analytical constant-body-rate solution (left multiplication by the incremental rotation)

Implemented:

- [x] DCM derivative: `rotationMatrixDerivative()` using `R'_BI = -[omega_B]_x R_BI`
- [x] Quaternion derivative: `Quaternion::derivative()` using `q'_BI = -0.5 (0, omega_B) ⊗ q_BI`
- [x] Analytical constant-body-rate propagation: `Quaternion::propagateConstantRate()`
- [x] Validate the attitude, angular velocity and propagation time inputs
- [x] Handle zero angular velocity, zero time step and signed time intervals

Validation:

- [x] Zero angular velocity produces zero attitude derivative
- [x] Known derivatives at identity verify the passive sign
- [x] Finite-difference consistency at non-identity attitudes (sign and multiplication side)
- [x] Quaternion derivative is orthogonal to the unit quaternion and its norm is half the angular speed
- [x] Agreement between quaternion and matrix derivatives
- [x] Analytical constant-body-rate rotation and agreement with matrix composition
- [x] Unit norm preserved in the tested analytical propagation cases
- [x] Time composition and reversibility of constant-rate propagation
- [x] Rejection of invalid inputs, including non-finite angular speed caused by norm overflow
- [x] Both CTest executables pass (`test_rotation` and `test_quaternion`)

Scope decision:

- The current attitude is represented directly by a unit Quaternion or a DCM.
- A dedicated coupled attitude and angular-rate state belongs in Milestone 5, alongside rotational dynamics.
- The general time integration interface and numerical renormalization policy belong in Milestone 6. Constant-body-rate propagation is analytical, not a general integrator.

---

# Completed rotational dynamics phase

## Milestone 5 - Rigid-body rotational dynamics

**Status: COMPLETE**

Theory:

- Inertia tensor and principal moments
- Angular momentum about the center of mass
- Rotational kinetic energy and mechanical power
- Transport theorem and the Euler rigid-body equations
- Torque-free motion and gyroscopic coupling
- Cholesky factorization for symmetric positive-definite linear systems

Implemented in `sac::dynamics` (library target `sac_dynamics`):

- [x] Inertia tensor validation: `isValidInertiaTensor()` (finite components, numerical symmetry, strictly positive principal moments and triangle inequalities)
- [x] Body-frame angular momentum: `angularMomentum()`
- [x] Rotational kinetic energy: `rotationalKineticEnergy()`
- [x] Angular-rate dynamics: `angularVelocityDerivative()`
- [x] Torque-free angular-rate derivative as the zero-torque case of Euler's equations
- [x] Solve the angular-acceleration system with Eigen's LLT Cholesky factorization
- [x] Dedicated `test_rigid_body` executable integrated with CTest
- [x] Coupled attitude + angular-rate state (`RigidBodyState`: unit `q_BI` and body-frame `omega_B`)
- [x] Coupled state derivative: `stateDerivative()` returns a `RigidBodyStateDerivative` using the existing quaternion and angular-rate derivatives

Validation:

- [x] Valid diagonal, non-diagonal and planar inertia tensors
- [x] Reject non-symmetric, singular, indefinite, physically impossible and non-finite inertia tensors
- [x] Known angular momentum and kinetic energy values; quadratic scaling of energy
- [x] Principal-axis rotation and spherical-inertia special case
- [x] Known torque-free acceleration away from principal axes
- [x] Applied torque alone and combined with gyroscopic coupling for non-diagonal inertia
- [x] Instantaneous conservation of inertial angular momentum and rotational kinetic energy in torque-free motion
- [x] Mechanical power balance with an applied torque
- [x] Invalid input rejection for the public dynamics functions
- [x] Coupled state derivative for a stationary rigid body, torque-free spherical and asymmetric bodies, and torque applied from rest
- [x] Rejection of invalid attitude, inertia, angular velocity and torque through the coupled derivative
- [x] All three CTest executables pass, including 38 rigid-body tests

Scope note: conservation laws have been checked at the differential level. Time integration of torque-free and forced motion, and verification of conservation along simulated trajectories, belong in Milestone 6.

Numerical follow-up: the current triangle-inequality check uses a strict floating-point comparison. A scale-aware tolerance for near-planar tensors and consistent treatment of matrices accepted as approximately symmetric should be considered before relying on borderline inertia inputs.

---

# Current phase

## Milestone 6 - Numerical propagation

**Status: IN PROGRESS (core implementation complete; examples and physical validation pending)**

Topics:

- Initial-value problems and forward Euler integration
- Classical fourth-order Runge-Kutta (RK4)
- Step-size sensitivity, local truncation error and global error
- Quaternion renormalization policy, including intermediate RK4 stages and the unit-attitude precondition of `stateDerivative()`
- Trajectory-level analytical validation and CSV serialization (implemented)
- Simulation examples, Python analysis and conservation diagnostics (pending)

Implemented in `sac::propagation` (library target `sac_propagation`):

- [x] Fixed-step integration interface for the coupled attitude and angular-rate state
- [x] Forward Euler: `eulerStep()`, with final attitude normalization
- [x] Fourth-order Runge-Kutta: `rk4Step()`, with normalized intermediate and final attitudes
- [x] Reuse `stateDerivative()` for the coupled dynamics; do not normalize quaternion derivatives
- [x] Finite signed timesteps, with zero timestep returning the validated input state
- [x] Inertia and body-frame torque held constant during each integration step
- [x] Dedicated `test_integrator` executable integrated with CTest (11 Euler tests and 11 RK4 tests)
- [x] Fixed-step simulation loop: `simulate()` with `IntegrationMethod::Euler` and `IntegrationMethod::RK4`
- [x] Timestamped `SimulationSample` trajectory, including the initial state and all propagated states (`num_steps + 1` samples)
- [x] Positive finite simulation timestep, constant body-frame torque throughout the trajectory and bounds checks before storage allocation
- [x] Dedicated `test_simulator` executable integrated with CTest (9 tests)
- [x] CSV export for Python analysis: `writeTrajectoryCsv()` with `std::filesystem::path`
- [x] Stable schema: timestamp, scalar-first quaternion and body-frame angular velocity
- [x] Round-trip precision using `std::numeric_limits<double>::max_digits10` and classic locale; check output stream opening and write/close status
- [x] Dedicated `test_trajectory_csv` executable integrated with CTest (3 tests)

Validation:

- [x] Stationary state and zero timestep for both integrators
- [x] Known normalized Euler constant-rate update and acceleration from rest
- [x] RK4 agreement with analytical constant-body-rate and principal-axis constant-torque solutions
- [x] Unit quaternion checks in single-step cases
- [x] First-order Euler and fourth-order RK4 attitude convergence in the constant-torque benchmark
- [x] RK4 attitude coefficient error less than 1/100000 of Euler's error at the same timestep in the tested scenario
- [x] Invalid inertia, non-unit initial attitude, non-finite timestep, angular velocity and torque rejected by both integrators
- [x] Euler final angular-rate overflow rejection
- [x] Correct sample count, initial and final timestamps, and intermediate sample times
- [x] Zero-step simulation preserves the validated initial state; stationary Euler trajectory preserves attitude and zero rate
- [x] RK4 constant-torque trajectory matches the analytical quaternion and body rate at every sample; unit norm checked throughout the benchmark
- [x] Reject invalid simulation timestep, invalid physical inputs (including zero-step requests), undefined integration methods, excessive step counts and non-finite total simulation time
- [x] CSV header, column order, expected values and exact number of rows
- [x] Exact numerical round trip for representative double-precision values, including small and negative values
- [x] Reject an invalid CSV output path
- [x] All six CTest executables passing, as reported after the CSV implementation (34 propagation tests)
- [ ] Run reproducible, standalone simulation examples and export their trajectories
- [ ] Multi-step constant-body-rate trajectories against the analytical propagator
- [ ] Systematic error vs timestep study and Python convergence plots
- [ ] Longer trajectory quaternion norm behavior and comparison between integrators
- [ ] Inertial angular momentum and rotational kinetic energy conservation along torque-free trajectories
- [ ] Python plots (attitude, angular rate, norm, energy and inertial angular momentum)

Convergence benchmark: spherical inertia `4 Id_3`, identity initial attitude, zero initial angular velocity and constant body-frame torque `(0, 0, 4)` N m. At 1 s, the analytical attitude is `(cos(0.25), 0, 0, -sin(0.25))`. Euler's timestep refinement from 0.1 s to 0.05 s gives an error ratio near 2; RK4 refinement from 0.2 s to 0.1 s gives a ratio near 16. The tests compare coefficient-space errors with the analytical quaternion, not angular errors in radians. The simulator additionally verifies the analytical attitude and body rate at all 11 samples of the 1 s RK4 trajectory (dt = 0.1 s), including unit quaternion norm.

Numerical follow-up: both integrators reject a non-finite final angular velocity. RK4 intermediate numerical failures may currently surface as input-validation exceptions inherited from the dynamics/quaternion APIs. Consistent classification of intermediate arithmetic failures and additional overflow tests remain a robustness improvement.

Build cleanup: the redundant quaternion source has been removed from `sac_dynamics`; it links `sac_attitude` instead. The propagation library links `sac_dynamics`. Accidentally tracked CMake artifacts under `uild/` were removed in the CSV implementation commit; the regular `build/` directory is ignored.

Planned release:

`v0.1.0 - attitude kinematics and rigid-body propagation`

---

# Later phases

## Environment and sensor models

Planned topics:

- Gravity-gradient torque
- Magnetic field / torque
- Gyroscope model
- Magnetometer model
- Sun sensor model
- Bias
- White noise
- Random walk

## Attitude determination

Planned topics:

- TRIAD
- Wahba's problem
- QUEST

## State estimation

Planned progression:

- Linear Kalman filter concepts
- Nonlinear estimation
- EKF
- Attitude-estimation architecture
- Possible later MEKF

## Actuators

Planned:

- Reaction wheels
- Magnetorquers
- Saturation
- Wheel momentum
- Possible momentum dumping

## Attitude control

Planned progression:

- Ideal torque control
- PD attitude control
- Quaternion attitude error
- Detumbling / B-dot
- Later LQR comparison

## Closed-loop ADCS simulation

Target scenarios:

1. Detumbling
2. Fine attitude pointing
3. Noisy-sensor estimation and control
4. Monte Carlo robustness analysis

---

# Portfolio target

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
- Monte Carlo results.

---

# Immediate next task

Continue Milestone 6: run and analyze physical scenarios using the validated simulator and CSV exporter.

1. Create a runnable C++ simulation example and export the trajectory with `writeTrajectoryCsv()`.
2. Run reproducible torque-free and forced-motion scenarios with Euler and RK4.
3. Load the CSV data in Python; plot attitude, body-frame angular velocity, quaternion norm, rotational kinetic energy and inertial angular momentum using the scenario's known inertia.
4. Compare analytical and numerical trajectories, study error versus step size, and quantify energy and inertial angular momentum drift for torque-free motion before closing the milestone and preparing `v0.1.0`.
