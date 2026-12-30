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

# Completed numerical propagation phase

## Milestone 6 - Numerical propagation

**Status: COMPLETE (fixed-step propagation, representative analytical and physical validation)**

Topics:

- Initial-value problems and forward Euler integration
- Classical fourth-order Runge-Kutta (RK4)
- Step-size sensitivity, local truncation error and global error
- Quaternion renormalization policy, including intermediate RK4 stages and the unit-attitude precondition of `stateDerivative()`
- Trajectory-level analytical validation and CSV serialization (implemented)
- Simulation examples, Python analysis and conservation diagnostics (implemented)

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
- [x] All six CTest executables passing, as reported after the final implementation (34 propagation tests)
- [x] Standalone simulation examples and CSV outputs: `torque_free_motion` and `convergence_study`
- [x] Systematic analytical error vs timestep study and Python convergence plot
- [x] Longer trajectory quaternion norm behavior and comparison between integrators
- [x] Quantify inertial angular momentum and rotational kinetic energy drift along torque-free trajectories
- [x] Python plots: attitude coefficient error, body angular rate, quaternion norm error, energy and inertial angular momentum
- [x] Version four representative figures in `docs/figures/`; document reproduction steps in the README

Convergence benchmark: spherical inertia `4 Id_3`, identity initial attitude, zero initial angular velocity and constant body-frame torque `(0, 0, 4)` N m. At 1 s, the analytical attitude is `(cos(0.25), 0, 0, -sin(0.25))`. Euler's timestep refinement from 0.1 s to 0.05 s gives an error ratio near 2; RK4 refinement from 0.2 s to 0.1 s gives a ratio near 16. The tests compare coefficient-space errors with the analytical quaternion, not angular errors in radians. The simulator additionally verifies the analytical attitude and body rate at all 11 samples of the 1 s RK4 trajectory (dt = 0.1 s), including unit quaternion norm.

Standalone experiments:

- Torque-free asymmetric body: inertia diag(2, 3, 4) kg m², identity initial attitude, body rate (0.5, 1, 0.2) rad/s, 20 s at dt = 0.01 s. Euler energy drift ends near 1.35% and inertial angular momentum vector error near 0.8%. RK4 conservation errors are near or below the 10^-10% energy and 10^-8% momentum scales in the observed run. Both methods maintain unit quaternion norm to floating-point precision (absolute error of order 10^-16). These are approximate plot readings, not universal error bounds.
- Constant-torque convergence benchmark: six timesteps (0.2, 0.1, 0.05, 0.025, 0.0125, 0.00625 s) and fixed 1 s duration. Sign-invariant quaternion coefficient errors are fitted in log-log space. Observed slopes, rounded to two decimals: Euler 1.00, RK4 4.00. At the smallest timestep, errors are approximately 1.563e-3 and 1.019e-12, respectively.

Reproducibility: `examples/torque_free_motion.cpp`, `examples/convergence_study.cpp`, `scripts/analyze_torque_free.py`, `scripts/analyze_convergence.py`. See the README for build and execution commands and the four figures.

Additional validation deferred to future regression work: a dedicated multi-step constant-body-rate comparison with the analytical propagator (the existing tests cover constant-rate steps and a multi-step constant-torque trajectory). This is not a claim that every trajectory or edge case has been exhaustively validated.

Numerical follow-up: both integrators reject a non-finite final angular velocity. RK4 intermediate numerical failures may currently surface as input-validation exceptions inherited from the dynamics/quaternion APIs. Consistent classification of intermediate arithmetic failures and additional overflow tests remain a robustness improvement.

Build cleanup: the redundant quaternion source has been removed from `sac_dynamics`; it links `sac_attitude` instead. The propagation library links `sac_dynamics`. Accidentally tracked CMake artifacts under `uild/` were removed in the CSV implementation commit; the regular `build/` directory is ignored.

Published release: [`v0.1.0 - Attitude Propagation Core`](https://github.com/almalkiyanis/spacecraft-attitude-control/releases/tag/v0.1.0).

---

## Milestone 7 - Generalized numerical propagation

**Status: COMPLETE**

Implemented:

- [x] `TorqueModel`: callable receiving simulation time in seconds and the coupled rigid-body state, returning a body-frame torque in N m.
- [x] Euler overload evaluates the model once at the initial state and time.
- [x] RK4 overload evaluates the model at all four stage times and matching stage states, using normalized intermediate attitudes.
- [x] Constant-torque overloads remain compatible; constant RK4 and simulation interfaces delegate to the generalized implementations.
- [x] `simulate()` passes each sample's initial time to the integrator; timestamps still use index-based time calculation.
- [x] Reject empty models, non-finite times, non-finite RK4 stage times and invalid returned torques.
- [x] Preserve physical validation for zero-step simulation, evaluating the model at t = 0.

Validation:

- [x] 5 new Euler tests: constant model equivalence, time dependence, state dependence, empty model and non-finite time.
- [x] 7 new RK4 tests: the analogous cases plus stage-time overflow and non-finite intermediate torque.
- [x] 6 new simulator tests: constant model trajectory equivalence, analytical rate trajectories for time- and state-dependent torque, empty model, non-finite torque during propagation and zero-step model output validation.
- [x] All six CTest executables passing in the reported Milestone 7 run; 52 propagation unit tests (34 integrator, 15 simulator and 3 CSV).
- [x] Ideal angular-rate damping experiment with asymmetric inertia, `tau_B = -k omega_B`, k = 1 N m s/rad; RK4, dt = 0.01 s, 20 s total.
- [x] Python analysis of angular velocity components, rotational kinetic energy and angular speed, with three tracked figures in `docs/figures/`.
- [x] Code committed and pushed to GitHub; updated mathematical conventions and reproduction instructions.

The state-dependent spherical-inertia benchmark verifies exponential rate decay; the time-dependent spherical benchmark verifies angular rates against the analytical solution. The asymmetric demonstration illustrates the expected power dissipation, not exact exponential decay or a verified attitude-tracking law. The constant-torque convergence benchmark remains a regression test; a dedicated non-autonomous/attitude-dependent convergence study and a quantitative damping work-energy residual remain useful follow-up validation. Models should be deterministic and finite at all evaluation times; actuator limits and environment models are outside this milestone.

Reproduce with `examples/angular_velocity_damping.cpp` and `scripts/analyze_damping.py`; see the README.

---

## Checkpoint 7.5 - Early 3D attitude trajectory replay

**Status: COMPLETE**

Implemented:

- [x] Svelte/Three.js viewer under `viewer/`, with a simple spacecraft model, orbitable camera, and inertial/body axes.
- [x] Load the locally generated ideal angular-rate damping CSV (2,001 states over 20 s); C++ remains the source of truth, with no dynamics integration in the viewer.
- [x] Convert the scalar-first passive Hamilton quaternion `q_BI = [q0,q1,q2,q3]` to the body-to-world rendering quaternion `[-q1,-q2,-q3,q0]` (Three.js component order).
- [x] Locate bracketing timestamps with binary search; interpolate attitude with SLERP and body angular rate with linear interpolation.
- [x] Playback driven by elapsed frame time, with play/pause, reset, a time readout, and timeline scrubbing.

Validation:

- [x] Eight JavaScript unit tests: identity and known +90-degree rotation, CSV column order, SLERP/LERP, nonuniform timestamp search, endpoints, invalid times and insufficient samples.
- [x] Eight tests passing and successful Vite production build at completion of this checkpoint.
- [x] Local visual replay of the damping trajectory, including the reference frames and playback controls.

Reproduce by generating the C++ damping CSV, copying it into `viewer/public/data/`, and running `npm ci`, `npm test` and `npm run dev` in `viewer/`. Detailed instructions: [viewer README](../viewer/README.md).

Scope at checkpoint 7.5: the viewer expected valid simulator output (unit quaternions, finite values, zero initial time, strictly increasing timestamps) and initially replayed attitude in place. Visualization Checkpoint II below adds playback speed, scenario selection, orbital motion and telemetry. Full CSV validation, a dedicated quaternion sign-equivalence interpolation test, automated UI regression tests, estimated attitude and actuator visualization remain later work.

---

## Milestone 8 - Space environment models

**Status: COMPLETE**

### 8.1 Prescribed circular orbit

- [x] `OrbitalState` stores central-body-relative position `r_I` and velocity `v_I` in inertial coordinates.
- [x] `CircularOrbit(radius, mu)` evaluates the analytical prograde equatorial circular orbit, starting on the positive inertial x-axis.
- [x] Mean motion, period and state at any finite signed time; reject nonpositive/non-finite radius or gravitational parameter, and non-finite time.
- [x] 11 unit tests: analytical mean motion, period, initial and quarter-orbit states, periodicity, constant radius/speed, orthogonality, specific energy/angular momentum conservation, invalid parameters/time and negative time.

### 8.2 Orbital reference frame (RTN)

- [x] `rtnRotationMatrix(state)` constructs the passive inertial-to-orbital matrix `R_OI` from radial, transverse and orbit-normal unit vectors.
- [x] Normalize position and velocity before computing the orbit normal; reject zero, non-finite, collinear and near-collinear states using a dimensionless sine-of-angle threshold (1e-12).
- [x] 10 unit tests: identity, quarter-orbit frame, proper rotation, radial and velocity projections, positive scaling invariance, zero/non-finite states, collinearity and near-collinearity.

### 8.3 Gravity-gradient torque

- [x] `gravityGradientTorque(inertia_B, r_B, mu)` evaluates the leading-order central-gravity tidal torque in body coordinates.
- [x] Use the existing inertia-tensor validator, stable radial norm, unit radial vector and sequential divisions for the inverse-cube factor. Reject invalid inputs and non-finite torque results.
- [x] 13 unit tests: spherical inertia and principal-axis zero torque; analytical torque, inverse-cube radius and linear μ scaling; non-diagonal inertia, torque orthogonality, radial reversal invariance; invalid inertia, gravitational parameter and position, and numerical overflow.
- [x] Register the three environment unit-test executables in CMake/CTest. All 34 environment unit tests passed in the reported local run at completion of this step.

### 8.4 Gravity-gradient trajectory integration

**Status: COMPLETE**

- [x] Construct a gravity-gradient `TorqueModel` in `examples/gravity_gradient_motion.cpp` that obtains `r_I(t)` from the prescribed orbit, computes `r_B = R_BI(q_BI) r_I(t)` from the propagated attitude, and evaluates the body-frame torque.
- [x] Use the existing RK4 stage evaluation interface with the corresponding stage time and normalized attitude.
- [x] Add three integration tests in `tests/environment/test_gravity_gradient_integration.cpp`: spherical-inertia motion matches zero-torque propagation, synchronous principal-axis alignment remains in RTN equilibrium, and timestep refinement improves the combined attitude/rate error against a fine numerical reference.
- [x] Register the integration-test executable in CMake/CTest. Reported local result at completion of 8.4: 37 environment tests (34 unit + 3 integration) and all ten CTest targets passed.
- [x] Produce a gravity-gradient attitude experiment and export `build/results/gravity_gradient_motion.csv`: circular radius 7,000 km, μ = 3.986 × 10¹⁴ m³/s², inertia diag(2, 3, 4) kg·m², initial +20° relative yaw, synchronous initial inertial rate, RK4 over three orbits with 2,000 steps per orbit.
- [x] Analyze relative attitude/rate and reconstructed planar gravity-gradient torque using `scripts/analyze_gravity_gradient.py`; track [the validation figure](figures/gravity_gradient_motion.png). Observed librations of approximately ±20° with period about 1.19 orbital periods, consistent with the 1.191 nonlinear analytical prediction. Reported maximum relative effective libration-energy error: 1.037 × 10⁻¹² over 6,000 steps.
- Orbital position, RTN axes and scenario selection were implemented in Visualization Checkpoint II below.

### 8.5 Magnetic environment and disturbance composition

**Status: COMPLETE**

#### 8.5.1 Idealized magnetic field

- [x] Implement `dipoleMagneticField(r_I, dipole_I)` for a centered dipole fixed in I, using SI units and μ₀/(4π) ≈ 1e-7 T m/A.
- [x] Validate finite vectors, a finite positive stable radius norm, exact zero dipole and non-finite results.
- [x] 10 unit tests: axial, equatorial and oblique analytical cases; inverse-cube scaling, linearity in the source dipole, reversal symmetry, zero dipole, zero position, non-finite inputs and overflow.

#### 8.5.2 Magnetic torque

- [x] Implement `magneticTorque(dipole_B, B_B)` using the body-frame cross product, with independent source and spacecraft dipole definitions.
- [x] 7 unit tests: known analytical torque, parallel and antiparallel vectors, zero dipole/field, orthogonality, bilinear scaling, non-finite inputs and overflowing torque.

#### 8.5.3 Combined environmental propagation

- [x] Combine gravitational and magnetic torques in a `TorqueModel` at every evaluation time and attitude, without modifying the RK4 integrator.
- [x] Add `examples/environmental_perturbations.cpp`: 7,000 km circular orbit, 15° tilted static dipole (8e22 A m²), fixed body residual moment (0.05, 0, 0) A m², diagonal inertia (2, 3, 4) kg m², initial 20° relative yaw and synchronous rate. Propagate three orbits using 6,000 RK4 steps.
- [x] Add `scripts/analyze_environmental_perturbations.py`: general 3D attitude misalignment via R_BO, relative angular rate in B, reconstructed disturbance torque magnitudes and cumulative trapezoidal work-energy balance.
- [x] Track [the combined environment figure](figures/environmental_perturbations.png). The reported C++ and Python initial torques agree to the displayed precision; the plotted angle ranges approximately 4° to 35°. The maximum relative work-energy residual is 8.347 × 10⁻⁷ in the reported run.
- [x] Three integration tests: zero residual dipole recovers gravity-gradient-only motion, spherical inertia recovers magnetic-only motion, and timestep refinement with both perturbations active improves error against a 2,048-step reference.
- [x] Register test targets. Latest reported local run: 57 environment tests (51 unit + 6 integration) and all thirteen CTest targets passed.

Scope: the orbit is prescribed, circular and equatorial, not a coupled translational integrator. RTN construction also accepts nondegenerate noncircular states. Gravity gradient assumes an ideal central body and small spacecraft relative to radius. The magnetic field is a static centered dipole, not an Earth-fixed time-dependent geomagnetic model; the spacecraft dipole is a fixed residual moment, not an actuator. Extreme finite inputs may still lead to overflow, underflow or loss of accuracy. The numerical environment examples use reconstructed torque diagnostics, not independently exported torque channels. The combined analysis saves a PDF; automated regeneration of its tracked PNG remains a small follow-up. Aerodynamic and solar-radiation pressure torques remain optional later extensions.

See [conventions](conventions.md#orbital-environment) and [README validation](../README.md#coupled-environmental-perturbations) for equations and benchmark results.

---

## Visualization Checkpoint II - Orbital and environmental replay

**Status: COMPLETE** (between Milestones 8 and 9; not a renumbering of Milestone 8)

Implemented:

- [x] Four selectable C++ CSV scenarios (damping, torque-free RK4, gravity gradient and combined environmental perturbations) and playback at ×1, ×5, ×10, ×30, ×60, ×100, ×300, ×600 or ×1000; all scenarios default to ×1.
- [x] Prescribed circular Earth orbit and synchronized RTN frame, with separate body and RTN visibility controls and consistent axis colors. Earth/trajectory scale is 1 scene unit = 1,000 km; the spacecraft is intentionally enlarged for readability.
- [x] Orbital overview and satellite-follow camera that preserves the user's relative view and zoom as the orbital frame rotates. The non-orbital examples retain the attitude-only view.
- [x] Improved illustrative PATATA-1 model, Earth daymap (8K), cloud layer, atmospheric rim shading and reflective material lighting. Texture attribution and visual limitations are documented in the [viewer README](../viewer/README.md#texture-credits).
- [x] Synchronized attitude telemetry: scalar-first passive quaternion, body angular-rate components and magnitude, orbital radius/altitude/period/elapsed revolutions, unsigned principal RTN misalignment and body-frame relative angular rate.
- [x] Retain the existing eight-column CSV and analytically reconstruct only the prescribed circular orbit for display. Numerical attitude truth remains in C++.
- [x] Consolidated mission-control interface with playback/scrubbing controls, compact frame legend and telemetry panel. [Representative capture](figures/orbital_viewer.png).
- [x] Eight new Node.js tests covering non-orbital telemetry, gravity-gradient initial conditions, quarter-orbit synchronous alignment, body-frame rate transformation, principal angle, quaternion sign invariance, sample immutability and interpolated telemetry.
- [x] Reported local validation: 16/16 JavaScript tests passed; the final Vite production build succeeded (585 ms reported locally). Visual checks covered the environmental scenes, following and scrubbing.

Scope and deferred improvements: orbital radius and mean motion are constants shared by the two current orbital examples, not general exported metadata. Environmental field/torque vectors and time-series overlays, richer metadata or extended telemetry format, robust malformed-CSV validation, automated UI regression and camera collision handling remain follow-up work. The viewer uses prescribed orbit geometry and truth-derived diagnostics, not sensor outputs or estimated attitude. These deferred items do not block Milestone 9.

Reproduction instructions and frame/scale conventions: [viewer README](../viewer/README.md) and [mathematical conventions](conventions.md#viewer-rendering-and-telemetry-conventions).


---

# Future milestones

Milestones 0-8 and both visualization checkpoints are complete. Milestone 9 is next; the subsequent milestones below remain planned, not implemented. Models will start with clearly stated idealized assumptions before adding fidelity. Each milestone must have analytical or reference cases, tests, reproducible scenarios and documentation before integration.

## Milestone 9 - Sensor models

**Status: NEXT**

- Gyroscope, magnetometer and Sun sensor.
- Ideal measurement geometry, bias, white noise, bias random walk, sampling and optional quantization/saturation.
- Reproducible random seeds and measurement timestamps.
- Validate noiseless behavior against truth and statistical behavior over repeated trials.

## Milestone 10 - Attitude determination

**Status: PLANNED**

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
- Monte Carlo results,
- validated 3D simulation and telemetry replay.

---

# Immediate next task

Milestone 9: sensor models.

1. Define sensor measurement conventions, units, sampling times and expected noiseless behavior.
2. Implement and validate the gyroscope model first against the propagated body-frame angular velocity.
3. Add magnetometer measurements using the existing inertial magnetic-field model and passive attitude transformation, then a Sun sensor using a documented reference-vector model.
4. Introduce reproducible bias/noise models and statistical tests before integrating the sensors with attitude determination and estimation.

The `v0.2.0` release remains the target after environment, sensors and attitude estimation.
