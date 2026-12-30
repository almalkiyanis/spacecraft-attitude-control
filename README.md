# Spacecraft Attitude Control

A C++17 spacecraft **Attitude Determination and Control System (ADCS)** simulator, built from first principles, with Python for validation and analysis and a Svelte/Three.js viewer for interactive trajectory replay.

The goal is a complete closed-loop ADCS simulation (dynamics, sensors, estimation, actuators and control) where each subsystem is mathematically defined, implemented, independently validated and documented before being integrated.

> **Status:** Milestones 0-8 and both visualization checkpoints are complete. The prescribed orbit, RTN frame, gravity-gradient torque, idealized magnetic dipole field and magnetic torque are implemented and validated in C++. All thirteen CTest targets passed in the latest reported C++ run, including 51 environment unit tests and six environment integration tests. The [v0.1.0 release](https://github.com/almalkiyanis/spacecraft-attitude-control/releases/tag/v0.1.0) covers the original propagation core. The offline orbital viewer now provides scenario selection, spacecraft tracking and synchronized attitude telemetry; all 16 JavaScript tests passed and the production build succeeded in the latest reported local run. **Next: Milestone 9 (sensor models).** See the [roadmap](docs/ROADMAP.md).

![PATATA-1 orbital replay with body and RTN axes and synchronized spacecraft telemetry](docs/figures/orbital_viewer.png)

*PATATA-1 Mission Control: replay of the coupled environmental perturbations trajectory. Earth textures by Solar System Scope ([credits and license](viewer/README.md#texture-credits)).*

---

## Highlights

- **Explicit, documented conventions.** Frames, passive vs active rotations, Hamilton scalar-first quaternions, angular velocity and quaternion kinematics are all defined in [`docs/conventions.md`](docs/conventions.md). Every function follows that document.
- **Validation first.** Tests check mathematical properties (orthogonality, `det(R) = +1`, norm preservation, non-commutativity, double cover), not only hand-picked values.
- **Verified attitude kinematics.** DCM and quaternion derivatives are tested against finite differences at non-identity attitudes. Analytical constant-rate propagation is checked against rotation matrices, norm preservation, time composition and reversibility.
- **Validated rotational dynamics.** Inertia-tensor validation, angular momentum, rotational kinetic energy and Euler's rigid-body equations are implemented in a separate dynamics module. Cholesky factorization solves the angular-acceleration system without explicitly inverting the inertia tensor.
- **Validated numerical propagation.** Forward Euler and fourth-order Runge-Kutta advance the coupled attitude and angular-rate state, with quaternion renormalization. Analytical benchmarks verify first- and fourth-order attitude convergence, respectively, and RK4's improved accuracy in the tested scenario.
- **Generalized torque models.** `TorqueModel` evaluates the net body-frame torque as a function of time and the coupled state. Euler evaluates it at the start of a step; RK4 evaluates it at each stage with the corresponding time and normalized stage attitude. Constant-torque overloads remain compatible with existing examples.
- **Prescribed orbital environment.** Analytical circular orbit propagation, inertial-to-RTN vector transformations, gravity-gradient torque, centered dipole magnetic field and magnetic torque are implemented in `sac::environment`. The gravitational and magnetic torques are evaluated at stage times and attitudes and summed in body coordinates. Unit and integration tests verify orbital invariants, frame geometry, field/torque directions and scaling, limiting cases, synchronous orbital equilibrium and timestep refinement.
- **Trajectory simulation.** A selectable Euler/RK4 simulation loop returns the initial state and every propagated state, with timestamps in seconds. Tests verify sampling, zero-step behavior and a complete forced-motion trajectory against its analytical solution.
- **Precision-preserving CSV export.** A stable eight-column schema records time, scalar-first attitude and body-frame angular velocity. Floating-point output uses `max_digits10` and a locale-independent decimal point; tests check exact numerical round trips for representative values.
- **Reproducible numerical experiments.** Five C++ examples, Python post-processing and versioned figures demonstrate torque-free motion, conservation drift, numerical convergence, ideal angular-rate damping, orbital-frame gravity-gradient libration and coupled three-dimensional environmental disturbances.
- **Interactive orbital attitude replay.** Svelte and Three.js replay four C++ trajectories with a textured Earth, prescribed circular orbit, independently toggleable body/RTN axes, spacecraft-follow camera, time scrubbing and playback speeds from ×1 to ×1000. Binary search, SLERP and linear rate interpolation synchronize the rendered attitude with the telemetry panel without re-integrating spacecraft dynamics in JavaScript.
- **Industry-style tooling.** Eigen, CMake, GoogleTest and CTest; Vite and the native Node.js test runner for the viewer.

---

## Conventions at a glance

| Item | Convention |
|---|---|
| Frames | `I` inertial (fixed), `B` body, `O` orbital (radial-transverse-normal, RTN) |
| Attitude | Passive DCM `R_BI`: `v_B = R_BI v_I`, chained as `R_CI = R_CB R_BI` |
| Quaternion | Hamilton, scalar-first `q = [q0, q1, q2, q3]`, unit norm for attitudes |
| `q_BI` | `v_B = q_BI ⊗ v_I ⊗ q_BI*` (mirrors `R_BI`) |
| Angular velocity | `ω_B`: body rate relative to `I`, expressed in `B` (what a gyro measures) |
| Kinematics | `Ṙ_BI = -[ω_B]× R_BI`, `q̇_BI = -½ (0, ω_B) ⊗ q_BI` |
| Dynamics | `I_B ω̇_B = τ_B - ω_B × (I_B ω_B)`, with constant body-frame inertia about the center of mass |
| Orbital state | `r_I`, `v_I`: central-body-relative position and velocity in inertial coordinates; `R_OI` expresses inertial vectors in RTN coordinates |
| Gravity gradient | `r_B = R_BI r_I`; `τ_gg,B = (3μ/r³) r̂_B × (I_B r̂_B)` |
| Magnetic field/torque | `m_E,I` produces `B_I(r_I)`, `B_B = R_BI B_I`, `τ_mag,B = m_B × B_B`; environmental torques are summed in B |
| Units | SI units internally (m, m/s, m³/s² for μ, radians, seconds, kg·m², T, A·m², N·m); degrees only at user-facing I/O |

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
| 6 | Numerical propagation: Euler, RK4, simulation, CSV and physical validation | ✅ Complete |
| 7 | Generalized propagation: time- and state-dependent torques | ✅ Complete |
| 7.5 | Early 3D attitude trajectory replay (offline) | ✅ Complete |
| 8 | Environment: prescribed orbit, gravity gradient, magnetic field and combined torques | ✅ Complete |
| Checkpoint II | Orbital/environment replay, tracking and telemetry | ✅ Complete |
| 9 | Sensors: gyro, magnetometer and Sun sensor | ⏳ Next |
| 10 | Attitude determination: TRIAD, Wahba and QUEST | ⏳ Planned |
| 11 | State estimation: Kalman filtering and MEKF | ⏳ Planned |
| 12 | Guidance and reference attitude maneuvers | ⏳ Planned |
| 13 | Quaternion feedback and ideal torque control | ⏳ Planned |
| 14 | Actuators: reaction wheels and magnetorquers | ⏳ Planned |
| 15 | Detumbling, pointing and momentum management | ⏳ Planned |
| 16 | Integrated closed-loop ADCS | ⏳ Planned |
| 17 | Robustness and Monte Carlo validation | ⏳ Planned |
| 18 | Interactive 3D simulation and final validation | ⏳ Planned |

The [3D attitude viewer](viewer/README.md) began at checkpoint 7.5 and was extended at Visualization Checkpoint II (between Milestones 8 and 9) to include prescribed orbital motion, RTN, environmental trajectories and synchronized telemetry. The eight-column CSV is unchanged; the browser reconstructs the fixed circular orbit analytically for display and does not integrate attitude dynamics. Environmental vector/torque overlays, general scenario metadata and integrated simulation remain follow-up work. Release targets: `v0.1.0` (propagation), `v0.2.0` (determination and estimation), `v0.3.0` (guidance and control) and `v1.0.0` (integrated ADCS).

Milestone 3 is complete: bidirectional quaternion/rotation-matrix and quaternion/axis-angle conversions, double-cover-aware attitude comparison (`Quaternion::representsSameRotation()`), and ZYX Euler-angle conversions. Unit tests cover round trips, quaternion/matrix composition, small-angle and near-180° cases, both Euler gimbal-lock configurations, non-canonical Euler inputs and invalid inputs. See the [conventions](docs/conventions.md) for the active/passive interpretation and canonical angle ranges.

Milestone 4 is complete: `rotationMatrixDerivative()`, `Quaternion::derivative()` and `Quaternion::propagateConstantRate()` implement the passive attitude kinematics. Tests cover zero rate and zero time step, tangent-space orthogonality, derivative magnitude, finite-difference consistency, invalid inputs, analytical propagation, composition and reversibility. State coupling and general numerical integration are implemented in the subsequent milestones.

Milestone 5 is complete: `isValidInertiaTensor()`, `angularMomentum()`, `rotationalKineticEnergy()` and `angularVelocityDerivative()` implement rigid-body dynamics in `sac::dynamics`. `RigidBodyState` combines a unit attitude quaternion with body-frame angular velocity, and `stateDerivative()` returns their coupled differential equations in `RigidBodyStateDerivative`. The 38 rigid-body unit tests cover inertia validation, known physical cases, gyroscopic coupling, instantaneous conservation laws, the mechanical power balance, coupled state derivatives and invalid inputs.

Milestone 6 is complete: `eulerStep()` and `rk4Step()` in `sac::propagation` advance the coupled state using a constant body-frame torque over each step. Euler normalizes the output attitude; RK4 also normalizes the intermediate attitudes before derivative evaluation. The 22 integrator tests cover stationary and zero-time states, analytical and known-step solutions, forced motion, timestep refinement, accuracy comparison and invalid inputs. At the same timestep of 0.1 s, RK4 has less than 1/100000 of Euler's attitude coefficient error in the tested constant-torque benchmark.

The `simulate()` function selects Euler or RK4 through `IntegrationMethod` and returns a `std::vector<SimulationSample>` containing the initial state and all subsequent propagated states. Nine simulator tests verify the sample count and timestamps, zero-step preservation, stationary trajectories, the complete analytical constant-torque trajectory, quaternion unit norm and input validation.

The `writeTrajectoryCsv()` exports the timestamped trajectory to an eight-column CSV (`time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z`). Three CSV tests verify the expected file contents, exact recovery of representative double-precision values and error handling for an invalid output path. At the end of Milestone 6, all six CTest executables passed (34 propagation unit tests: 22 integrator, 9 simulator and 3 CSV tests). The standalone examples and Python analyses below extend these tests to longer physical trajectories and systematic timestep refinement.


Milestone 7 is complete: `TorqueModel` is a callable with signature `Eigen::Vector3d(double, const RigidBodyState&)`. Both step functions and `simulate()` accept the callable while retaining their constant-torque interfaces. The simulator starts at t = 0 and supplies the current sample time to the integrator. Tests cover constant-model equivalence, analytical time-dependent and state-dependent angular-rate benchmarks, invalid models, non-finite stage times and torque outputs, and zero-step validation. Eighteen new tests bring the propagation total to 52 (34 integrator, 15 simulator and 3 CSV tests). At completion of Milestone 7, all six CTest executables passed in the reported local run. The ideal damping example below exercises state feedback; it does not yet implement attitude tracking or actuator constraints.

### Milestone 8: Space environment (complete)

Five standalone models/functions are implemented in `sac::environment`, with public headers under [include/sac/environment](include/sac/environment/) and tests under [tests/environment](tests/environment/).

| Model | Validation | Tests |
|---|---|---:|
| `CircularOrbit` | Mean motion, period, analytical orbital states, periodicity, constant orbital radius/speed, orthogonality, specific energy/angular momentum and input validation | 11 |
| `rtnRotationMatrix()` | Known frames, proper rotation, radial/velocity projections, positive rescaling invariance and rejection of degenerate states | 10 |
| `gravityGradientTorque()` | Spherical and principal-axis zero torque, analytical magnitudes/directions, inverse-cube radius scaling, linear μ scaling, non-diagonal inertia, radial reversal symmetry, orthogonality and error handling | 13 |
| Gravity-gradient trajectory integration | Spherical-inertia equivalence to torque-free motion, synchronous orbital equilibrium and timestep refinement against a finer numerical reference | 3 |
| `dipoleMagneticField()` | Axial/equatorial and oblique analytical fields, inverse-cube scaling, dipole linearity, radial reversal, zero dipole and input/overflow handling | 10 |
| `magneticTorque()` | Analytical vector product, parallel/antiparallel and zero inputs, orthogonality, bilinearity and input/overflow handling | 7 |
| Environmental trajectory integration | Zero residual dipole recovers gravity-gradient motion, spherical inertia recovers magnetic-only motion, and timestep refinement with both torques active | 3 |
| **Total** | 51 unit tests + 6 integration tests; all thirteen CTest targets passed in the latest reported local run | **57** |

For the circular-orbit analytical benchmark, radius 4 m and μ = 16 m³/s² give mean motion 0.5 rad/s, period 4π s, speed 2 m/s, specific orbital energy −2 m²/s² and specific angular momentum (0, 0, 8) m²/s. At a quarter orbit the position is (0, 4, 0) m and the velocity is (−2, 0, 0) m/s. These intentionally simple parameters isolate the analytical geometry rather than represent a real Earth orbit.

The gravity-gradient benchmark with inertia diag(2, 3, 4) kg·m², body-frame position (3, 4, 0) m and μ = 125 m³/s² gives torque (0, 0, 1.44) N·m. Doubling the radius reduces the torque to one eighth.

The magnetic axial benchmark uses position (0, 0, 2) m and source dipole (0, 0, 8) A·m², yielding (0, 0, 2 × 10⁻⁷) T; at equatorial position (2, 0, 0) m the field is (0, 0, −10⁻⁷) T. A magnetic torque benchmark uses spacecraft dipole (1, 2, 3) A·m² and field (4, 5, 6) × 10⁻⁵ T, yielding torque (−3, 6, −3) × 10⁻⁵ N·m.

The orbit is prescribed, equatorial, prograde and circular around an ideal central body. The gravity gradient is a leading-order tidal approximation, and the model of Earth's magnetic field is an idealized centered dipole fixed in inertial coordinates. It omits real geomagnetic harmonics, time variations and Earth rotation; the residual spacecraft dipole is fixed in B. Translational feedback from attitude is not modeled. The RTN matrix transforms vector components, not the time derivatives of rotating-frame coordinates. Extreme finite inputs are not universally guaranteed to yield representable numerical results. See [environment conventions](docs/conventions.md#orbital-environment) for details.

The [gravity-gradient motion example](examples/gravity_gradient_motion.cpp) evaluates the prescribed orbit and body-frame radial direction inside a `TorqueModel` using the integrator's stage times and attitudes. Three [integration tests](tests/environment/test_gravity_gradient_integration.cpp) validate the full orbit-to-torque-to-propagator chain. The numerical experiment below provides a separate planar physical benchmark. The [environmental perturbations example](examples/environmental_perturbations.cpp) adds a residual spacecraft dipole in the idealized field and integrates the sum of both body-frame torques. The [three combined integration tests](tests/environment/test_environmental_integration.cpp) exercise the same physical composition with limiting cases and timestep refinement. The next sections give numerical validation for both scenarios.

---

## Numerical validation

### Torque-free rigid-body motion

The [torque-free example](examples/torque_free_motion.cpp) propagates an asymmetric body with diagonal inertia `(2, 3, 4) kg·m²`, identity initial attitude, body rate `(0.5, 1.0, 0.2) rad/s` and zero external torque. Both integrators use a 0.01 s timestep for 20 s (2,000 steps, 2,001 samples).

![Body-frame angular velocity for Euler and RK4](docs/figures/angular_velocity.png)

Although their angular-rate trajectories appear close, energy and inertial angular momentum diagnostics expose differences in numerical conservation.

| Diagnostic | Forward Euler | RK4 |
|---|---:|---:|
| Rotational energy relative error at 20 s | approx. 1.35% | below the 10⁻¹⁰% scale in the observed run |
| Inertial angular momentum vector relative error at 20 s | approx. 0.8% | approx. 5 × 10⁻⁹% |
| Quaternion norm absolute error | order 10⁻¹⁶ | order 10⁻¹⁶ |

The reported values are approximate readings from the developer's plots for this scenario, not general accuracy guarantees. Quaternion normalization is enforced by both integrators; it does not imply conservation of energy, angular momentum or exact attitude.

![Relative rotational kinetic energy error](docs/figures/kinetic_energy_err.png)

![Relative inertial angular momentum vector error](docs/figures/angular_momentum_err.png)

Energy error is measured relative to its initial value; the angular momentum error uses the Euclidean norm of the difference between inertial vectors, divided by the initial vector norm. Both conservation errors are expressed in percent, and exact zeros are omitted from logarithmic plots.

### Analytical convergence

The [convergence example](examples/convergence_study.cpp) uses spherical inertia `4 Id₃ kg·m²`, identity attitude, zero initial rate and constant torque `(0, 0, 4) N·m`. At the fixed final time of 1 s, the exact quaternion is `(cos(0.25), 0, 0, -sin(0.25))`.

The error is the smaller of the coefficient-space distances to the exact quaternion and its negative, accounting for the quaternion double cover. It is dimensionless, not an angular error in radians.

![Convergence of Euler and RK4 against the analytical solution](docs/figures/convergence_study.png)

| Method | Theoretical global order | Measured order (rounded) |
|---|---:|---:|
| Forward Euler | 1 | 1.00 |
| RK4 | 4 | 4.00 |

Six timesteps from 0.2 s to 0.00625 s were used. The measured slopes come from a linear fit in log-log space. For the smallest timestep, the reported coefficient errors are approximately 1.56 × 10⁻³ (Euler) and 1.02 × 10⁻¹² (RK4). These results validate the expected order for this benchmark, not all possible dynamics or timestep regimes.

### Ideal angular velocity damping

The [damping example](examples/angular_velocity_damping.cpp) applies a state-dependent ideal body-frame torque, `tau_B = -k omega_B`, with k = 1 N m s/rad. The asymmetric rigid body has inertia diag(2, 3, 4) kg m², identity initial attitude and initial angular velocity (0.5, 1.0, 0.2) rad/s. RK4 propagates for 20 s with dt = 0.01 s (2,000 steps, 2,001 samples).

![Body-frame angular velocity components under ideal damping](docs/figures/damping_angular_velocity.png)

For a constant inertia tensor, the rotational power balance gives

    T = 0.5 omega_B^T I_B omega_B
    dT/dt = omega_B^T tau_B = -k ||omega_B||^2 <= 0.

This energy decrease is a physical consequence of the applied feedback, rather than a numerical conservation error. The initial energy is 1.83 J.

![Rotational kinetic energy under ideal damping](docs/figures/damping_kinetic_energy.png)

![Angular speed decay on a logarithmic vertical scale](docs/figures/damping_angular_speed.png)

The plots show all three rate components approaching zero and energy decreasing. Angular speed falls from approximately 1.136 rad/s to roughly 0.0014 rad/s at 20 s (about 99.88% reduction, estimated from the plot). The near-linear trend on a semilogarithmic plot does not establish an exact exponential solution for asymmetric inertia. The damping example is a qualitative physical demonstration; the analytical rate tests use spherical inertia, and a quantitative work-energy residual for the asymmetric example is deferred.


### Gravity-gradient attitude libration

The [gravity-gradient example](examples/gravity_gradient_motion.cpp) uses a prescribed circular Earth-like orbit of radius 7,000 km and gravitational parameter μ = 3.986 × 10¹⁴ m³/s². The rigid body has inertia diag(2, 3, 4) kg·m²; its initial attitude is displaced by +20° about the common orbital normal relative to RTN, and its inertial angular rate initially equals the mean motion (0, 0, n) in body coordinates. The passive quaternion is constructed with angle −20°. RK4 integrates for three orbital periods with 2,000 steps per orbit (6,000 steps, 6,001 samples; dt ≈ 2.914 s). The mean motion is approximately 1.078 × 10⁻³ rad/s and the orbital period is approximately 97.14 min.

The [Python analysis](scripts/analyze_gravity_gradient.py) reconstructs the planar relative attitude δ, the relative rate and the analytical gravity-gradient torque from the CSV. This reconstruction is valid for the planar scenario, not a general three-dimensional quaternion-to-yaw conversion.

![Gravity-gradient libration relative to RTN, relative angular rate and reconstructed torque](docs/figures/gravity_gradient_motion.png)

The gravity gradient produces restoring oscillations about radial alignment, without artificial damping. For principal-axis inertia and this planar motion, the exact reduced equation is

    I_z δ̈ = -(3/2) n² (I_y - I_x) sin(2δ).

In the small-angle limit, the libration angular frequency is n sqrt(3(I_y - I_x)/I_z). The finite initial amplitude increases the period; the nonlinear analytical value below follows from the pendulum-period integral in the [conventions](docs/conventions.md#planar-gravity-gradient-libration). The analytical peak relative rate is n sqrt(3(I_y - I_x)/I_z) sin(20°).

| Diagnostic | Analytical expectation | Observed result |
|---|---:|---:|
| Relative-angle amplitude | 20° | approx. 20° |
| Libration period / orbital period (small-angle approximation) | 1.155 | - |
| Libration period / orbital period (nonlinear, 20°) | 1.191 | approx. 1.19 |
| Peak relative rate | 0.319 mrad/s | approx. 0.32 mrad/s |
| Initial torque about body z | −1.12 μN·m | approx. −1.12 μN·m |
| Maximum relative libration-energy error | 0 for exact dynamics | 1.037 × 10⁻¹² |

The plotted amplitude, period and peak quantities are estimated visually; the energy error is the reported numerical result of the Python diagnostic. The conserved quantity for the planar problem is

    E_lib = 0.5 I_z (δ̇)² + 1.5 n² (I_y - I_x) sin²(δ).

The energy residual is max(abs(E_lib(t) - E_lib(0)) / E_lib(0)), a dimensionless relative error, not a percentage. This effective orbital-frame energy is distinct from inertial rotational kinetic energy, which need not be conserved in the presence of gravity-gradient torque. The result is specific to this scenario, integration method and timestep; it is not a general accuracy guarantee.

In addition to the standalone experiment, the three integration tests compare spherical-inertia propagation to zero-torque propagation, check synchronous RTN attitude/rate over an orbit, and verify that halving the timestep reduces the combined attitude/rate error against a 2,048-step numerical reference. The plotted torque is reconstructed from the analytical planar formula, not read from independently logged C++ torque telemetry.


### Coupled environmental perturbations

The [combined environmental example](examples/environmental_perturbations.cpp) reuses the gravity-gradient experiment's orbit, inertia, initial attitude and rate, RK4 timestep and three-orbit duration (6,001 samples). In addition it uses a static, centered source dipole of magnitude 8 × 10²² A·m² inclined 15° from the negative inertial z-axis, with components proportional to (sin 15°, 0, −cos 15°). The residual spacecraft dipole is fixed in body coordinates at (0.05, 0, 0) A·m². These are illustrative model parameters, not an epoch-specific Earth field or a measured spacecraft residual moment.

At each integration stage, the environment evaluates the orbit, transforms both radial direction and magnetic field to B, and applies

    τ_env,B = τ_gg,B + m_B × B_B.

The cross-axis magnetic torque drives genuinely three-dimensional motion, unlike the preceding planar libration. The [Python analysis](scripts/analyze_environmental_perturbations.py) reconstructs the passive DCM from the scalar-first quaternion, composes R_BO = R_BI R_OI^T, and computes the unsigned principal rotation angle of R_BO. The orbital-relative angular rate in body axes is ω_B − n R_BI e_z,I. It also reconstructs the two disturbance torques and their vector sum.

![RTN attitude misalignment, relative angular rates and combined environmental torque magnitudes](docs/figures/environmental_perturbations.png)

| Diagnostic | Reported result |
|---|---:|
| Initial combined torque in B (C++ printout), N·m | (0, −1.12644 × 10⁻⁶, −1.32694 × 10⁻⁶) |
| Initial torque reconstructed in Python, N·m | (0, −1.12644411 × 10⁻⁶, −1.32693811 × 10⁻⁶) |
| RTN misalignment over three orbits | approx. 4° to 35° |
| Maximum relative work-energy residual | 8.347 × 10⁻⁷ |

The misalignment range is estimated from the plotted trajectory. The initial reconstructed torque agrees with C++ to the displayed precision. Angular velocity evolves on all three axes, and the gravitational and magnetic torque magnitudes are comparable in this illustrative case. Near the end of the first orbit their vector sum becomes small even while the individual torques remain nonzero. These observations do not establish long-term stability or chaos.

Rotational kinetic energy is not generally conserved in this driven system, but the inertial rotational power balance must hold:

    E_rot = 0.5 ω_B^T I_B ω_B
    P = ω_B · τ_env,B
    E_rot(t) - E_rot(0) = integral_0^t P(s) ds.

The Python diagnostic approximates the integral using the cumulative trapezoidal rule on the exported samples and computes max(abs(E_rot(t) − E_rot(0) − W(t))) / E_rot(0). The reported dimensionless residual (about 8.347 × 10⁻⁷, or 0.0000835%) includes both trajectory integration and post-processing quadrature error; it does not by itself measure RK4 accuracy. The plotted torques are reconstructed from the exported attitude and prescribed environment, not separately logged by C++. More complete telemetry and independently logged torque channels are future improvements.

Three combined integration tests verify gravity-gradient-only and magnetic-only limiting trajectories and improvement under timestep refinement (32 and 64 steps over one orbit compared with a 2,048-step numerical reference). See [environment conventions](docs/conventions.md#magnetic-environment).

---

## Repository layout

```
include/sac/attitude/   Attitude representation and kinematics headers
include/sac/dynamics/   Rigid-body rotational dynamics header (RigidBody.hpp)
include/sac/propagation/ Torque model, integrator, simulator and CSV export interfaces
include/sac/environment/ Prescribed orbit, RTN, gravity-gradient and magnetic interfaces
src/attitude/           Attitude implementations
src/dynamics/           Rigid-body dynamics implementation
src/propagation/        Euler and RK4 integrators, trajectory simulator, CSV export
src/environment/       Circular orbit, RTN, gravitational and magnetic implementations
tests/attitude/         Rotation and quaternion unit tests
tests/dynamics/         Rigid-body dynamics unit tests
tests/propagation/      Integrator, convergence, simulator and CSV export tests
tests/environment/     Orbital/environment unit and coupled integration tests
examples/              Torque-free, convergence, damping and environmental motion scenarios
scripts/               Python trajectory, convergence, damping and environmental analyses
viewer/                Svelte/Three.js orbital replay, telemetry and JavaScript tests
docs/figures/          Versioned validation figures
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

## Reproduce the numerical experiments

After building, run these commands from the repository root (Ubuntu / WSL2):

```bash
sudo apt install python3-venv
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy pandas matplotlib

./build/torque_free_motion
./build/convergence_study
./build/angular_velocity_damping
./build/gravity_gradient_motion
./build/environmental_perturbations
mkdir -p build/results/plots
MPLBACKEND=Agg python scripts/analyze_torque_free.py
MPLBACKEND=Agg python scripts/analyze_convergence.py
MPLBACKEND=Agg python scripts/analyze_damping.py
python scripts/analyze_gravity_gradient.py
MPLBACKEND=Agg python scripts/analyze_environmental_perturbations.py
```

Generated CSV trajectories (including `angular_velocity_damping.csv`, `gravity_gradient_motion.csv` and `environmental_perturbations.csv`) and the convergence table are stored under `build/results/`. The torque-free and convergence analyses also generate diagnostic PDFs under `build/results/plots/`. The torque-free, convergence and damping scripts regenerate their tracked figures in `docs/figures/`; the convergence script prints the measured slopes. The gravity-gradient script displays the three-panel figure interactively and prints the energy-conservation diagnostic after the plot is closed. Save that figure as `docs/figures/gravity_gradient_motion.png` using Matplotlib's save control to reproduce the versioned plot. For a headless run of the energy diagnostic, use `MPLBACKEND=Agg python scripts/analyze_gravity_gradient.py` (the current script does not automatically save a PNG). The combined-environment script prints its torque and work-energy diagnostics and writes `build/results/plots/environmental_perturbations.pdf` (the current script saves that same PDF twice). Its tracked PNG is included in the repository; to regenerate the PNG from the script, add `plt.savefig("docs/figures/environmental_perturbations.png", dpi=160)` before `plt.close('all')`, or change one of the duplicate PDF saves to the PNG path. The `build/` and `.venv/` directories are ignored by Git.

---

## Interactive 3D attitude viewer

The offline viewer replays four existing C++ trajectories: angular-velocity damping (default), torque-free RK4 motion, gravity-gradient motion and combined environmental perturbations. The non-orbital examples show attitude in place; the two orbital examples use the prescribed circular orbit (7,000 km radius, 629 km nominal altitude, approximately 97.14 min period).

The PATATA-1 model includes solar panel cells, structural details, a stylized antenna and reflective thermal insulation. Spacecraft geometry and size are illustrative, not a physical realization of the simulated inertia tensor. The camera can orbit the Earth or follow the spacecraft while preserving zoom and viewing angle relative to RTN. A compact legend toggles the body and RTN frames independently. The telemetry panel displays the passive scalar-first quaternion, body angular velocity and magnitude, orbital parameters, unsigned principal RTN misalignment and relative angular velocity expressed in the body frame. Body-rate readouts use mrad/s, angles use degrees, positions use km, and periods use minutes.

After building the C++ project as above, run from the repository root (Ubuntu / WSL2, with a compatible Node.js/npm installation; tested locally with Node.js 22.22.1):

```bash
./build/angular_velocity_damping
./build/torque_free_motion
./build/gravity_gradient_motion
./build/environmental_perturbations
mkdir -p viewer/public/data
cp build/results/{angular_velocity_damping,torque_free_rk4,gravity_gradient_motion,environmental_perturbations}.csv viewer/public/data/
cd viewer
npm ci
npm test
npm run dev
```

Open the local URL printed by Vite. Run `npm run build` from `viewer/` to generate the production bundle. Generated CSVs, dependencies and bundles are ignored by Git. The latest reported local run passed all 16 Node.js tests (eight original trajectory/attitude tests and eight new telemetry tests) and built successfully after the final layout adjustment.

The viewer expects valid simulator output with strictly increasing times starting at zero, finite values and unit quaternions. Orbital constants are currently matched to the two C++ examples in the viewer rather than supplied by general scenario metadata. Field/torque overlays and closed-loop simulation are not implemented yet. See the [viewer README](viewer/README.md) for the full workflow, mathematical conventions, limitations and [texture credits](viewer/README.md#texture-credits).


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
