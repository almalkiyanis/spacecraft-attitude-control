# Spacecraft Attitude Control

A C++17 spacecraft **Attitude Determination and Control System (ADCS)** simulator, built from first principles, with Python for validation and analysis and a Svelte/Three.js viewer for interactive trajectory replay.

The goal is a complete closed-loop ADCS simulation (dynamics, sensors, estimation, actuators and control) where each subsystem is mathematically defined, implemented, independently validated and documented before being integrated.

> **Status:** Milestones 0-7 and visualization checkpoint 7.5 complete; Milestone 8 (space environment) in progress. The circular orbit, RTN frame and gravity-gradient torque models are implemented and independently tested. All nine CTest targets passed in the latest reported local run, including 34 environment unit tests. The [v0.1.0 release](https://github.com/almalkiyanis/spacecraft-attitude-control/releases/tag/v0.1.0) covers the original propagation core; the generalized torque interface and environment modules are on `main`. The offline 3D viewer has eight passing JavaScript tests and a successful production build in its latest reported local run. Next: integrate gravity-gradient torque into attitude propagation. See the [roadmap](docs/ROADMAP.md).

---

## Highlights

- **Explicit, documented conventions.** Frames, passive vs active rotations, Hamilton scalar-first quaternions, angular velocity and quaternion kinematics are all defined in [`docs/conventions.md`](docs/conventions.md). Every function follows that document.
- **Validation first.** Tests check mathematical properties (orthogonality, `det(R) = +1`, norm preservation, non-commutativity, double cover), not only hand-picked values.
- **Verified attitude kinematics.** DCM and quaternion derivatives are tested against finite differences at non-identity attitudes. Analytical constant-rate propagation is checked against rotation matrices, norm preservation, time composition and reversibility.
- **Validated rotational dynamics.** Inertia-tensor validation, angular momentum, rotational kinetic energy and Euler's rigid-body equations are implemented in a separate dynamics module. Cholesky factorization solves the angular-acceleration system without explicitly inverting the inertia tensor.
- **Validated numerical propagation.** Forward Euler and fourth-order Runge-Kutta advance the coupled attitude and angular-rate state, with quaternion renormalization. Analytical benchmarks verify first- and fourth-order attitude convergence, respectively, and RK4's improved accuracy in the tested scenario.
- **Generalized torque models.** `TorqueModel` evaluates the net body-frame torque as a function of time and the coupled state. Euler evaluates it at the start of a step; RK4 evaluates it at each stage with the corresponding time and normalized stage attitude. Constant-torque overloads remain compatible with existing examples.
- **Prescribed orbital environment.** Analytical circular orbit propagation, inertial-to-RTN vector transformations and gravity-gradient torque are implemented in `sac::environment`. Tests verify orbital invariants, frame geometry, torque direction and scaling, and invalid-input handling. Integration with the attitude simulator is the next step.
- **Trajectory simulation.** A selectable Euler/RK4 simulation loop returns the initial state and every propagated state, with timestamps in seconds. Tests verify sampling, zero-step behavior and a complete forced-motion trajectory against its analytical solution.
- **Precision-preserving CSV export.** A stable eight-column schema records time, scalar-first attitude and body-frame angular velocity. Floating-point output uses `max_digits10` and a locale-independent decimal point; tests check exact numerical round trips for representative values.
- **Reproducible numerical experiments.** Three C++ examples, Python post-processing and versioned figures demonstrate torque-free motion, conservation drift, numerical convergence and ideal angular-rate damping.
- **Interactive 3D attitude replay.** Svelte and Three.js display simulated attitude and inertial/body axes using the C++ CSV output. Binary search, SLERP and linear angular-rate interpolation support real-time playback, pause/reset and time scrubbing without re-integrating dynamics in JavaScript.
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
| Units | SI units internally (m, m/s, m³/s² for μ, radians, seconds, kg·m², N·m); degrees only at user-facing I/O |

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
| 8 | Environment: prescribed orbit, gravity gradient and magnetic field | 🚧 In progress |
| 9 | Sensors: gyro, magnetometer and Sun sensor | ⏳ Planned |
| 10 | Attitude determination: TRIAD, Wahba and QUEST | ⏳ Planned |
| 11 | State estimation: Kalman filtering and MEKF | ⏳ Planned |
| 12 | Guidance and reference attitude maneuvers | ⏳ Planned |
| 13 | Quaternion feedback and ideal torque control | ⏳ Planned |
| 14 | Actuators: reaction wheels and magnetorquers | ⏳ Planned |
| 15 | Detumbling, pointing and momentum management | ⏳ Planned |
| 16 | Integrated closed-loop ADCS | ⏳ Planned |
| 17 | Robustness and Monte Carlo validation | ⏳ Planned |
| 18 | Interactive 3D simulation and final validation | ⏳ Planned |

The lightweight [3D attitude replay](viewer/README.md) is implemented as checkpoint 7.5, using the existing CSV output. It can grow into the interactive simulator in Milestone 18. Release targets: `v0.1.0` (propagation), `v0.2.0` (determination and estimation), `v0.3.0` (guidance and control) and `v1.0.0` (integrated ADCS).

Milestone 3 is complete: bidirectional quaternion/rotation-matrix and quaternion/axis-angle conversions, double-cover-aware attitude comparison (`Quaternion::representsSameRotation()`), and ZYX Euler-angle conversions. Unit tests cover round trips, quaternion/matrix composition, small-angle and near-180° cases, both Euler gimbal-lock configurations, non-canonical Euler inputs and invalid inputs. See the [conventions](docs/conventions.md) for the active/passive interpretation and canonical angle ranges.

Milestone 4 is complete: `rotationMatrixDerivative()`, `Quaternion::derivative()` and `Quaternion::propagateConstantRate()` implement the passive attitude kinematics. Tests cover zero rate and zero time step, tangent-space orthogonality, derivative magnitude, finite-difference consistency, invalid inputs, analytical propagation, composition and reversibility. State coupling and general numerical integration are implemented in the subsequent milestones.

Milestone 5 is complete: `isValidInertiaTensor()`, `angularMomentum()`, `rotationalKineticEnergy()` and `angularVelocityDerivative()` implement rigid-body dynamics in `sac::dynamics`. `RigidBodyState` combines a unit attitude quaternion with body-frame angular velocity, and `stateDerivative()` returns their coupled differential equations in `RigidBodyStateDerivative`. The 38 rigid-body unit tests cover inertia validation, known physical cases, gyroscopic coupling, instantaneous conservation laws, the mechanical power balance, coupled state derivatives and invalid inputs.

Milestone 6 is complete: `eulerStep()` and `rk4Step()` in `sac::propagation` advance the coupled state using a constant body-frame torque over each step. Euler normalizes the output attitude; RK4 also normalizes the intermediate attitudes before derivative evaluation. The 22 integrator tests cover stationary and zero-time states, analytical and known-step solutions, forced motion, timestep refinement, accuracy comparison and invalid inputs. At the same timestep of 0.1 s, RK4 has less than 1/100000 of Euler's attitude coefficient error in the tested constant-torque benchmark.

The `simulate()` function selects Euler or RK4 through `IntegrationMethod` and returns a `std::vector<SimulationSample>` containing the initial state and all subsequent propagated states. Nine simulator tests verify the sample count and timestamps, zero-step preservation, stationary trajectories, the complete analytical constant-torque trajectory, quaternion unit norm and input validation.

The `writeTrajectoryCsv()` exports the timestamped trajectory to an eight-column CSV (`time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z`). Three CSV tests verify the expected file contents, exact recovery of representative double-precision values and error handling for an invalid output path. At the end of Milestone 6, all six CTest executables passed (34 propagation unit tests: 22 integrator, 9 simulator and 3 CSV tests). The standalone examples and Python analyses below extend these tests to longer physical trajectories and systematic timestep refinement.


Milestone 7 is complete: `TorqueModel` is a callable with signature `Eigen::Vector3d(double, const RigidBodyState&)`. Both step functions and `simulate()` accept the callable while retaining their constant-torque interfaces. The simulator starts at t = 0 and supplies the current sample time to the integrator. Tests cover constant-model equivalence, analytical time-dependent and state-dependent angular-rate benchmarks, invalid models, non-finite stage times and torque outputs, and zero-step validation. Eighteen new tests bring the propagation total to 52 (34 integrator, 15 simulator and 3 CSV tests). At completion of Milestone 7, all six CTest executables passed in the reported local run. The ideal damping example below exercises state feedback; it does not yet implement attitude tracking or actuator constraints.

### Milestone 8: Space environment (in progress)

Three standalone models are implemented in `sac::environment`, with public headers under [include/sac/environment](include/sac/environment/) and tests under [tests/environment](tests/environment/).

| Model | Validation | Unit tests |
|---|---|---:|
| `CircularOrbit` | Mean motion, period, analytical orbital states, periodicity, constant orbital radius/speed, orthogonality, specific energy/angular momentum and input validation | 11 |
| `rtnRotationMatrix()` | Known frames, proper rotation, radial/velocity projections, positive rescaling invariance and rejection of degenerate states | 10 |
| `gravityGradientTorque()` | Spherical and principal-axis zero torque, analytical magnitudes/directions, inverse-cube radius scaling, linear μ scaling, non-diagonal inertia, radial reversal symmetry, orthogonality and error handling | 13 |
| **Total** | All nine CTest targets passed in the latest reported local run | **34** |

For the circular-orbit analytical benchmark, radius 4 m and μ = 16 m³/s² give mean motion 0.5 rad/s, period 4π s, speed 2 m/s, specific orbital energy −2 m²/s² and specific angular momentum (0, 0, 8) m²/s. At a quarter orbit the position is (0, 4, 0) m and the velocity is (−2, 0, 0) m/s. These intentionally simple parameters isolate the analytical geometry rather than represent a real Earth orbit.

The gravity-gradient benchmark with inertia diag(2, 3, 4) kg·m², body-frame position (3, 4, 0) m and μ = 125 m³/s² gives torque (0, 0, 1.44) N·m. Doubling the radius reduces the torque to one eighth.

The orbit is prescribed, equatorial, prograde and circular around an ideal central body. The gravity gradient is a leading-order tidal approximation; translational feedback from attitude is not modeled. The RTN matrix transforms vector components, not the time derivatives of rotating-frame coordinates. Extreme finite inputs are not universally guaranteed to yield representable numerical results. See [environment conventions](docs/conventions.md#orbital-environment) for details.

The next step is to evaluate the prescribed orbit and body-frame radial direction inside a `TorqueModel` at the integrator's stage times and attitudes, then validate complete gravity-gradient trajectories. An idealized magnetic field, magnetic torque and disturbance composition are still pending.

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

---

## Repository layout

```
include/sac/attitude/   Attitude representation and kinematics headers
include/sac/dynamics/   Rigid-body rotational dynamics header (RigidBody.hpp)
include/sac/propagation/ Torque model, integrator, simulator and CSV export interfaces
include/sac/environment/ Prescribed orbit, RTN frame and gravity-gradient interfaces
src/attitude/           Attitude implementations
src/dynamics/           Rigid-body dynamics implementation
src/propagation/        Euler and RK4 integrators, trajectory simulator, CSV export
src/environment/       Circular orbit, RTN frame and gravity-gradient implementation
tests/attitude/         Rotation and quaternion unit tests
tests/dynamics/         Rigid-body dynamics unit tests
tests/propagation/      Integrator, convergence, simulator and CSV export tests
tests/environment/     Circular orbit, RTN frame and gravity-gradient unit tests
examples/              Torque-free motion, convergence and angular velocity damping
scripts/               Python trajectory, convergence and damping analyses
viewer/                Svelte/Three.js attitude replay and JavaScript tests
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
mkdir -p build/results/plots
MPLBACKEND=Agg python scripts/analyze_torque_free.py
MPLBACKEND=Agg python scripts/analyze_convergence.py
MPLBACKEND=Agg python scripts/analyze_damping.py
```

Generated CSV trajectories (including `angular_velocity_damping.csv`) and the convergence table are stored under `build/results/`. The torque-free and convergence analyses also generate diagnostic PDFs under `build/results/plots/`. The Python scripts regenerate the tracked PNG figures in `docs/figures/`; the convergence script prints the measured slopes. The `build/` and `.venv/` directories are ignored by Git.

---

## Interactive 3D attitude viewer

The early visualization checkpoint replays the ideal angular-velocity damping experiment (2,001 states over 20 s) using the C++ simulator as the source of truth. The viewer shows the spacecraft and both reference frames; the camera can be orbited, and playback can be paused, restarted or scrubbed in time.

After building the C++ project as above, run from the repository root (Ubuntu / WSL2, with a compatible Node.js/npm installation; tested locally with Node.js 22.22.1):

```bash
./build/angular_velocity_damping
mkdir -p viewer/public/data
cp build/results/angular_velocity_damping.csv viewer/public/data/
cd viewer
npm ci
npm test
npm run dev
```

Open the local URL printed by Vite. To generate the production bundle, run `npm run build` from `viewer/`. The CSV, dependency directory and production bundle are generated locally and ignored by Git. The viewer expects the simulator's eight-column schema, unit quaternions and strictly increasing sample times beginning at zero; arbitrary CSV validation and scenario selection are later work. See the [viewer documentation](viewer/README.md) for conventions, limitations and reproducibility details.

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
