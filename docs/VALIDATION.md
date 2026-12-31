# Numerical validation and experiments

The detailed validation record for Spacecraft Attitude Control, including analytical benchmarks, numerical diagnostics and reproduction instructions. [Project overview](../README.md) | [Completed milestones](MILESTONES.md) | [Conventions](conventions.md).

Historical test counts below describe the relevant completed milestone. See the project overview for the latest reported CTest and viewer results.

## Implementation validation (Milestones 3-8)

Milestone 3 is complete: bidirectional quaternion/rotation-matrix and quaternion/axis-angle conversions, double-cover-aware attitude comparison (`Quaternion::representsSameRotation()`), and ZYX Euler-angle conversions. Unit tests cover round trips, quaternion/matrix composition, small-angle and near-180° cases, both Euler gimbal-lock configurations, non-canonical Euler inputs and invalid inputs. See the [conventions](conventions.md) for the active/passive interpretation and canonical angle ranges.

Milestone 4 is complete: `rotationMatrixDerivative()`, `Quaternion::derivative()` and `Quaternion::propagateConstantRate()` implement the passive attitude kinematics. Tests cover zero rate and zero time step, tangent-space orthogonality, derivative magnitude, finite-difference consistency, invalid inputs, analytical propagation, composition and reversibility. State coupling and general numerical integration are implemented in the subsequent milestones.

Milestone 5 is complete: `isValidInertiaTensor()`, `angularMomentum()`, `rotationalKineticEnergy()` and `angularVelocityDerivative()` implement rigid-body dynamics in `sac::dynamics`. `RigidBodyState` combines a unit attitude quaternion with body-frame angular velocity, and `stateDerivative()` returns their coupled differential equations in `RigidBodyStateDerivative`. The 38 rigid-body unit tests cover inertia validation, known physical cases, gyroscopic coupling, instantaneous conservation laws, the mechanical power balance, coupled state derivatives and invalid inputs.

Milestone 6 is complete: `eulerStep()` and `rk4Step()` in `sac::propagation` advance the coupled state using a constant body-frame torque over each step. Euler normalizes the output attitude; RK4 also normalizes the intermediate attitudes before derivative evaluation. The 22 integrator tests cover stationary and zero-time states, analytical and known-step solutions, forced motion, timestep refinement, accuracy comparison and invalid inputs. At the same timestep of 0.1 s, RK4 has less than 1/100000 of Euler's attitude coefficient error in the tested constant-torque benchmark.

The `simulate()` function selects Euler or RK4 through `IntegrationMethod` and returns a `std::vector<SimulationSample>` containing the initial state and all subsequent propagated states. Nine simulator tests verify the sample count and timestamps, zero-step preservation, stationary trajectories, the complete analytical constant-torque trajectory, quaternion unit norm and input validation.

The `writeTrajectoryCsv()` exports the timestamped trajectory to an eight-column CSV (`time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z`). Three CSV tests verify the expected file contents, exact recovery of representative double-precision values and error handling for an invalid output path. At the end of Milestone 6, all six CTest executables passed (34 propagation unit tests: 22 integrator, 9 simulator and 3 CSV tests). The standalone examples and Python analyses below extend these tests to longer physical trajectories and systematic timestep refinement.


Milestone 7 is complete: `TorqueModel` is a callable with signature `Eigen::Vector3d(double, const RigidBodyState&)`. Both step functions and `simulate()` accept the callable while retaining their constant-torque interfaces. The simulator starts at t = 0 and supplies the current sample time to the integrator. Tests cover constant-model equivalence, analytical time-dependent and state-dependent angular-rate benchmarks, invalid models, non-finite stage times and torque outputs, and zero-step validation. Eighteen new tests bring the propagation total to 52 (34 integrator, 15 simulator and 3 CSV tests). At completion of Milestone 7, all six CTest executables passed in the reported local run. The ideal damping example below exercises state feedback; it does not yet implement attitude tracking or actuator constraints.

### Milestone 8: Space environment (complete)

Five standalone models/functions are implemented in `sac::environment`, with public headers under [include/sac/environment](../include/sac/environment/) and tests under [tests/environment](../tests/environment/).

| Model | Validation | Tests |
|---|---|---:|
| `CircularOrbit` | Mean motion, period, analytical orbital states, periodicity, constant orbital radius/speed, orthogonality, specific energy/angular momentum and input validation | 11 |
| `rtnRotationMatrix()` | Known frames, proper rotation, radial/velocity projections, positive rescaling invariance and rejection of degenerate states | 10 |
| `gravityGradientTorque()` | Spherical and principal-axis zero torque, analytical magnitudes/directions, inverse-cube radius scaling, linear μ scaling, non-diagonal inertia, radial reversal symmetry, orthogonality and error handling | 13 |
| Gravity-gradient trajectory integration | Spherical-inertia equivalence to torque-free motion, synchronous orbital equilibrium and timestep refinement against a finer numerical reference | 3 |
| `dipoleMagneticField()` | Axial/equatorial and oblique analytical fields, inverse-cube scaling, dipole linearity, radial reversal, zero dipole and input/overflow handling | 10 |
| `magneticTorque()` | Analytical vector product, parallel/antiparallel and zero inputs, orthogonality, bilinearity and input/overflow handling | 7 |
| Environmental trajectory integration | Zero residual dipole recovers gravity-gradient motion, spherical inertia recovers magnetic-only motion, and timestep refinement with both torques active | 3 |
| **Total** | 51 unit tests + 6 integration tests; all thirteen CTest targets passed in the reported Milestone 8 run | **57** |

For the circular-orbit analytical benchmark, radius 4 m and μ = 16 m³/s² give mean motion 0.5 rad/s, period 4π s, speed 2 m/s, specific orbital energy −2 m²/s² and specific angular momentum (0, 0, 8) m²/s. At a quarter orbit the position is (0, 4, 0) m and the velocity is (−2, 0, 0) m/s. These intentionally simple parameters isolate the analytical geometry rather than represent a real Earth orbit.

The gravity-gradient benchmark with inertia diag(2, 3, 4) kg·m², body-frame position (3, 4, 0) m and μ = 125 m³/s² gives torque (0, 0, 1.44) N·m. Doubling the radius reduces the torque to one eighth.

The magnetic axial benchmark uses position (0, 0, 2) m and source dipole (0, 0, 8) A·m², yielding (0, 0, 2 × 10⁻⁷) T; at equatorial position (2, 0, 0) m the field is (0, 0, −10⁻⁷) T. A magnetic torque benchmark uses spacecraft dipole (1, 2, 3) A·m² and field (4, 5, 6) × 10⁻⁵ T, yielding torque (−3, 6, −3) × 10⁻⁵ N·m.

The orbit is prescribed, equatorial, prograde and circular around an ideal central body. The gravity gradient is a leading-order tidal approximation, and the model of Earth's magnetic field is an idealized centered dipole fixed in inertial coordinates. It omits real geomagnetic harmonics, time variations and Earth rotation; the residual spacecraft dipole is fixed in B. Translational feedback from attitude is not modeled. The RTN matrix transforms vector components, not the time derivatives of rotating-frame coordinates. Extreme finite inputs are not universally guaranteed to yield representable numerical results. See [environment conventions](conventions.md#orbital-environment) for details.

The [gravity-gradient motion example](../examples/gravity_gradient_motion.cpp) evaluates the prescribed orbit and body-frame radial direction inside a `TorqueModel` using the integrator's stage times and attitudes. Three [integration tests](../tests/environment/test_gravity_gradient_integration.cpp) validate the full orbit-to-torque-to-propagator chain. The numerical experiment below provides a separate planar physical benchmark. The [environmental perturbations example](../examples/environmental_perturbations.cpp) adds a residual spacecraft dipole in the idealized field and integrates the sum of both body-frame torques. The [three combined integration tests](../tests/environment/test_environmental_integration.cpp) exercise the same physical composition with limiting cases and timestep refinement. The next sections give numerical validation for both scenarios.

---

## Numerical validation

### Torque-free rigid-body motion

The [torque-free example](../examples/torque_free_motion.cpp) propagates an asymmetric body with diagonal inertia `(2, 3, 4) kg·m²`, identity initial attitude, body rate `(0.5, 1.0, 0.2) rad/s` and zero external torque. Both integrators use a 0.01 s timestep for 20 s (2,000 steps, 2,001 samples).

![Body-frame angular velocity for Euler and RK4](figures/angular_velocity.png)

Although their angular-rate trajectories appear close, energy and inertial angular momentum diagnostics expose differences in numerical conservation.

| Diagnostic | Forward Euler | RK4 |
|---|---:|---:|
| Rotational energy relative error at 20 s | approx. 1.35% | below the 10⁻¹⁰% scale in the observed run |
| Inertial angular momentum vector relative error at 20 s | approx. 0.8% | approx. 5 × 10⁻⁹% |
| Quaternion norm absolute error | order 10⁻¹⁶ | order 10⁻¹⁶ |

The reported values are approximate readings from the developer's plots for this scenario, not general accuracy guarantees. Quaternion normalization is enforced by both integrators; it does not imply conservation of energy, angular momentum or exact attitude.

![Relative rotational kinetic energy error](figures/kinetic_energy_err.png)

![Relative inertial angular momentum vector error](figures/angular_momentum_err.png)

Energy error is measured relative to its initial value; the angular momentum error uses the Euclidean norm of the difference between inertial vectors, divided by the initial vector norm. Both conservation errors are expressed in percent, and exact zeros are omitted from logarithmic plots.

### Analytical convergence

The [convergence example](../examples/convergence_study.cpp) uses spherical inertia `4 Id₃ kg·m²`, identity attitude, zero initial rate and constant torque `(0, 0, 4) N·m`. At the fixed final time of 1 s, the exact quaternion is `(cos(0.25), 0, 0, -sin(0.25))`.

The error is the smaller of the coefficient-space distances to the exact quaternion and its negative, accounting for the quaternion double cover. It is dimensionless, not an angular error in radians.

![Convergence of Euler and RK4 against the analytical solution](figures/convergence_study.png)

| Method | Theoretical global order | Measured order (rounded) |
|---|---:|---:|
| Forward Euler | 1 | 1.00 |
| RK4 | 4 | 4.00 |

Six timesteps from 0.2 s to 0.00625 s were used. The measured slopes come from a linear fit in log-log space. For the smallest timestep, the reported coefficient errors are approximately 1.56 × 10⁻³ (Euler) and 1.02 × 10⁻¹² (RK4). These results validate the expected order for this benchmark, not all possible dynamics or timestep regimes.

### Ideal angular velocity damping

The [damping example](../examples/angular_velocity_damping.cpp) applies a state-dependent ideal body-frame torque, `tau_B = -k omega_B`, with k = 1 N m s/rad. The asymmetric rigid body has inertia diag(2, 3, 4) kg m², identity initial attitude and initial angular velocity (0.5, 1.0, 0.2) rad/s. RK4 propagates for 20 s with dt = 0.01 s (2,000 steps, 2,001 samples).

![Body-frame angular velocity components under ideal damping](figures/damping_angular_velocity.png)

For a constant inertia tensor, the rotational power balance gives

    T = 0.5 omega_B^T I_B omega_B
    dT/dt = omega_B^T tau_B = -k ||omega_B||^2 <= 0.

This energy decrease is a physical consequence of the applied feedback, rather than a numerical conservation error. The initial energy is 1.83 J.

![Rotational kinetic energy under ideal damping](figures/damping_kinetic_energy.png)

![Angular speed decay on a logarithmic vertical scale](figures/damping_angular_speed.png)

The plots show all three rate components approaching zero and energy decreasing. Angular speed falls from approximately 1.136 rad/s to roughly 0.0014 rad/s at 20 s (about 99.88% reduction, estimated from the plot). The near-linear trend on a semilogarithmic plot does not establish an exact exponential solution for asymmetric inertia. The damping example is a qualitative physical demonstration; the analytical rate tests use spherical inertia, and a quantitative work-energy residual for the asymmetric example is deferred.


### Gravity-gradient attitude libration

The [gravity-gradient example](../examples/gravity_gradient_motion.cpp) uses a prescribed circular Earth-like orbit of radius 7,000 km and gravitational parameter μ = 3.986 × 10¹⁴ m³/s². The rigid body has inertia diag(2, 3, 4) kg·m²; its initial attitude is displaced by +20° about the common orbital normal relative to RTN, and its inertial angular rate initially equals the mean motion (0, 0, n) in body coordinates. The passive quaternion is constructed with angle −20°. RK4 integrates for three orbital periods with 2,000 steps per orbit (6,000 steps, 6,001 samples; dt ≈ 2.914 s). The mean motion is approximately 1.078 × 10⁻³ rad/s and the orbital period is approximately 97.14 min.

The [Python analysis](../scripts/analyze_gravity_gradient.py) reconstructs the planar relative attitude δ, the relative rate and the analytical gravity-gradient torque from the CSV. This reconstruction is valid for the planar scenario, not a general three-dimensional quaternion-to-yaw conversion.

![Gravity-gradient libration relative to RTN, relative angular rate and reconstructed torque](figures/gravity_gradient_motion.png)

The gravity gradient produces restoring oscillations about radial alignment, without artificial damping. For principal-axis inertia and this planar motion, the exact reduced equation is

    I_z δ̈ = -(3/2) n² (I_y - I_x) sin(2δ).

In the small-angle limit, the libration angular frequency is n sqrt(3(I_y - I_x)/I_z). The finite initial amplitude increases the period; the nonlinear analytical value below follows from the pendulum-period integral in the [conventions](conventions.md#planar-gravity-gradient-libration). The analytical peak relative rate is n sqrt(3(I_y - I_x)/I_z) sin(20°).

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

The [combined environmental example](../examples/environmental_perturbations.cpp) reuses the gravity-gradient experiment's orbit, inertia, initial attitude and rate, RK4 timestep and three-orbit duration (6,001 samples). In addition it uses a static, centered source dipole of magnitude 8 × 10²² A·m² inclined 15° from the negative inertial z-axis, with components proportional to (sin 15°, 0, −cos 15°). The residual spacecraft dipole is fixed in body coordinates at (0.05, 0, 0) A·m². These are illustrative model parameters, not an epoch-specific Earth field or a measured spacecraft residual moment.

At each integration stage, the environment evaluates the orbit, transforms both radial direction and magnetic field to B, and applies

    τ_env,B = τ_gg,B + m_B × B_B.

The cross-axis magnetic torque drives genuinely three-dimensional motion, unlike the preceding planar libration. The [Python analysis](../scripts/analyze_environmental_perturbations.py) reconstructs the passive DCM from the scalar-first quaternion, composes R_BO = R_BI R_OI^T, and computes the unsigned principal rotation angle of R_BO. The orbital-relative angular rate in body axes is ω_B − n R_BI e_z,I. It also reconstructs the two disturbance torques and their vector sum.

![RTN attitude misalignment, relative angular rates and combined environmental torque magnitudes](figures/environmental_perturbations.png)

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

Three combined integration tests verify gravity-gradient-only and magnetic-only limiting trajectories and improvement under timestep refinement (32 and 64 steps over one orbit compared with a 2,048-step numerical reference). See [environment conventions](conventions.md#magnetic-environment).

---

### PATATA-2 sensor characterization

The [PATATA-2 example](../examples/patata2.cpp) uses the coupled environmental scenario above: 7,000 km circular orbit, μ = 3.986 × 10¹⁴ m³/s², inertia diag(2, 3, 4) kg·m², initial +20° relative yaw, synchronous initial angular rate, the same Earth and spacecraft magnetic dipoles, and gravity-gradient plus magnetic torques. The truth trajectory uses RK4 over three orbital periods with 6,000 fixed steps and 6,001 states including t = 0. The initial combined torque printed in C++ is (0, −1.12644 × 10⁻⁶, −1.32694 × 10⁻⁶) N·m, matching the earlier environmental scenario to displayed precision.

The sensor suite samples the stored states rather than altering the dynamics or drawing random numbers inside RK4 evaluations. All instruments share the exported sampling interval, approximately 2.91426 s (0.343 Hz); the first sample uses elapsed time zero. The inertial solar reference is (1, 0, 0), always visible in this simplified model. The simulation uses `std::mt19937(42)` with the following illustrative settings (identical per-axis sigmas):

| Parameter | Value |
|---|---|
| Gyro measurement noise σ | 2 × 10⁻⁵ rad/s |
| Gyro initial bias (X, Y, Z) | (4, −3, 6) × 10⁻⁵ rad/s |
| Gyro bias random-walk σ | 1 × 10⁻⁷ (rad/s)/√s |
| Magnetometer measurement noise σ | 2 × 10⁻⁷ T |
| Magnetometer initial bias | (5, −3, 4) × 10⁻⁷ T |
| Magnetometer bias random-walk σ | 2 × 10⁻⁹ T/√s |
| Sun sensor Cartesian noise σ before normalization | 0.003 (dimensionless) |

![PATATA-2: ideal and measured gyroscope, magnetometer and Sun sensor channels in body coordinates](figures/patata2_measurements.png)

The Python analysis reconstructs body-frame reference vectors from the true scalar-first attitude using the passive DCM. Gyro and magnetometer residuals are measured minus ideal; subtracting the logged true bias isolates the sampled white noise. The angular separation between the ideal and measured unit Sun vectors is computed as atan2(||s_true × s_measured||, s_true · s_measured).

| Diagnostic | Configured/theoretical | Observed (local run) |
|---|---:|---:|
| Samples | 6,001 | 6,001 |
| Orbital revolutions | 3 | 3.000 |
| Gyro noise sample standard deviations (X, Y, Z), rad/s | Each 2 × 10⁻⁵ | (2.00172769, 1.99172490, 1.98911013) × 10⁻⁵ |
| Magnetometer noise sample standard deviations (X, Y, Z), T | Each 2 × 10⁻⁷ | (1.98880308, 2.00777201, 1.97438874) × 10⁻⁷ |
| Sun sensor angular RMS error | ≈ 0.2431° (small-angle approximation) | 0.24233662° |
| Maximum absolute Sun direction norm error | 0 in exact arithmetic | 3.33066907 × 10⁻¹⁶ |

The empirical white-noise standard deviations differ from their configured values by at most 1.29%. For isotropic small Cartesian noise, only two tangent-plane components contribute to angular error to first order, giving an angular RMS of approximately sqrt(2) × 0.003 rad. The agreement is a check of the simulated sensor model, not a specification of real hardware accuracy.

![PATATA-2: gyro and magnetometer residuals with true bias drift, and Sun sensor angular error](figures/patata2_errors.png)

The residuals fluctuate around the time-dependent biases. Bias trajectories are individual random-walk realizations, not deterministic trends. The Sun sensor measures a unit direction; its angular error is unsigned. The norm error is consistent with floating-point rounding.

Reproduce from the repository root after building the C++ targets and installing NumPy, pandas and Matplotlib:

```bash
./build/patata2
MPLBACKEND=Agg python scripts/analyze_patata2.py
```

The two CSVs are `build/results/patata2_truth.csv` (the existing eight-column truth schema) and `build/results/patata2_sensors.csv` (timestamped measurements, inertial references and true biases for diagnostics). The analysis checks the timestamps match and writes the figures under `build/results/plots/`. Later estimation must use the measurements and reference vectors, never the true attitude, true rate or logged true bias as estimator inputs.

The reported results are from the author's local run with seed 42 and one sampling interval; exact normal samples may differ across C++ standard library implementations. These plots complement 55 GoogleTest sensor cases, including separate statistical mean/covariance tests with 100,000 samples. They do not establish real sensor performance, estimator accuracy or multiple-rate operation. Eclipses, visibility/FOV, saturation, quantization, scale-factor and alignment error, and independently scheduled sensors remain outside the baseline model.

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
./build/patata2
mkdir -p build/results/plots
MPLBACKEND=Agg python scripts/analyze_torque_free.py
MPLBACKEND=Agg python scripts/analyze_convergence.py
MPLBACKEND=Agg python scripts/analyze_damping.py
python scripts/analyze_gravity_gradient.py
MPLBACKEND=Agg python scripts/analyze_environmental_perturbations.py
MPLBACKEND=Agg python scripts/analyze_patata2.py
```

Generated CSV trajectories (including `angular_velocity_damping.csv`, `gravity_gradient_motion.csv` and `environmental_perturbations.csv`) and the convergence table are stored under `build/results/`. The torque-free and convergence analyses also generate diagnostic PDFs under `build/results/plots/`. The torque-free, convergence and damping scripts regenerate their tracked figures in `docs/figures/`; the convergence script prints the measured slopes. The gravity-gradient script displays the three-panel figure interactively and prints the energy-conservation diagnostic after the plot is closed. Save that figure as `docs/figures/gravity_gradient_motion.png` using Matplotlib's save control to reproduce the versioned plot. For a headless run of the energy diagnostic, use `MPLBACKEND=Agg python scripts/analyze_gravity_gradient.py` (the current script does not automatically save a PNG). The combined-environment script prints its torque and work-energy diagnostics and writes `build/results/plots/environmental_perturbations.pdf` (the current script saves that same PDF twice). Its tracked PNG is included in the repository; to regenerate the PNG from the script, add `plt.savefig("docs/figures/environmental_perturbations.png", dpi=160)` before `plt.close('all')`, or change one of the duplicate PDF saves to the PNG path. The `build/` and `.venv/` directories are ignored by Git.

---

The PATATA-2 analysis creates its own plots directory, reads the two synchronized CSVs, prints the instrument diagnostics, and writes `patata2_measurements.png` and `patata2_errors.png` under `build/results/plots/`. To refresh the tracked figures, run `cp build/results/plots/patata2_*.png docs/figures/` from the repository root.
