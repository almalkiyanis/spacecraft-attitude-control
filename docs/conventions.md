# Attitude Conventions

This document defines the mathematical and physical conventions used throughout the spacecraft attitude control simulator

## Reference frames

- I : nominal inertial frame used by the simulator (fixed, non-rotating); its origin is at the central body for the prescribed orbit.
- B : body frame (attached to the rigid body, rotates with it); inertia is defined about the spacecraft center of mass.
- O : local orbital frame (radial-transverse-normal, RTN), defined from the spacecraft's inertial orbital position and velocity.

## Coordinate system handedness

Right-handed, orthonormal axes in all three frames (I, B and O).

## Vector notation

A physical vector v has no "coordinates" of its own; what changes is its numerical representation depending on the frame. Notation : 

    v_I : coordinates of v expressed in the basis of frame I
    v_B : coordinates of v expressed in the basis of frame B
    v_O : coordinates of v expressed in the basis of frame O

All three columns represent the same physical vector, not different vectors. Rotation matrices re-express vectors without translating their origins.

## Rotation matrix notation

R_BI is the matrix that transforms the coordinates of a given vector, expressed in frame I, into its coordinates expressed in frame B : 

    v_B = R_BI * v_I

How to read the subscripts : "from I to B", cancelling right-to-left (the inner index "I" of R_BI cancels with the v_I on the right, leaving the outer index "B"). This convention allows rotations to be chained naturally : 

    R_CI = R_CB * R_BI

Direct consequence : R_IB = R_BI^{-1} = R_BI^T (orthogonal), and it transforms in the opposite direction v_I = R_IB * v_B

Geometric interpretation (useful as a sanity check when debugging) : 

    * The rows of R_BI are the axes of frame B, expressed in frame I
    * The columns of R_BI are the axes of frame I, expressed in frame B

This follows from (R_BI)_if = e_B^i ⋅ e_I^j for orthonormal bases: row i collects the I-frame components of e_B^i, and column j collects B-frame components of e_I^j

## Rotation convention

R_BI, as defined above, is a coordinate transformation (passive) : the physical vector does not move, only the basis in which it is expressed changes. It is the matrix that "carries" coordinates from frame I to frame B

This is distinct from an active rotation : a matrix R(u, theta) that actually rotates a vector within the same frame. Relationship between the two: if frame B is obtained by actively rotating the axes of I via R(u, theta), applying that rotation to the basis vectors of I, then : 

    R_BI = R(u, theta)^T = R(u, -theta)

This distinction is documented explicitly to avoid confusing "rotating the body" with "rotating the coordinate frame" : they are inverse operations of one another.

## Angular units

Radians throughout all code and internal documentation. Degrees are only allowed at the user-facing input/output boundary, never in internal calculations.

## Euler angles (ZYX)

The primary Euler sequence is ZYX (3-2-1), stored as `EulerAngles{roll, pitch, yaw}` in radians.

With roll = phi, pitch = theta and yaw = psi, the active rotation is

    R = R_z(psi) R_y(theta) R_x(phi)

This corresponds to intrinsic yaw-pitch-roll about successive moving axes, or equivalently extrinsic roll-pitch-yaw about fixed axes. Matrix products act on column vectors from right to left.

`eulerZYXToRotationMatrix(angles)` returns this active rotation. When the angles describe the physical orientation of B relative to I, it gives R_IB, so the simulator's passive attitude is

    R_BI = R.transpose()

Conversely, use `rotationMatrixToEulerZYX(R_BI.transpose())` to recover the physical body orientation in this convention. For the corresponding unit quaternion, inversion between the two directions is by conjugation.

The inverse conversion requires a finite matrix belonging numerically to SO(3) and returns canonical angles:

- roll and yaw in [-pi, pi]
- pitch in [-pi/2, pi/2]

At gimbal lock (pitch = +/-pi/2), roll and yaw cannot be recovered independently. The implementation detects numerical gimbal lock when `hypot(R(0,0), R(1,0)) < 1e-12`, sets roll to zero, and recovers an equivalent yaw using `atan2(-R(0,1), R(1,1))`.

At positive gimbal lock this yaw corresponds to psi - phi, and at negative gimbal lock to psi + phi, modulo 2*pi. The recovered angles may differ from the original angles while representing the same rotation. Tests therefore also compare reconstructed rotation matrices.

## Angular velocity convention

omega_B denotes the angular velocity of frame B relative to frame I, expressed in the body frame B. It is defined through the kinematic differential equation of R_BI : 

    R'_BI = - [omega_B]_x R_BI

where [omega_B]_x is the skew-symmetric matrix associated with omega_B. This form is consistent with the passive convention v_B = R_BI v_I above : omega_B is the rate at which the body basis rotates relative to the inertial basis, as seen from inside the body frame.

Equivalently, expressed in the inertial frame, using omega_I = R_IB omega_B : 

    R'_IB = [omega_I]_x R_IB

Notes :

    * omega_B is what a body fixed gyroscope measures directly;
        this is the reason it is chosen as the primary representation (rather than omega_I)
    *Unit : rad/s, consistent with the angle convention above
    * Sign check :a positive body angular velocity follows the 
        right-hand rule for the physical rotation of frame B relative to I. Because R_{BI} is a passive coordinate transformation, its matrix evolves with the opposite rotation sense.

## Quaternion convention

### Component ordering: scalar-first.

q = [q0, q1, q2, q3]^T = [q0, qv^T]^T,   qv = (q1, q2, q3)

### Algebra: 

Hamilton convention (i^2 = j^2 = k^2 = ijk = -1, right-handed multiplication rule), not JPL.

### Unit-quaternion constraint: 

only unit quaternions represent attitudes.

    ‖q‖ = sqrt(q0^2 + q1^2 + q2^2 + q3^2) = 1

### Conjugate and inverse: 

for a unit quaternion, the inverse equals the conjugate.

    q* = [q0, -qv^T]^T,        
    q^{-1} = q* / ‖q‖^2 = q*   (since ‖q‖ = 1)

### Meaning of q_BI: 

mirrors R_BI exactly. q_BI is the unit quaternion such that the pure-quaternion sandwich product transforms v_I into v_B, the same physical vector expressed in frame I vs. frame B:

    v_B = q_BI ⊗ v_I ⊗ q_BI*     
    (v_I, v_B embedded as pure quaternions (0, v))

This is the direct quaternion counterpart of v_B = R_BI v_I; q_BI is never defined independently of that convention.

### Quaternion product (composition): 

Hamilton product, same left-to-right / inner-index-cancels-first order as the matrix chaining rule for R:

    q_CI = q_CB ⊗ q_BI            
    (matches R_CI = R_CB * R_BI)

Hamilton product for a = [a0, av], b = [b0, bv]:

    a ⊗ b = [ a0*b0 - av·bv ,  a0*bv + b0*av + av×bv ]

### Composition is not commutative: 

    q_CB ⊗ q_BI ≠ q_BI ⊗ q_CB in general (same as matrices).

### Relation to R_BI: 

writing q_BI = [q0, qv], with [qv]_× the skew-symmetric matrix of qv (same skew() used for Rodrigues):

    R_BI = I + 2*q0*[qv]_x + 2*[qv]_x^2

This is the same sandwich-product map used everywhere else in this project (compare to axisAngleToRotationMatrix), applied directly to the components of q_BI — no separate "active quaternion" needs to be introduced first.

### Quaternion kinematics (with ω_B as already defined above):

    q̇_BI = -(1/2) * ω_B_quat ⊗ q_BI,     
    ω_B_quat = (0, ω_B)

Sign and multiplication side were checked numerically (finite-difference R(q(t)) against Ṙ_BI = -[ω_B]_x R_BI) rather than assumed — a plain Ṙ = ...  sign is easy to get backwards from memory, and this is exactly the kind of thing that should be verified once, in writing, before any code depends on it. Left-multiplying q_BI by ω_B_quat (rather than right-multiplying) is the form consistent with ω_B being resolved in the body frame under this project's R_BI convention; this was also verified numerically, since right vs. left multiplication cannot be told apart when testing only from the identity attitude (both give the same answer there).

### Kinematic derivatives and the unit-quaternion constraint

`rotationMatrixDerivative(R_BI, omega_B)` returns the matrix derivative, not a rotation matrix. It requires a finite input matrix numerically in SO(3) and finite body-rate components.

`Quaternion::derivative(omega_B)` requires a unit attitude quaternion and finite body-rate components. It returns a general quaternion (the four-component time derivative), not an attitude. Its result must not be normalized or passed to `toRotationMatrix()`.

Differentiating the unit constraint gives

    q^T q = 1
    d(q^T q)/dt = 2 q^T q_dot = 0

Thus q_dot is tangent to S^3, rather than itself lying on S^3. By multiplicativity of the Hamilton-product norm,

    ||q_dot|| = (1/2) ||omega_B||

for a unit attitude quaternion. At zero rate, q_dot is the zero quaternion, while q remains unchanged. These properties and the DCM/quaternion kinematics agreement are covered by unit tests, including centered finite differences at non-identity attitudes.

A forward Euler step in coefficient space illustrates why a numerical integrator must handle the unit constraint:

    q_next = q + dt q_dot
    ||q_next||^2 = 1 + dt^2 ||q_dot||^2

in exact arithmetic for a unit q. Forward Euler leaves S^3 for a nonzero derivative and nonzero time step. The numerical integrators described below therefore normalize propagated attitudes.

### Analytical constant-body-rate propagation

If omega_B is constant over a time interval dt, define

    speed = ||omega_B||
    u = omega_B / speed
    theta = speed * dt

For nonzero speed, the passive convention gives the incremental quaternion

    delta_q = (cos(theta/2), -u sin(theta/2))

and the exact constant-rate solution

    q_BI(t + dt) = delta_q ⊗ q_BI(t)

The increment multiplies from the left because the rate is expressed in B. The corresponding matrix solution is

    R_BI(t + dt) = exp(-[omega_B]_x dt) R_BI(t)
                 = R(u, -theta) R_BI(t)

where R(u, -theta) is the active axis-angle matrix returned by Rodrigues' formula, used here to form the passive coordinate increment.

`Quaternion::propagateConstantRate(omega_B, dt)` implements this solution using `fromAxisAngle(u, -theta)` and the Hamilton product. It accepts finite signed dt (seconds) and finite body rates (rad/s), with a unit attitude as input. It returns the original quaternion for dt = 0 or speed = 0, after input validation, and rejects non-finite angular-speed norms when a nonzero time step requires their computation. An overflowing angle is rejected by the axis-angle conversion. Negative dt propagates backward under the same constant-rate assumption.

The product of unit quaternions preserves the unit norm in exact arithmetic; floating-point rounding can still cause drift. No explicit result renormalization is performed by this analytical propagator. Its tests cover known rotations, norm preservation in the tested cases, composition of time intervals, reversibility and agreement with matrix propagation. It is not a substitute for a general integrator when omega_B varies with time.

### Double cover — important for tests and control: 

q and -q represent the exact same attitude (same R_BI, since R_BI above is quadratic in q). Consequences documented explicitly so they aren't rediscovered as bugs later:

    * When comparing attitudes, use representsSameRotation() or compare
        the resulting rotation matrices. isApprox() compares coefficients
        and remains useful when testing quaternion algebra.
    * Any quaternion-error metric used in control (e.g.
        q_err = q_desired* ⊗ q_actual) must be built with this in mind, since a naive difference can blow up near q ≈ -q even when the physical attitude error is small.

`Quaternion::representsSameRotation(other, tol)` checks that both quaternions are unit norm within the class's unit-norm tolerance, normalizes them, and compares `min(||q1 - q2||, ||q1 + q2||)` with `tol`. The tolerance must be finite and non-negative and measures Euclidean coefficient distance, not an angle in radians.

## Rigid-body rotational dynamics

### Reference point and frame

The rigid-body model describes rotation about the center of mass. The inertia tensor `I_B`, angular velocity `omega_B`, angular momentum `H_B` and applied net torque `tau_B` are expressed in body-frame coordinates. The inertia tensor is constant in this frame for a rigid body of fixed mass distribution. In inertial coordinates,

    I_I = R_BI^T I_B R_BI

The subscript I denotes the inertial frame, not an identity matrix. The identity matrix is denoted by Id_3 here.

### Inertia tensor and admissible principal moments

For point masses with positions r_i relative to the center of mass in body coordinates,

    I_B = sum_i m_i (||r_i||^2 Id_3 - r_i r_i^T)

with units kg m^2. The tensor is real and symmetric. Its eigenvalues are the principal moments of inertia. The current nonsingular three-dimensional dynamics model requires that all principal moments be strictly positive. It also requires the physical triangle inequalities:

    I_1 + I_2 >= I_3
    I_2 + I_3 >= I_1
    I_3 + I_1 >= I_2

These follow from nonnegative mass and squared distances. For example, I_x + I_y - I_z = 2 sum_i m_i z_i^2 in principal axes. Equality is allowed for a noncollinear planar mass distribution; singular inertia tensors are outside the current model.

`isValidInertiaTensor()` returns a Boolean. It checks finite coefficients, approximate symmetry (tolerance 1e-9), successful self-adjoint eigendecomposition, finite strictly positive principal moments, and the triangle inequality for the largest eigenvalue. The present inequality comparison has no explicit rounding tolerance. Use symmetric input tensors; near-planar and approximately symmetric inputs warrant further numerical refinement.

### Angular momentum and rotational kinetic energy

    H_B = I_B omega_B
    H_I = R_BI^T H_B
    T = (1/2) omega_B^T I_B omega_B = (1/2) omega_B dot H_B

The units are kg m^2/s for angular momentum and joules for energy. H_B and omega_B are not necessarily parallel: they are parallel for rotation about a principal axis, or for spherical inertia.

`angularMomentum()` computes H_B; `rotationalKineticEnergy()` reuses it and its input validation. Invalid inertia tensors or non-finite angular velocities raise `std::invalid_argument`.

### Euler's rigid-body equations

The inertial angular-momentum equation is dH_I/dt = tau_I. From the transport theorem and our passive DCM convention,

    dH_I/dt = R_BI^T (H_dot_B + omega_B x H_B)

and hence, since I_B is constant,

    I_B omega_dot_B + omega_B x (I_B omega_B) = tau_B

The cross product is the gyroscopic term. A torque-free body does not in general have constant body-frame angular velocity. That term vanishes when omega_B is parallel to H_B, including spherical inertia and rotation about a principal axis.

`angularVelocityDerivative()` solves the linear system

    I_B omega_dot_B = tau_B - omega_B x H_B

using Eigen's LLT Cholesky factorization I_B = L L^T, rather than forming an explicit inverse. It validates the inertia tensor and body rates through `angularMomentum()` and rejects non-finite torque components. Invalid inputs raise `std::invalid_argument`; a failed Cholesky factorization raises `std::runtime_error`. The exact equations assume a symmetric inertia tensor; Eigen's default LLT uses the lower triangular part, whereas the moment calculation multiplies the supplied matrix. For consistency, use symmetric tensors.

Units: omega_B in rad/s, omega_dot_B in rad/s^2, and tau_B in N m.

### Differential conservation laws and power balance

In the absence of net external torque,

    dH_I/dt = 0
    dT/dt = 0

However, H_B can vary because the body frame rotates. The tests check the inertial derivative through the equivalent body-coordinate residual

    I_B omega_dot_B + omega_B x H_B = 0

With an applied torque, the rotational power balance is

    dT/dt = H_B dot omega_dot_B = tau_B dot omega_B

These properties are tested at the instantaneous derivative level. Conservation over finite time intervals depends on the integration method and will be validated during numerical propagation. The current dynamics functions evaluate instantaneous derivatives; they do not advance the state in time.

### Coupled attitude and angular-rate state

The differential state of the rigid body is represented by

    x = (q_BI, omega_B)

where q_BI is a unit quaternion and omega_B is the angular velocity resolved in B. The state has seven stored scalar components subject to one unit-norm constraint, giving six independent degrees of freedom.

Its coupled derivative is

    q_BI_dot = -0.5 (0, omega_B) ⊗ q_BI
    I_B omega_B_dot = tau_B - omega_B x (I_B omega_B)

In the C++ API (`sac::dynamics`):

- `RigidBodyState` stores `q_BI` and `omega_B`.
- `RigidBodyStateDerivative` stores `q_BI_dot` and `omega_B_dot`. The quaternion derivative is a general quaternion tangent to the unit sphere at a unit attitude; it is not an attitude itself.
- `stateDerivative(inertia_B, state, torque_B)` evaluates both equations by reusing `Quaternion::derivative()` and `angularVelocityDerivative()`. It inherits their validation and exception behavior.

The attitude must be unit norm within the quaternion API's tolerance. The aggregate state type itself does not enforce the constraint at construction; the derivative function validates it. This distinction is important for numerical propagation: finite steps and intermediate integration stages can leave the unit sphere. The numerical integrators handle those stages using the normalization policy below, without normalizing derivatives.

The coupled derivative is tested for zero motion, torque-free motion with spherical and asymmetric inertia, applied torque from rest, and invalid inputs. The returned derivatives describe instantaneous evolution; neither the derivative function nor the state structures implement finite-time integration.

## Numerical propagation

### Fixed-step interface and assumptions

The single-step functions return a new `RigidBodyState`. Both integrate the same coupled equations and reuse `stateDerivative()`. Inertia is constant in B. A constant inertial-frame torque is not generally constant in B.

The generalized overloads are

```cpp
eulerStep(inertia_B, state, torque_model, time, dt);
rk4Step(inertia_B, state, torque_model, time, dt);
```

where `sac::propagation::TorqueModel` (defined in `TorqueModel.hpp`) is

```cpp
using TorqueModel = std::function<
    Eigen::Vector3d(double, const sac::dynamics::RigidBodyState&)
>;
```

The model receives the evaluation time in seconds and the corresponding rigid-body state and must return the net torque in body-frame components, in N m. It may depend on time, attitude and angular velocity. Transform any inertial-frame torque into B using the attitude at the evaluation stage. Models should be deterministic and free of unintended side effects; any state needed for a dynamical actuator or controller must be modeled explicitly instead of implicitly advancing it inside a callback.

The original constant-torque overloads `eulerStep(inertia_B, state, torque_B, dt)` and `rk4Step(inertia_B, state, torque_B, dt)` are retained. Generalized Euler evaluates the model and delegates to constant Euler; constant RK4 wraps its torque as a callable and uses the generalized RK4 implementation with an arbitrary starting time of 0.

Time is measured in seconds. A finite signed dt is accepted; the generalized overloads require finite initial time. dt = 0 returns the original state after evaluating the model once at the initial state and time and validating the initial derivative. For backward propagation, negative dt integrates the same prescribed model backwards.

### Forward Euler

Let x_n = (q_n, omega_n), t_n be the initial time, h = dt, and f(t, x) be the coupled derivative with fixed inertia and torque tau_B(t, x). Forward Euler evaluates k_1 = f(t_n, x_n) and computes

    q_next = normalize(q_n + h k_1.q_BI_dot)
    omega_next = omega_n + h k_1.omega_B_dot

Quaternion addition here means component-wise addition, not Hamilton multiplication. Both increments use the same initial state. The local truncation error is O(h^2) and the global error is O(h) for a smooth problem over a fixed time interval.

### Fourth-order Runge-Kutta and intermediate attitudes

RK4 combines four derivative evaluations at the initial, two midpoint and final stage states. Because `stateDerivative()` requires a unit attitude, define the normalized evaluation extension

    F(t, x) = f(t, (normalize(q), omega))

for a state x = (q, omega) with nonzero quaternion coefficients. It agrees with the physical derivative on the unit sphere. The implementation evaluates

    k_1 = f(t_n, x_n)
    k_2 = F(t_n + h/2, x_n + (h/2) k_1)
    k_3 = F(t_n + h/2, x_n + (h/2) k_2)
    k_4 = F(t_n + h, x_n + h k_3)

The torque model is evaluated with the same time and normalized stage state supplied to the dynamics; in general the four returned torques differ.

and computes the unprojected weighted update

    x_raw = x_n + (h/6) (k_1 + 2 k_2 + 2 k_3 + k_4)

Increment arithmetic is component-wise for both quaternion and angular velocity. Each stage starts from x_n; the normalized stage is used for derivative evaluation, not as the base state for the next increment. The returned state uses normalize(q_raw) and omega_raw.

The initial attitude is validated, not silently repaired. Intermediate RK4 attitudes and final Euler/RK4 attitudes are normalized; quaternion derivatives and weighted derivative increments are never normalized. For a smooth extension near the exact unit-quaternion trajectory, RK4 retains local error O(h^5) and global error O(h^4), with final normalization preserving the order. Norm preservation does not imply exact attitude dynamics, angular momentum or energy conservation.

### Validation and numerical limitations

The step functions reject non-finite dt and inherit input validation from the coupled derivative. Generalized steps reject an empty model and non-finite initial time; RK4 also rejects non-finite midpoint or end times (including overflow in their computation). Returned torque components are validated by the coupled derivative at every evaluation. The callback is invoked before that derivative validation, so it should handle its inputs appropriately; exceptions raised by the model propagate to the caller. Both check the final angular velocity for finite components and throw `std::runtime_error` otherwise. Numerical failures in intermediate RK4 stages or quaternion normalization may currently propagate exceptions from the underlying APIs; consistent classification and dedicated intermediate-overflow tests remain future work.

A principal-axis constant-torque benchmark uses spherical inertia 4 Id_3, torque (0, 0, 4) N m, an identity initial attitude and zero initial body rate:

    omega_B(t) = (0, 0, t)
    theta(t) = t^2 / 2
    q_BI(t) = (cos(t^2 / 4), 0, 0, -sin(t^2 / 4))

The one-second timestep-refinement tests verify attitude coefficient-error ratios near 2 for Euler and 16 for RK4 when the timestep is halved. At dt = 0.1 s, the RK4 attitude coefficient error is less than 1/100000 of the Euler error for this benchmark. These errors compare nearby quaternions following the same continuous sign from the initial attitude. For general attitude comparisons, account for double cover as documented above.

The constant-torque benchmark verifies all samples of a complete RK4 trajectory, including quaternion unit norm. Standalone torque-free and constant-torque convergence experiments extend validation to longer trajectories and timestep refinement. Neither numerical integrator is inherently energy- or momentum-preserving; the observed conservation errors depend on the scenario, timestep and method.

### Fixed-step trajectory simulation

`sac::propagation::simulate(inertia_B, state, torque_B, dt, num_steps, method)` returns a `std::vector<SimulationSample>` rather than only the propagated endpoint. Each `SimulationSample` contains a timestamp `time` in seconds and a `RigidBodyState` containing the scalar-first attitude quaternion and body-frame angular velocity.

The method is selected through `IntegrationMethod::Euler` or `IntegrationMethod::RK4`. The overload `simulate(inertia_B, initial_state, torque_model, dt, num_steps, method)` passes the same constant inertia, model and the current sample time to the selected integrator at every step. The original constant-torque overload wraps its torque as a callable. All trajectories start at t = 0.

For N = num_steps, the returned trajectory contains N + 1 samples:

    t_i = i dt, i = 0, ..., N
    x_0 = initial state
    x_(i+1) = selectedStep(I_B, x_i, torque_model, t_i, dt)
    t_final = N dt

Timestamps are computed from the index, rather than by repeated addition, to avoid cumulative rounding error in the simulation clock. The initial sample is stored unchanged; subsequent attitudes inherit the normalization policy of the chosen integrator.

Unlike the single-step interfaces, `simulate()` requires finite, strictly positive dt. A zero-step request is valid and returns exactly the initial sample at t = 0, after evaluating the model once at t = 0 and validating the initial derivative. For positive step counts, physical validation is performed by the integrators after storage reservation, without a redundant initial model evaluation. Successful Euler steps evaluate the model once and successful nonzero RK4 steps evaluate it four times. Empty models, invalid physical inputs, timestep, method or non-finite total duration raise `std::invalid_argument` through the simulation and derivative validation paths. An excessive sample count is rejected with `std::length_error` before computing N + 1 and reserving storage; allocation failures may still propagate for large but representable requests.

The simulator tests check sampling and timestamps, zero-step behavior, stationary motion and a forced RK4 trajectory against the analytical constant-torque solution above. The benchmark checks quaternion coefficient error, body-rate error and unit norm at every sample. The CSV export described below uses this trajectory interface. The standalone torque-free experiment additionally checks conservation diagnostics over a 20 s trajectory. Generalized-model tests check constant-torque equivalence, analytical spherical-inertia angular-rate trajectories for tau_B = (0, 0, 4t) and tau_B = -k omega_B, and invalid model outputs during propagation. Unit norm is checked in the rate benchmarks; this does not independently verify attitude accuracy.

### CSV trajectory export

`sac::propagation::writeTrajectoryCsv(trajectory, path)` writes a `std::vector<SimulationSample>` to the requested `std::filesystem::path`. The output is comma-separated text with one header and one data row per sample, in the original trajectory order.

The header is fixed:

```csv
time_s,q0,q1,q2,q3,omega_B_x,omega_B_y,omega_B_z
```

| Column | Meaning | Units |
|---|---|---|
| `time_s` | Sample timestamp | s |
| `q0` | Scalar component of the passive attitude quaternion q_BI | dimensionless |
| `q1`, `q2`, `q3` | Hamilton quaternion vector components, in x, y, z order | dimensionless |
| `omega_B_x`, `omega_B_y`, `omega_B_z` | Body rate relative to the inertial frame, resolved in B | rad/s |

The exporter preserves the stored quaternion coefficients, including their sign, without renormalizing or converting them. It does not export inertia, the applied torque or the integration method; keep those scenario parameters alongside the trajectory for reproducibility. Derived quantities such as quaternion norm, kinetic energy and inertial angular momentum can be calculated in Python using the recorded state and known inertia.

Numeric output uses `std::setprecision(std::numeric_limits<double>::max_digits10)` with the default floating-point format and `std::locale::classic()`. This provides enough significant digits for a finite double-precision value to be recovered under compatible parsing and uses a decimal point regardless of the locale. Scientific notation is permitted. Numerical round-trip tests compare parsed double values with their originals, not necessarily identical decimal spellings.

The exporter writes the supplied samples without additional physical or time-order validation. An empty trajectory currently produces only the header. The destination's parent directory must exist, and opening an existing file overwrites it. Failure to open the file, or a failed write/close operation, raises `std::runtime_error`. Output is not atomic; an I/O failure may leave an incomplete file.

The three CSV tests cover exact header and row content, numerical round-trip precision and failure when the output path identifies an existing directory. Runnable C++ examples and Python analyses of generated trajectories complete the representative validation scenarios of Milestone 6.

### Trajectory diagnostics and convergence

For constant inertia and no applied torque, the exact rotational kinetic energy T and inertial angular momentum vector H_I are constant:

    H_B = I_B omega_B
    H_I = R_BI^T H_B
    T = 0.5 omega_B^T H_B

With the unit, scalar-first passive quaternion q_BI = (q0, qv), rotation into the inertial frame uses the conjugate, so

    H_I = (q0^2 - qv^T qv) H_B + 2 qv (qv^T H_B) - 2 q0 (qv × H_B)

The minus sign in the cross-product term follows from the inverse frame transformation. The Python torque-free analysis computes H_B for every sample, applies the above expression, and compares H_I to its initial value. The example starts with identity attitude, so H_I(0) = H_B(0); for a general initial attitude the inertial reference must be obtained by transforming the initial body-frame momentum.

For nonzero initial energy and angular momentum norm, conservation diagnostics in percent are

    e_T = 100 abs(T - T_initial) / abs(T_initial)
    e_H = 100 ||H_I - H_I_initial|| / ||H_I_initial||

The vector difference in e_H detects directional changes as well as magnitude changes. These relative formulas require a nonzero denominator. Quaternion norm error is dimensionless:

    e_norm = abs(||q_BI|| - 1)

The current Python script multiplies e_norm by 100 when plotting percent. Exact zeros are masked for logarithmic plots. A unit norm alone is not evidence of accurate attitude.

For analytical attitude convergence with unit quaternions, the standalone benchmark uses the sign-invariant coefficient distance

    e_q = min(||q_numerical - q_exact||, ||q_numerical + q_exact||)

This is a dimensionless chordal distance, rather than an attitude angle or relative percent error. If the physical rotation difference is alpha in [0, pi], e_q = 2 sin(alpha/4). The distance avoids cancellation from an inverse cosine near identity. A log-log fit of e_q against timestep at fixed final time estimates global order p in e_q ≈ C dt^p. The six-step-size constant-torque experiment reports p ≈ 1.00 for Euler and p ≈ 4.00 for RK4 in this scenario.

### Ideal angular-rate damping

The example `angular_velocity_damping` uses the state-feedback model

    tau_B(t, x) = -k omega_B, k > 0.

The scalar damping gain has units N m per rad/s. With constant body-frame inertia,

    dT/dt = omega_B^T tau_B = -k ||omega_B||^2 <= 0.

Thus damping dissipates rotational kinetic energy. Unlike torque-free motion, conservation of T is not expected. Inertial angular momentum is also not conserved under a nonzero applied net torque. For spherical inertia I_B = J Id_3, an analytical rate benchmark is omega_B(t) = omega_B(0) exp(-kt/J). For asymmetric inertia the gyroscopic term generally couples the axes, so the same scalar exponential is not an exact rate solution. The example demonstrates ideal angular-rate damping, without targeting a specific attitude or modeling actuator constraints.

See the [README](VALIDATION.md#numerical-validation) for scenario parameters, results and reproduction instructions.

## Orbital environment

### Prescribed circular orbit

The central body is idealized as a point mass (or a spherically symmetric gravitating body outside its surface). The spacecraft follows a prescribed circular orbit in the inertial xy-plane, with prograde motion about +z_I and initial position along +x_I.

    r > 0                 orbital radius, measured from the central body's center [m]
    mu = GM > 0           central-body gravitational parameter [m^3/s^2]
    t                     time relative to the initial orbital state [s]
    n = sqrt(mu/r^3)      mean motion [rad/s]
    T_orbit = 2 pi/n     orbital period [s]

With theta = n t,

    r_I(t) = r [cos(theta), sin(theta), 0]^T
    v_I(t) = r n [-sin(theta), cos(theta), 0]^T

`CircularOrbit::meanMotion()` evaluates sqrt(mu/r)/r. `stateAt(t)` returns an `OrbitalState` containing r_I and v_I. Velocity is the derivative of inertial position. Negative time is supported. The analytical specific orbital invariants are

    ||r_I|| = r
    ||v_I|| = r n = sqrt(mu/r)
    r_I · v_I = 0
    epsilon = ||v_I||^2/2 - mu/r = -mu/(2r)
    h_I = r_I × v_I = [0, 0, sqrt(mu r)]^T.

The specific energy has units m^2/s^2 and the specific angular momentum has units m^2/s. The benchmark r = 4 m, mu = 16 m^3/s^2 gives n = 0.5 rad/s, T_orbit = 4 pi s, speed 2 m/s, epsilon = -2 m^2/s^2 and h_I = [0, 0, 8]^T m^2/s.

This is not a numerical translational integrator: orbital translation is independent of the attitude and there is no thrust, orbit decay or eccentricity/inclination propagation. Finite, strictly positive r and mu and finite t are required. Extreme but finite combinations can still cause unrepresentable derived quantities or loss of trigonometric phase accuracy.

### Local orbital frame (RTN)

Let e_R, e_T and e_N be unit vectors expressed in inertial coordinates:

    e_R = r_I / ||r_I||                  radial, pointing away from the central body
    e_N = (r_I × v_I) / ||r_I × v_I||     normal, aligned with orbital angular momentum
    e_T = e_N × e_R                      transverse, in the orbital plane

The ordering is right-handed: e_R × e_T = e_N. In general e_T is not the velocity direction; for the prescribed circular orbit they coincide.

The passive inertial-to-orbital matrix returned by `rtnRotationMatrix(state)` stores these axes as **rows**:

    R_OI = [ e_R^T ]
           [ e_T^T ]
           [ e_N^T ]

    a_O = R_OI a_I
    R_IO = R_OI^T
    a_I = R_IO a_O

In exact arithmetic R_OI R_OI^T = Id_3 and det(R_OI) = +1. The columns of R_IO are the RTN axes expressed in I. With our passive attitude convention, the orbital-to-body transformation is

    R_BO = R_BI R_IO = R_BI R_OI^T.

For a general nondegenerate orbit state, r_O = R_OI r_I = [||r_I||, 0, 0]^T and v_O = R_OI v_I = [v_R, v_T, 0]^T, where

    v_R = e_R · v_I
    v_T = ||r_I × v_I|| / ||r_I|| > 0.

These are coordinate projections of central-body-relative inertial vectors, not positions relative to a spacecraft-centered origin or derivatives in a rotating coordinate system. In particular, for the circular orbit r_O = [r, 0, 0]^T is constant even though the projected inertial velocity v_O = [0, r n, 0]^T is nonzero. Differentiating rotating-frame coordinates requires the frame rotation term, which is not implemented in this API.

Sanity checks for the prescribed orbit:

- At t = 0 the frames coincide: R_OI = Id_3.
- At t = T_orbit/4, the inertial radial direction is +y_I, transverse direction is -x_I and normal is +z_I. Thus

      R_OI = [  0  1  0 ]
             [ -1  0  0 ]
             [  0  0  1 ]

The implementation requires finite position/velocity components, finite strictly positive stable norms and a well-defined orbital plane. It normalizes both inputs before computing their cross product so the degeneracy threshold is dimensionless:

    ||e_R × (v_I / ||v_I||)|| = |sin(angle(r_I, v_I))| > 1e-12.

Parallel, antiparallel and nearly collinear states are rejected with `std::invalid_argument`. Positive independent scaling of position and velocity does not alter RTN axes. This threshold guards against degeneracy, not a general accuracy guarantee arbitrarily close to it.

### Gravity-gradient torque

The gravity gradient is the variation of the central-body gravitational field across an extended spacecraft. To leading order in spacecraft dimensions divided by orbital radius, the gravitational tidal acceleration relative to the spacecraft center of mass is

    delta_a_B ≈ (mu/r^3) (3 r_hat_B r_hat_B^T - Id_3) rho_B,

where rho_B denotes a mass element's displacement from the spacecraft center of mass, and r_hat_B is the unit vector in the outward radial direction.

Integrating rho_B × delta_a_B over the mass distribution gives the leading-order gravity-gradient torque:

    r_B = R_BI r_I
    r = ||r_B||
    r_hat_B = r_B / r

    tau_gg,B = (3 mu/r^3) r_hat_B × (I_B r_hat_B).

Here I_B is the spacecraft's inertia tensor about its center of mass, expressed in body coordinates [kg m^2]; r_B is the central-body-center-to-spacecraft-center-of-mass vector expressed in the body basis [m], not the location of the central body relative to the spacecraft origin. The factor mu/r^3 has units s^-2, so the torque has units N m. Use the cross-product order shown above. No orbital-frame transformation is needed to compute this torque.

Consequences used in the unit tests:

- Spherical inertia or radial alignment with a principal inertia axis gives zero torque.
- The torque is orthogonal to r_B.
- Replacing r_B by -r_B leaves the torque unchanged because both cross-product arguments reverse sign.
- For a fixed radial direction and inertia, torque scales as mu/r^3.
- For diagonal inertia diag(I_x, I_y, I_z), writing r_hat_B = (x, y, z),

      tau_gg,B = (3 mu/r^3) [(I_z-I_y) y z, (I_x-I_z) z x, (I_y-I_x) x y]^T.

For I_B = diag(2, 3, 4) kg m^2, r_B = (3, 4, 0) m and mu = 125 m^3/s^2, r = 5 m, r_hat_B = (0.6, 0.8, 0) and tau_gg,B = (0, 0, 1.44) N m.

`gravityGradientTorque(inertia_B, r_B, mu)` uses the existing inertia validator, a stable norm and the factor 3 (((mu/r)/r)/r). It rejects invalid inertia, nonpositive or nonfinite mu, and a position with nonfinite components or nonpositive/nonfinite norm. A nonfinite computed torque produces `std::overflow_error`. Underflow and accuracy for extreme finite parameter combinations are not guaranteed.

### Coupling to attitude propagation

The environment functions above are independently unit-tested. The `gravity_gradient_motion` example connects the prescribed orbit and gravity-gradient model through the existing `TorqueModel` callable, evaluating

    orbital_state = orbit.stateAt(t_stage)
    r_B = R_BI(q_BI_stage) orbital_state.r_I
    tau_B = gravityGradientTorque(I_B, r_B, mu)

using the integrator's evaluation time and attitude, including the normalized RK4 intermediate attitudes. The torque then enters the rigid-body Euler equations in B. The varying orbital radial direction and changing spacecraft attitude affect the applied torque without feeding attitude back into translational motion.

The three integration tests verify zero-torque equivalence for spherical inertia, synchronous principal-axis alignment with RTN, and convergence under timestep refinement using a finer numerical reference. The combined environmental model and its integration tests are described in the magnetic environment section below.

### Planar gravity-gradient libration

For the prescribed circular orbit, suppose the spacecraft's body z-axis is aligned with the orbital normal and remains so, the inertia tensor is diagonal in B, and the body rotates only about that axis. Let theta_B denote the physical (active) rotation of the body axes relative to I, and theta_O = n t the corresponding orbital-frame rotation about +z_I. Define the relative attitude and rate by

    delta = theta_B - theta_O
    delta_dot = omega_B,z - n.

Positive delta means the body x-axis leads the outward radial direction in the direction of orbital motion. With the passive matrix R_BI and this planar geometry,

    r_hat_B = [cos(delta), -sin(delta), 0]^T
    tau_gg,B,z = -(3/2) n^2 (I_y - I_x) sin(2 delta).

The gyroscopic cross term vanishes because the body rate is along a principal axis. Since n is constant, the exact reduced equation is

    I_z delta_ddot = -(3/2) n^2 (I_y - I_x) sin(2 delta).

If I_y > I_x, delta = 0 is a stable equilibrium against planar perturbations. With initial relative rate zero and an initial displacement smaller than pi/2 in magnitude, the ideal conservative system librates about that equilibrium. This planar stability statement is not a general three-axis stability result. Synchronous inertial rotation at rate n with delta = 0 makes both the torque and relative rate zero.

Linearizing sin(2 delta) ≈ 2 delta near zero gives

    delta_ddot + omega_lib^2 delta = 0
    omega_lib = n sqrt(3 (I_y - I_x) / I_z)
    T_lib,linear = 2 pi / omega_lib.

The factor of two in the sine makes the nonlinear equation exactly a pendulum equation in phi = 2 delta. For release from rest at delta_0, with |delta_0| < pi/2, the nonlinear period is

    k = sin(|delta_0|)
    K(k) = integral from 0 to pi/2 of [1 - k^2 sin^2(u)]^(-1/2) du
    T_lib = 4 K(k) / omega_lib.

Here K is the complete elliptic integral of the first kind with modulus k (some libraries instead use the parameter m = k^2). The conserved effective libration energy follows by multiplying the reduced equation by delta_dot:

    E_lib = (1/2) I_z delta_dot^2 + (3/2) n^2 (I_y - I_x) sin^2(delta).

At release from rest, the initial energy is entirely effective potential energy; at delta = 0 the effective potential vanishes and the peak relative rate is omega_lib sin(|delta_0|). E_lib is expressed in joules. It is the conserved quantity for this reduced rotating-frame problem, not the spacecraft's inertial rotational kinetic energy, which is generally nonconserved under an applied torque.

The example uses I_B = diag(2, 3, 4) kg m^2, r = 7e6 m, mu = 3.986e14 m^3/s^2, delta_0 = 20 degrees (converted to radians internally), and delta_dot(0) = 0. The initial quaternion is constructed with a negative axis angle because q_BI is passive. The initial inertial body rate is [0, 0, n]^T. The analytical values are

    n ≈ 1.078007e-3 rad/s
    T_orbit ≈ 5828.52 s
    T_lib,linear / T_orbit ≈ 1.1547
    T_lib / T_orbit ≈ 1.1909
    peak |delta_dot| ≈ 3.1930e-4 rad/s
    tau_gg,B,z(0) ≈ -1.1205e-6 N m
    E_lib(0) ≈ 2.0391e-7 J.

Three orbital periods are simulated with 2,000 RK4 steps per orbit, dt ≈ 2.91426 s, and 6,001 CSV samples including the initial state. The tracked figure shows librations with approximately the predicted amplitude, period and rate. The Python diagnostic reports

    max_t |E_lib(t) - E_lib(0)| / E_lib(0) = 1.037e-12

in the reported local run. This is a dimensionless conservation residual for this scenario, not a universal numerical error guarantee.

For the planar geometry only, the analysis obtains theta_B by unwrapping -2 atan2(q3, q0), then subtracts n t to compute delta. In general three-dimensional motion, that formula is not a relative attitude angle; use R_BO = R_BI R_OI^T (or the corresponding quaternion composition), together with the appropriate relative angular-rate transformation. The gravity-gradient torque plotted by the script is reconstructed from the reduced analytic expression, not exported as a separate C++ telemetry channel.

See the [README](VALIDATION.md#gravity-gradient-attitude-libration) for the validation figure and reproduction instructions.

## Magnetic environment

### Centered magnetic dipole

The idealized external magnetic field is generated by a source dipole m_E,I at the center of the gravitating body, with a constant direction and magnitude in inertial coordinates. It is not tied to an Earth-fixed rotating frame and has no higher-order geomagnetic harmonics or secular variation. The example uses illustrative Earth-like values, not an epoch-specific magnetic field reference.

For r > 0, outside the ideal point source, let

    r = ||r_I||                         [m]
    r_hat_I = r_I / r
    m_E,I                              source dipole moment [A m^2]
    C_m = mu_0/(4 pi) ≈ 1e-7           [T m/A]

The magnetic field can be obtained from the scalar potential Phi_B = C_m (m_E,I · r_I)/r^3, with B_I = -grad(Phi_B):

    B_I(r_I) = (C_m/r^3) [3 (m_E,I · r_hat_I) r_hat_I - m_E,I]   [T].

Here mu_0 is the vacuum permeability, unrelated to the gravitational parameter mu. The implementation uses 1.0e-7 as an approximate SI value of C_m. The formula is singular at the origin.

The analytical direction and scaling checks are

    B_I on dipole axis = 2 C_m m_E,I/r^3
    B_I in dipole equatorial plane = -C_m m_E,I/r^3
    B_I(k r_I) = B_I(r_I)/k^3, k > 0
    B_I(-r_I) = B_I(r_I)
    B_I(r_I, a m_E,I) = a B_I(r_I, m_E,I).

For a source dipole (0, 0, 8) A m^2 and radius 2 m, the field is (0, 0, 2e-7) T on the axis and (0, 0, -1e-7) T in the equatorial plane. The general benchmark r_I = (3, 4, 0) m and m_E,I = (5, 5, 5) A m^2 gives B_I = (6.08e-9, 9.44e-9, -4e-9) T.

`dipoleMagneticField(r_I, dipole_I)` requires finite position and dipole components and a finite, strictly positive stable radius norm; invalid inputs raise `std::invalid_argument`. An exactly zero source dipole returns zero for a valid position even if the radius is extremely small. The inverse-cube factor is evaluated using sequential divisions; a non-finite computed field raises `std::overflow_error`. Extreme finite inputs can still cause intermediate overflow, underflow or loss of accuracy, and the model is not physically valid inside Earth's actual source region.

### Magnetic torque

The source dipole moment m_E,I is distinct from the spacecraft's magnetic dipole moment m_B, which may be a residual magnetic moment or a commanded actuator moment. The environment returns the magnetic field in I. Use the passive attitude to re-express it in B:

    B_B = R_BI B_I
    tau_mag,B = m_B × B_B.

Both cross-product arguments must have body-frame components. The moment has units A m^2, the field tesla, and their product gives N m. The cross-product order is significant. The magnetic torque is perpendicular to both moment and field, has magnitude ||m_B|| ||B_B|| |sin(angle(m_B, B_B))| and is zero when either vector vanishes or the vectors are parallel/antiparallel. It is bilinear in the two input vectors. No torque component can be generated along the instantaneous magnetic field by a magnetic dipole.

For m_B = (1, 2, 3) A m^2 and B_B = (4, 5, 6) × 10^-5 T, the torque is (-3, 6, -3) × 10^-5 N m.

`magneticTorque(dipole_B, B_B)` accepts finite inputs including zero vectors; non-finite inputs raise `std::invalid_argument`, and a non-finite cross product raises `std::overflow_error`. Accuracy for extreme inputs is not guaranteed. The current environmental example models a fixed body residual dipole; actuator commands and constraints are later work.

### Composition and three-dimensional orbital-frame diagnostics

In the combined example, the torque callback evaluates the two environmental disturbances at each integrator evaluation time and normalized stage attitude:

    r_I = orbit.stateAt(t_stage).r_I
    r_B = R_BI r_I
    B_I = dipoleMagneticField(r_I, m_E,I)
    B_B = R_BI B_I
    tau_env,B = gravityGradientTorque(I_B, r_B, mu)
              + magneticTorque(m_B, B_B).

Torques sum as vectors in the same frame, not as magnitudes. Their individual contributions depend on the evolving attitude; the combined trajectory is not a linear superposition of individually propagated trajectories.

For general three-dimensional attitude motion relative to O,

    R_BO = R_BI R_OI^T
    alpha = acos(clip((trace(R_BO) - 1)/2, -1, 1))

is the unsigned principal rotation-angle misalignment between B and O, in [0, pi]. It is not a signed yaw angle. Clipping limits small floating-point excursions beyond the arccos domain; this diagnostic alone does not validate that its input is in SO(3).

The body angular velocity relative to O, written in B, obeys

    omega_B/O^B = omega_B - R_BI omega_O/I^I.

For the prescribed prograde circular xy-plane orbit, omega_O/I^I = [0, 0, n]^T at all times. Hence

    omega_B/O^B = omega_B - n R_BI [0, 0, 1]^T.

For a general orbital frame, its angular velocity must be obtained consistently with its actual time-dependent motion; the simple constant-rate subtraction is specific to the prescribed circular orbit.

The inertial rotational energy satisfies the rigid-body power balance

    E_rot = 0.5 omega_B^T I_B omega_B
    dE_rot/dt = omega_B · tau_env,B.

The post-processing script reconstructs torques at the exported sample times (not the internal RK4 stage times), then approximates work using the cumulative trapezoidal sum

    W_j = sum_{i=0}^{j-1} 0.5 (P_i + P_(i+1)) (t_(i+1) - t_i)

with W_0 = 0. It measures max_j |E_rot,j - E_rot,0 - W_j| / E_rot,0. This dimensionless diagnostic requires nonzero initial energy and includes both numerical propagation and quadrature error. It is not the conserved effective planar libration energy and is not an independent log of the torque used at the RK4 stages.

### Coupled environment benchmark

The example uses the same circular orbit and diagonal inertia as the gravity-gradient experiment (r = 7e6 m, mu = 3.986e14 m^3/s^2, I_B = diag(2, 3, 4) kg m^2, initial +20° relative yaw and relative rate zero), together with

    m_E,I = 8e22 [sin(15 deg), 0, -cos(15 deg)]^T A m^2
    m_B = [0.05, 0, 0]^T A m^2.

Angles are converted to radians in the implementation. Both the source and spacecraft dipole values are illustrative. Integrating three orbital periods with RK4 uses 6,000 steps, approximately 2.91426 s per step, and 6,001 samples.

The reported initial combined torque reconstructed independently in Python from the initial state is (0, -1.12644411e-6, -1.32693811e-6) N m, in agreement with the C++ printout to its displayed precision. The observed maximum relative work-energy residual is 8.346728564028916e-7 (dimensionless). The nonzero transverse torque excites three-dimensional attitude dynamics; the plotted misalignment varies roughly from 4 to 35 degrees over this scenario. These benchmark results are not general accuracy or stability guarantees.

Zero spacecraft dipole recovers gravity-gradient motion, spherical inertia eliminates the gravity-gradient torque and recovers magnetic-only motion, and step refinement improves the integrated solution against a finer numerical reference; all three cases are covered by the combined integration tests.

See the [validation report](VALIDATION.md#coupled-environmental-perturbations) for the plot and reproduction instructions.

## Sensor models and sampling

The sensor module (`sac::sensors`) separates ideal measurement geometry, stochastic error models and the assembled measurement suite. Sensors observe the propagated truth attitude/rate and the environment; sensor noise or bias never modifies the rigid-body dynamics or the environmental torques.

### Frames, ideal measurements and units

Use the same passive attitude q_BI and DCM R_BI as the dynamics. Let omega_B be the angular velocity of B relative to the inertial frame I expressed in B, B_I the local inertial magnetic field, and sun_I the nonzero vector from the spacecraft toward the Sun expressed in I (not the incident light propagation direction).

    omega_ideal,B = omega_B
    B_ideal,B = R_BI B_I
    s_ideal,B = R_BI (sun_I / ||sun_I||).

The output of the Sun sensor is a direction, rather than a position, distance or irradiance. Positive rescaling of sun_I leaves the ideal observation unchanged. Both q_BI and -q_BI give the same physical vector measurements. Gyroscope output is inertial-relative body rate, not the angular velocity relative to RTN.

| Signal or parameter | Internal units |
|---|---|
| Gyro rate, bias and white-noise σ | rad/s |
| Magnetometer field, bias and white-noise σ | T |
| Sun direction and pre-normalization Cartesian noise σ | Dimensionless |
| Gyro bias random-walk σ | (rad/s)/√s |
| Magnetometer bias random-walk σ | T/√s |
| Time and sampling interval | s |

The baseline assumes the sensor axes coincide with B. The deterministic functions `gyroscopeMeasurement(omega_B, bias_B)` and `magnetometerMeasurement(B_I, q_BI, bias_B)` add their respective body-frame biases once. Their bias arguments default to zero. `sunSensorMeasurement(sun_I, q_BI)` computes a normalized ideal direction without a bias. Input components are checked for finiteness; the attitude conversion requires a unit quaternion under the existing tolerance policy. An invalid or zero Sun direction, or a non-finite stable norm, raises `std::invalid_argument`. Non-finite computed gyro and magnetometer outputs raise `std::overflow_error`.

### Gaussian measurement noise

For a per-axis standard-deviation vector sigma of finite, non-negative components, `sampleGaussianNoise(sigma, rng)` generates

    eta = diag(sigma) z, z ~ N(0, Id_3)
    E[eta] = 0
    Cov(eta) = diag(sigma_x^2, sigma_y^2, sigma_z^2).

The axes and successive draws are modeled as independent. sigma is a standard deviation **per measurement sample**, in the corresponding signal's units, not a noise density per √Hz and not a bias random-walk coefficient. The supplied `std::mt19937&` is advanced only for axes with nonzero sigma. An all-zero sigma gives exactly zero without advancing the generator. The function validates sigma before sampling and throws on non-finite output; an overflow after drawing can advance the standalone generator.

A standard normal distribution is constructed per call and used in axis order X, Y, Z. A fixed seed and identical sequence of calls reproduce samples in the same C++ standard library environment; the standard does not specify an identical normal-distribution sampling algorithm across different implementations.

### Bias random walk

For current bias b at the previously sampled time and elapsed interval dt ≥ 0,

    b_next = b + eta_RW
    eta_RW = sqrt(dt) diag(sigma_RW) z
    Cov(eta_RW) = dt diag(sigma_RW^2).

Equivalently, the random-walk variance grows linearly with elapsed time, not quadratically. sigma_RW has the bias units per √s; it is distinct from the discrete measurement noise sigma. Bias is persistent and is updated only once per measurement epoch. With zero dt or all-zero sigma_RW, the bias remains unchanged and the RNG does not advance. `propagateBiasRandomWalk(bias, sigmaRW, dt, rng)` checks bias, sigmaRW and dt before handling zero dt, then checks the scaled sigma and output for overflow. A late overflow can advance the standalone RNG.

### Integrated sensor suite

`SensorSuiteConfig` stores the three measurement-noise vectors and the gyro/magnetometer random-walk coefficients. All sigma vectors default to zero. `SensorSuiteState` contains the two persistent body-frame biases, initially zero unless supplied by the caller. `SensorMeasurements` contains only the three measured vectors.

At time t_k with dt = t_k - t_(k-1), propagate the gyro and magnetometer biases to the current measurement epoch, then sample the measurement errors:

    omega_measured,B = omega_B + b_g,k + eta_g,k
    B_measured,B = R_BI B_I + b_m,k + eta_m,k
    u_s = s_ideal,B + eta_s,k
    s_measured,B = u_s / ||u_s||.

The Sun noise is a Cartesian perturbation before normalization, not a direct independent angular noise model. For small isotropic sigma_s, the angular RMS is approximately sqrt(2) sigma_s rad: the two components in the plane perpendicular to the Sun direction perturb the direction to first order. An exactly zero perturbed vector has no direction and raises `std::domain_error`; non-finite vectors/norms/results raise `std::overflow_error`.

In `sampleSensorSuite(..., config, state, dt, rng)`, configuration and truth are read-only, while the caller supplies mutable state and generator by reference. The random-use order is gyro-bias increment, magnetometer-bias increment, gyro measurement noise, magnetometer measurement noise, Sun measurement noise. The implementation computes everything using working copies of the state and RNG and commits both copies only after all measurements are valid. If any operation throws, both caller-owned objects remain unchanged. This deliberately trades a generator copy per sample for transactional behavior.

The first measurement uses dt = 0, so the initial biases do not drift but configured measurement noise may still be drawn. With default state and default config, gyro and magnetic measurements are ideal and the Sun direction is unit normalized; no random draws occur.

### PATATA-2 measurement timeline and CSVs

The example runs the unchanged M8 RK4 truth simulation for three prescribed circular orbital periods and samples the suite at each stored state. Sampling is performed after truth propagation, not within a torque callback or at internal RK4 stages. For the current 2,000 steps per orbit, each instrument shares the same ~2.91426 s interval; sensor schedules are not modeled independently. The initial state and all 6,000 propagated states produce 6,001 measurement records. The inertial solar direction is fixed to +X_I and always accessible; eclipse, Sun motion, field of view and occlusion are not modeled.

The truth CSV (`patata2_truth.csv`) retains the existing eight-column schema. The sensor CSV (`patata2_sensors.csv`) has the following ordered columns (each vector group contains _x, _y, _z):

| Field/group | Interpretation |
|---|---|
| `time_s` | Common measurement epoch in seconds |
| `gyro_measured_B_*` | Gyro measurement in B, rad/s |
| `mag_measured_B_*` | Magnetic field measurement in B, T |
| `sun_measured_B_*` | Unit measured solar direction in B |
| `B_I_*` | Model-derived inertial magnetic reference, T |
| `sun_I_*` | Model-derived inertial Sun reference |
| `gyro_bias_true_B_*` | True simulated gyro bias in B, rad/s (diagnostic only) |
| `mag_bias_true_B_*` | True simulated magnetometer bias in B, T (diagnostic only) |

Both files have matched times; measurements and references may feed future attitude determination, while true attitude, rate and biases are available only for validation. Model parameters are illustrative, not hardware calibration. The current baseline omits scale-factor and alignment errors, quantization, saturation, temperature effects, real geomagnetic/solar ephemerides, independent instrument sampling rates and sensor failures. See [sensor characterization](VALIDATION.md#patata-2-sensor-characterization) for the scenario settings and reported statistics.

## Viewer rendering and telemetry conventions

The Svelte/Three.js viewer reads the existing C++ trajectory CSV. Interpolation is for display only: it uses SLERP for the sampled attitude and component-wise linear interpolation for angular velocity, with the selected simulation time in seconds. The viewer assumes valid unit quaternions and does not integrate the rotational equations of motion.

### Rendering attitude and orbital reference frame

The CSV attitude q_BI is a passive Hamilton quaternion in scalar-first component order. Three.js needs an active body-to-world rotation (world coordinates coincide with I) in vector-first component order:

    q_IB = conjugate(q_BI)
    Three.js quaternion = [-q1, -q2, -q3, q0].

The telemetry panel reconstructs the scalar-first q_BI by conjugating the displayed q_IB and reordering the components. The individual quaternion components are sign-dependent; q and -q describe the same physical attitude.

For the two current orbital scenarios, the viewer reconstructs the prescribed prograde xy-plane circular orbit using r = 7.0e6 m and n = 0.001078007015452326 rad/s:

    theta = n t
    r_I(t) = r [cos(theta), sin(theta), 0]^T
    R_IO(t) = R_OI(t)^T = R_z(theta).

The displayed O axes are the columns of R_IO: R radially outward, T along the prograde velocity and N along +Z_I. The B axes follow the independent spacecraft attitude q_IB; they are not parented to the rotating RTN frame. The follow camera rotates its offset with O, not B.

The Earth and orbit use 1 scene unit = 1,000 km and an illustrative spherical Earth radius of 6,371 km. The model of PATATA-1 is intentionally exaggerated (group scale 0.12 in orbital scenes, 1 in attitude-only scenes) and is not a geometric or mass model of I_B. The Earth/cloud maps, atmospheric rim and lighting are illustrative, do not define the inertial-to-Earth-fixed transform, and do not modify the environment or magnetic-field equations.

### Telemetry diagnostics

In addition to q_BI and the body-rate components, the viewer reports ||omega_B||. The orbital diagnostics are only computed for the orbital scenarios. Let q_IO be the unit active rotation from O to I, generated by a rotation of theta = n t about +Z_I; in Three.js component order q_IO = [0, 0, sin(theta/2), cos(theta/2)].

For unit quaternions the unsigned principal relative rotation angle is

    alpha = 2 acos(clamp(|q_IB · q_IO|, 0, 1))   [rad].

This is the same physical misalignment as the trace formula for R_BO above. The absolute dot product handles the quaternion double cover, and alpha is in [0, pi]. It is not a signed yaw coordinate.

The relative angular velocity is

    omega_B/O^B = omega_B - R_BI [0, 0, n]^T   [rad/s].

The viewer applies the inverse of the active rendering quaternion q_IB to the orbital angular-velocity vector. Subtracting in B is essential; simply subtracting n from the body Z component is valid only in the special aligned planar case.

The telemetry API retains SI time, rates and angles internally. The UI displays km, minutes, elapsed orbital revolutions t / T (T = 2 pi/n), mrad/s and degrees. Orbital parameters currently duplicate the two C++ example constants; they are not read from a general orbit metadata format. The telemetry is computed from interpolated simulator truth, not from a gyroscope, magnetometer, attitude estimator or flight hardware. The standard trajectory CSV does not include environmental field or torque channels. Milestone 9 exports a separate PATATA-2 sensor/reference CSV for offline Python analysis; the viewer does not read it.

Eight telemetry tests exercise the analytical initial +20-degree misalignment and zero relative angular rate, synchronous alignment at quarter orbit, a tilted-body angular-rate transformation, principal angle and sign equivalence, non-orbital behavior, sample immutability and compatibility with interpolation. See [viewer validation](../viewer/README.md#validation).
