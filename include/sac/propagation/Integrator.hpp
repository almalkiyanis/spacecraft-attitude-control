#pragma once

#include "sac/dynamics/RigidBody.hpp"
#include "sac/propagation/TorqueModel.hpp"

namespace sac::propagation {

// --- Explicit Euler integration --------------------------------------------

// Advances the coupled rigid-body state by one time step
// using explicit Euler integration.
// Renormalizes the propagated attitude quaternion.
sac::dynamics::RigidBodyState eulerStep(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    double dt
);

// Euler integration with a time- and state-dependent torque model.
sac::dynamics::RigidBodyState eulerStep(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const TorqueModel& torque_model,
    double time,
    double dt
);

// --- Fourth-order Runge-Kutta integration -----------------------------------

// Advances the coupled rigid-body state by one time step
// using fourth-order Runge-Kutta integration.
sac::dynamics::RigidBodyState rk4Step(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    double dt
);

// RK4 integration with a time- and state-dependent torque model.
sac::dynamics::RigidBodyState rk4Step(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const TorqueModel& torque_model,
    double time,
    double dt
);





} // namespace sac::propagation