#pragma once

#include "sac/dynamics/RigidBody.hpp"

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

} // namespace sac::propagation