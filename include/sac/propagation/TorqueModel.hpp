#pragma once

#include "sac/dynamics/RigidBody.hpp"

#include <Eigen/Core>
#include <functional>

namespace sac::propagation {

// Torque model evaluated at a given time and rigid-body state.
using TorqueModel = std::function<
    Eigen::Vector3d(double, const sac::dynamics::RigidBodyState&)
>;

} // namespace sac::propagation