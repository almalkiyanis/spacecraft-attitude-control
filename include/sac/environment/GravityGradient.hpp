#pragma once

#include <Eigen/Core>

namespace sac::environment {

// Compute gravity-gradient torque expressed in the body frame.
// inertia_B: inertia tensor about the center of mass [kg*m^2].
// r_B: central-body-to-spacecraft position expressed in B [m].
// mu: gravitational parameter [m^3/s^2].
// Returns torque [N*m].
Eigen::Vector3d gravityGradientTorque(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& r_B,
    double mu
);

} // namespace sac::environment