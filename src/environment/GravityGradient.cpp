#include "sac/environment/GravityGradient.hpp"
#include "sac/dynamics/RigidBody.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace sac::environment {
using sac::dynamics::isValidInertiaTensor;

Eigen::Vector3d gravityGradientTorque(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& r_B,
    double mu
) {
    // Validate inertia_B tensor.
    if(!isValidInertiaTensor(inertia_B)) {
        throw std::invalid_argument(
            "gravityGradientTorque: Invalid body-frame inertia tensor."
        );
    }

    // Validate mu.
    if(!std::isfinite(mu) || mu <= 0.0) {
        throw std::invalid_argument(
            "gravityGradientTorque: mu must be finite and strictly greater than zero. "
        );
    }

    // Validate r_B components are all finite.
    if(!r_B.allFinite()) {
        throw std::invalid_argument(
            "gravityGradientTorque: radius components must be finite."    
        );
    }

    // Validate r_B norm.
    const double r = r_B.stableNorm();
    if(!std::isfinite(r) || r <= 0.0) {
        throw std::invalid_argument(
            "gravityGradientTorque: r_B norm must be finite and strictly positive."
        );
    } 

    const double factor = 3.0 * (((mu / r) / r) / r);
    const Eigen::Vector3d r_hat_B = r_B / r;

    const Eigen::Vector3d torque_B =
        factor * r_hat_B.cross(inertia_B * r_hat_B);

    if (!torque_B.allFinite()) {
        throw std::overflow_error(
            "gravityGradientTorque: Non-finite torque."
        );
    }

    return torque_B;
}
   
} // namespace sac::environment