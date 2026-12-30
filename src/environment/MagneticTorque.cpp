#include "sac/environment/MagneticTorque.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace sac::environment{

Eigen::Vector3d magneticTorque(
    const Eigen::Vector3d& dipole_B,
    const Eigen::Vector3d& B_B
) {
    // Validate dipole_B components are all finite.
    if(!dipole_B.allFinite()) {
        throw std::invalid_argument(
            "magneticTorque: dipole components must be finite."    
        );
    }
    // Validate B_B components are all finite.
    if(!B_B.allFinite()) {
        throw std::invalid_argument(
            "magneticTorque: field components must be finite."    
        );
    }

    const Eigen::Vector3d torque_B = dipole_B.cross(B_B);

    if (!torque_B.allFinite()) {
        throw std::overflow_error(
            "magneticTorque: Non-finite torque."
        );
    }
    
    return torque_B;
}

} // namespace sac::environment