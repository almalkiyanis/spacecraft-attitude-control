#include "sac/environment/MagneticField.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace sac::environment{

Eigen::Vector3d dipoleMagneticField(
    const Eigen::Vector3d& r_I,
    const Eigen::Vector3d& dipole_I
) {
    // Validate r_I components are all finite.
    if(!r_I.allFinite()) {
        throw std::invalid_argument(
            "dipoleMagneticField: radius components must be finite."    
        );
    }
    // Validate dipole_I components are all finite.
    if(!dipole_I.allFinite()) {
        throw std::invalid_argument(
            "dipoleMagneticField: dipole components must be finite."    
        );
    }

    // Validate r_I norm.
    const double r = r_I.stableNorm();
    if(!std::isfinite(r) || r <= 0.0) {
        throw std::invalid_argument(
            "dipoleMagneticField: r_I norm must be finite and strictly positive."
        );
    }
    
    // Treat zero dipole case.
    if(dipole_I.isZero(0.0)) {
        return Eigen::Vector3d::Zero();
    }

    const double factor = 1.0e-7 / r / r / r;
    const Eigen::Vector3d r_hat_I = r_I / r;

    const Eigen::Vector3d B_I =
        Eigen::Vector3d(factor * (3.0 * dipole_I.dot(r_hat_I) * r_hat_I - dipole_I));

    if (!B_I.allFinite()) {
        throw std::overflow_error(
            "dipoleMagneticField: Non-finite magnetic field."
        );
    }

    return B_I;
}

} // namespace sac::environment