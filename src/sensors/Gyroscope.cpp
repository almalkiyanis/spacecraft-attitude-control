#include "sac/sensors/Gyroscope.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace sac::sensors {
    Eigen::Vector3d gyroscopeMeasurement(
        const Eigen::Vector3d& omega_B,
        const Eigen::Vector3d& bias_B
    ) {
        // omega_B must contain finite components
        if (!omega_B.allFinite()) {
            throw std::invalid_argument(
                "gyroscopeMeasurement: omega_B must contain finite components."
            );
        }

        // bias_B must contain finite components
        if (!bias_B.allFinite()) {
            throw std::invalid_argument(
                "gyroscopeMeasurement: bias_B must contain finite components."
            );
        }

        const Eigen::Vector3d measure = omega_B + bias_B;

        // measure must contain finite components
        if (!measure.allFinite()) {
            throw std::overflow_error(
                "gyroscopeMeasurement: non-finite measures."
            );
        }

        return measure;
    }
} // namespace sac::sensors