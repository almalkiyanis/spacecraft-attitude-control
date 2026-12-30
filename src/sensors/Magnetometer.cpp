#include "sac/sensors/Magnetometer.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace sac::sensors {
    Eigen::Vector3d magnetometerMeasurement(
        const Eigen::Vector3d& B_I,
        const sac::attitude::Quaternion& q_BI,
        const Eigen::Vector3d& bias_B
    ) {
        // B_I must contain finite components
        if (!B_I.allFinite()) {
            throw std::invalid_argument(
                "magnetometerMeasurement: B_I must contain finite components."
            );
        }

        // bias_B must contain finite components
        if (!bias_B.allFinite()) {
            throw std::invalid_argument(
                "magnetometerMeasurement: bias_B must contain finite components."
            );
        }

        const Eigen::Matrix3d R_BI = q_BI.toRotationMatrix();

        const Eigen::Vector3d measure = R_BI * B_I + bias_B;

        // measure must contain finite components
        if (!measure.allFinite()) {
            throw std::overflow_error(
                "magnetometerMeasurement: non-finite measures."
            );
        }

        return measure;
    }
} // namespace sac::sensors