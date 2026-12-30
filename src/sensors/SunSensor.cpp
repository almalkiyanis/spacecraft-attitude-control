#include "sac/sensors/SunSensor.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace sac::sensors {
    Eigen::Vector3d sunSensorMeasurement(
        const Eigen::Vector3d& sun_I,
        const sac::attitude::Quaternion& q_BI
    ) {
        // sun_I must contain finite components
        if (!sun_I.allFinite()) {
            throw std::invalid_argument(
                "sunSensorMeasurement: sun_I must contain finite components."
            );
        }

        const double sun_norm = sun_I.stableNorm();

        if (!std::isfinite(sun_norm) || sun_norm <= 0.0) {
            throw std::invalid_argument(
                "sunSensorMeasurement: sun_I's norm must be finite and strictly greater than zero. "
            );
        }

        const Eigen::Vector3d sun_hat_I = sun_I / sun_norm;

        const Eigen::Matrix3d R_BI = q_BI.toRotationMatrix();

        return Eigen::Vector3d(R_BI * sun_hat_I);
    }
} // namespace sac::sensors