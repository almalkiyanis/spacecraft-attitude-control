#pragma once

#include <Eigen/Dense>

namespace sac::sensors {
    Eigen::Vector3d gyroscopeMeasurement(
        const Eigen::Vector3d& omega_B,
        const Eigen::Vector3d& bias_B = Eigen::Vector3d::Zero()
    );
} // namespace sac::sensors