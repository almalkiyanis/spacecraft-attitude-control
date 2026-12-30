#pragma once

#include "sac/attitude/Quaternion.hpp"
#include <Eigen/Dense>

namespace sac::sensors {
    Eigen::Vector3d magnetometerMeasurement(
        const Eigen::Vector3d& B_I,
        const sac::attitude::Quaternion& q_BI,
        const Eigen::Vector3d& bias_B = Eigen::Vector3d::Zero()
    );
} // namespace sac::sensors