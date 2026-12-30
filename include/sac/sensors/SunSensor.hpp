#pragma once

#include "sac/attitude/Quaternion.hpp"
#include <Eigen/Dense>

namespace sac::sensors {
    Eigen::Vector3d sunSensorMeasurement(
        const Eigen::Vector3d& sun_I,
        const sac::attitude::Quaternion& q_BI
    );
} // namespace sac::sensors