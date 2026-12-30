#pragma once

#include <Eigen/Core>

namespace sac::environment{

Eigen::Vector3d magneticTorque(
    const Eigen::Vector3d& dipole_B,
    const Eigen::Vector3d& B_B
);

} // namespace sac::environment