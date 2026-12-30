#pragma once

#include <Eigen/Core>

namespace sac::environment{

Eigen::Vector3d dipoleMagneticField(
    const Eigen::Vector3d& r_I,
    const Eigen::Vector3d& dipole_I
);

} // namespace sac::environment