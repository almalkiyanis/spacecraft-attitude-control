#pragma once

#include <Eigen/Dense>


#include "sac/environment/CircularOrbit.hpp"

namespace sac::environment {
    Eigen::Matrix3d rtnRotationMatrix(const OrbitalState& state);


} // namespace sac::environment
