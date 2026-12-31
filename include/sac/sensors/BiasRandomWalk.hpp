#pragma once

#include <Eigen/Dense>
#include <random>

namespace sac::sensors {
    Eigen::Vector3d propagateBiasRandomWalk(
        const Eigen::Vector3d& bias,
        const Eigen::Vector3d& sigmaRW,
        double dt,
        std::mt19937& rng
    );
} // namespace sac::sensors