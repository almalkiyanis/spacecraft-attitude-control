#pragma once

#include <Eigen/Dense>
#include <random>

namespace sac::sensors {
    Eigen::Vector3d sampleGaussianNoise(
        const Eigen::Vector3d& sigma,
        std::mt19937& rng
    );
} // namespace sac::sensors