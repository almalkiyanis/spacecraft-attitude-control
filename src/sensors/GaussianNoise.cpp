#include "sac/sensors/GaussianNoise.hpp"

#include <Eigen/Dense>
#include <random>
#include <cmath>
#include <stdexcept>

namespace sac::sensors {
    Eigen::Vector3d sampleGaussianNoise(
        const Eigen::Vector3d& sigma,
        std::mt19937& rng
    ) {
        // Sigma must have finite non-negative components
        if(!sigma.allFinite() || (sigma.array() < 0.0).any()) {
            throw std::invalid_argument(
                "sampleGaussianNoise: sigma must be finite and non-negative."
            );
        }

        std::normal_distribution<double> normal(0.0, 1.0);
        Eigen::Vector3d eta(0.0, 0.0, 0.0);

        for (int i = 0 ; i < 3 ; i++) {
            if(sigma(i) == 0.0) {
                continue;
            } else {
                eta(i) = sigma(i) * normal(rng);
            }
        }

        // Eta must contain finite components.
        if(!eta.allFinite()) {
            throw std::overflow_error(
                "sampleGaussianNoise: eta must be finite."
            );
        }

        return eta;
    }
} // namespace sac::sensors