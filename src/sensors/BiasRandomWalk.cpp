#include "sac/sensors/BiasRandomWalk.hpp"
#include "sac/sensors/GaussianNoise.hpp"

#include <Eigen/Dense>
#include <random>
#include <cmath>
#include <stdexcept>

using sac::sensors::sampleGaussianNoise;

namespace sac::sensors {
    Eigen::Vector3d propagateBiasRandomWalk(
        const Eigen::Vector3d& bias,
        const Eigen::Vector3d& sigmaRW,
        double dt,
        std::mt19937& rng
    ) {
        // Bias must have finite components
        if(!bias.allFinite()) {
            throw std::invalid_argument(
                "propagateBiasRandomWalk: bias must be finite."
            );
        } 
        // Sigma must have finite non-negative components
        if(!sigmaRW.allFinite() || (sigmaRW.array() < 0.0).any()) {
            throw std::invalid_argument(
                "propagateBiasRandomWalk: sigmaRW must be finite and non-negative."
            );
        }
        // dt must be finite non-negative.
        if(!std::isfinite(dt)|| dt < 0.0) {
            throw std::invalid_argument(
                "propagateBiasRandomWalk: dt must be finite and non-negative."
            );
        }
        
        if(dt == 0.0) {
            return bias;
        }

        const Eigen::Vector3d sigmaStep = sigmaRW * std::sqrt(dt);

        // sigmaStep must contain finite components.
        if(!sigmaStep.allFinite()) {
            throw std::overflow_error(
                "propagateBiasRandomWalk: sigmaStep must be finite."
            );
        }

        const Eigen::Vector3d increment =
            sampleGaussianNoise(sigmaStep, rng);
        
        const Eigen::Vector3d biasRW = bias + increment;

        // biasRW must contain finite components.
        if(!biasRW.allFinite()) {
            throw std::overflow_error(
                "propagateBiasRandomWalk: biasRW must be finite."
            );
        }

        return biasRW;

    }
} // namespace sac::sensors