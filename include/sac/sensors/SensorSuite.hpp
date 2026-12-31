#pragma once

#include "sac/attitude/Quaternion.hpp"
#include <Eigen/Dense>
#include <random>

namespace sac::sensors {

    struct SensorSuiteConfig {
        Eigen::Vector3d gyroNoiseSigma_B = Eigen::Vector3d::Zero();
        Eigen::Vector3d magNoiseSigma_B = Eigen::Vector3d::Zero();
        Eigen::Vector3d sunNoiseSigma_B = Eigen::Vector3d::Zero();

        Eigen::Vector3d gyroBiasRWSigma_B = Eigen::Vector3d::Zero();
        Eigen::Vector3d magBiasRWSigma_B = Eigen::Vector3d::Zero();
    };

    struct SensorSuiteState {
        Eigen::Vector3d gyroBias_B = Eigen::Vector3d::Zero();
        Eigen::Vector3d magBias_B = Eigen::Vector3d::Zero();
    };

    struct SensorMeasurements {
        Eigen::Vector3d omegaMeasured_B;
        Eigen::Vector3d magneticMeasured_B;
        Eigen::Vector3d sunMeasured_B;
    };

    SensorMeasurements sampleSensorSuite(
        const Eigen::Vector3d& omega_B,
        const sac::attitude::Quaternion& q_BI,
        const Eigen::Vector3d& B_I,
        const Eigen::Vector3d& sun_I,
        const SensorSuiteConfig& config,
        SensorSuiteState& state,
        double dt,
        std::mt19937& rng
    );


} // namespace sac::sensors