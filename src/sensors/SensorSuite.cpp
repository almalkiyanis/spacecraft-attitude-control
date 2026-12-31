#include "sac/sensors/SensorSuite.hpp"
#include "sac/sensors/Gyroscope.hpp"
#include "sac/sensors/Magnetometer.hpp"
#include "sac/sensors/SunSensor.hpp"
#include "sac/sensors/GaussianNoise.hpp"
#include "sac/sensors/BiasRandomWalk.hpp"

#include <cmath>
#include <random>
#include <stdexcept>

namespace sac::sensors {
    SensorMeasurements sampleSensorSuite(
    const Eigen::Vector3d& omega_B,
    const sac::attitude::Quaternion& q_BI,
    const Eigen::Vector3d& B_I,
    const Eigen::Vector3d& sun_I,
    const SensorSuiteConfig& config,
    SensorSuiteState& state,
    double dt,
    std::mt19937& rng
) {
    // 1. Create work copies.
    SensorSuiteState nextState = state;
    std::mt19937 nextRng = rng;

    // 2. Propagate biases.
    nextState.gyroBias_B = propagateBiasRandomWalk(
        nextState.gyroBias_B,
        config.gyroBiasRWSigma_B,
        dt,
        nextRng
    );

    nextState.magBias_B = propagateBiasRandomWalk(
        nextState.magBias_B,
        config.magBiasRWSigma_B,
        dt,
        nextRng
    );

    // 3. Obtain measurements before noise.
    SensorMeasurements measurements;
    measurements.omegaMeasured_B = gyroscopeMeasurement(omega_B, nextState.gyroBias_B);
    measurements.magneticMeasured_B = magnetometerMeasurement(B_I, q_BI, nextState.magBias_B);
    measurements.sunMeasured_B = sunSensorMeasurement(sun_I, q_BI);

    // 4. Add instrument noise.
    const Eigen::Vector3d gyroGaussNoise = sampleGaussianNoise(config.gyroNoiseSigma_B, nextRng);
    const Eigen::Vector3d magGaussNoise = sampleGaussianNoise(config.magNoiseSigma_B, nextRng);
    const Eigen::Vector3d sunGaussNoise = sampleGaussianNoise(config.sunNoiseSigma_B, nextRng);

    measurements.omegaMeasured_B += gyroGaussNoise;
    measurements.magneticMeasured_B += magGaussNoise;

    const Eigen::Vector3d sunIntermediate =
        measurements.sunMeasured_B + sunGaussNoise;

    if(!sunIntermediate.allFinite()) {
        throw std::overflow_error(
            "sampleSensorSuite: measured sun_B must be finite."
        );
    }

    const double sunNorm = sunIntermediate.stableNorm();

    if(!std::isfinite(sunNorm)) {
        throw std::overflow_error(
            "sampleSensorSuite: measured sun_B norm must be finite."
        );
    }

    if(sunNorm == 0.0) {
        throw std::domain_error(
            "sampleSensorSuite: measured sun_B norm must be non-zero."
        );
    }

    measurements.sunMeasured_B = sunIntermediate / sunNorm;

    if (!measurements.omegaMeasured_B.allFinite() ||
        !measurements.magneticMeasured_B.allFinite() ||
        !measurements.sunMeasured_B.allFinite()) {

        throw std::overflow_error(
            "sampleSensorSuite: measurements must be finite."
        );
    }

    // 5. Confirm changes.
    state = nextState;
    rng = nextRng;

    return measurements;

}
} //namespace sac::sensors