#include "sac/sensors/SensorSuite.hpp"
#include "sac/sensors/Gyroscope.hpp"
#include "sac/sensors/Magnetometer.hpp"
#include "sac/sensors/SunSensor.hpp"
#include "sac/sensors/GaussianNoise.hpp"
#include "sac/sensors/BiasRandomWalk.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>


namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

using sac::attitude::Quaternion;
using sac::sensors::sampleGaussianNoise;
using sac::sensors::propagateBiasRandomWalk;
using sac::sensors::SensorSuiteConfig;
using sac::sensors::SensorSuiteState;
using sac::sensors::SensorMeasurements;
using sac::sensors::sampleSensorSuite;

TEST(SensorSuite, ReturnsIdealMeasurementsWithDefaultConfiguration) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const SensorSuiteConfig config;
    SensorSuiteState state;

    const double dt = 2.0;

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const Eigen::Vector3d B_expected(-3e-5, -2e-5, 4e-5);
    const Eigen::Vector3d sun_expected(0.8, -0.6, 0.0);

    const SensorMeasurements measurements = sampleSensorSuite(
        omega_B, q_BI, B_I, sun_I, config, state, dt, rng
    );

    EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(omega_B, kTol));
    EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(B_expected, kTol));
    EXPECT_TRUE(measurements.sunMeasured_B.isApprox(sun_expected, kTol));

    EXPECT_TRUE(state.gyroBias_B.isZero(0.0));
    EXPECT_TRUE(state.magBias_B.isZero(0.0));

    EXPECT_EQ(rng, rngBefore);
}

TEST(SensorSuite, AppliesConstantBiasesWithoutRandomWalk) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const SensorSuiteConfig config;
    SensorSuiteState state;

    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    const double dt = 2.0;

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const Eigen::Vector3d gyroBiasBefore = Eigen::Vector3d(0.01, 0.02, -0.03);
    const Eigen::Vector3d magBiasBefore = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    const Eigen::Vector3d omega_expected(0.11, -0.18, 0.27);
    const Eigen::Vector3d B_expected(-2.9e-5, -2.2e-5, 4.3e-5);
    const Eigen::Vector3d sun_expected(0.8, -0.6, 0.0);

    for (int i = 0 ; i < 100 ; i++ ) {
        const SensorMeasurements measurements = sampleSensorSuite(
            omega_B, q_BI, B_I, sun_I, config, state, dt, rng
        );

        EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(omega_expected, kTol));
        EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(B_expected, kTol));
        EXPECT_TRUE(measurements.sunMeasured_B.isApprox(sun_expected, kTol));

        EXPECT_EQ(state.gyroBias_B, gyroBiasBefore);
        EXPECT_EQ(state.magBias_B, magBiasBefore);

        EXPECT_EQ(rng, rngBefore);
    }
}

TEST(SensorSuite, ReturnsNormalizedNoisySunDirection) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;
    config.sunNoiseSigma_B = Eigen::Vector3d(0.01, 0.02, 0.03);

    SensorSuiteState state;

    const double dt = 2.0;

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const Eigen::Vector3d sunIdeal_B(0.8, -0.6, 0.0);

    Eigen::Vector3d s_expected =
        sunIdeal_B +
        sampleGaussianNoise(config.sunNoiseSigma_B, rng1);

    s_expected.normalize();
    
    const double sunNorm = s_expected.stableNorm();

    s_expected = s_expected / sunNorm;

    const SensorMeasurements measurements = sampleSensorSuite(
        omega_B, q_BI, B_I, sun_I, config, state, dt, rng2
    );

    EXPECT_TRUE(measurements.sunMeasured_B.isApprox(s_expected, kTol));
    EXPECT_NEAR(measurements.sunMeasured_B.stableNorm(), 1.0, kTol);

    EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(omega_B, kTol));
    EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(q_BI.toRotationMatrix() * B_I, kTol));
    
    EXPECT_EQ(rng1, rng2);

}

TEST(SensorSuite, AddsIndependentNoiseToGyroscopeAndMagnetometer) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;
    config.gyroNoiseSigma_B = Eigen::Vector3d(0.001, 0.002, 0.003);
    config.magNoiseSigma_B = Eigen::Vector3d(1e-6, 2e-6, 3e-6);

    SensorSuiteState state;

    const double dt = 2.0;

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);


    const Eigen::Vector3d omega_expected = omega_B + sampleGaussianNoise(config.gyroNoiseSigma_B, rng1);

    const Eigen::Vector3d magIdeal_B = q_BI.toRotationMatrix() * B_I;

    Eigen::Vector3d B_expected =
        magIdeal_B +
        sampleGaussianNoise(config.magNoiseSigma_B, rng1);

    const SensorMeasurements measurements = sampleSensorSuite(
        omega_B, q_BI, B_I, sun_I, config, state, dt, rng2
    );
    
    EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(omega_expected, kTol));
    EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(B_expected, kTol));

    const Eigen::Vector3d sun_expected(0.8, -0.6, 0.0);

    EXPECT_TRUE(measurements.sunMeasured_B.isApprox(sun_expected, kTol));    
    EXPECT_EQ(rng1, rng2);
}

TEST(SensorSuite, ReproducesMeasurementSequenceWithSameSeed) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;

    config.gyroNoiseSigma_B = Eigen::Vector3d(0.001, 0.002, 0.003);
    config.magNoiseSigma_B = Eigen::Vector3d(1e-6, 2e-6, 3e-6);
    config.sunNoiseSigma_B = Eigen::Vector3d(0.01, 0.02, 0.03);

    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state1;
    SensorSuiteState state2;

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const double dt = 2.0;

    for (int i = 0 ; i < 100 ; i++) {
        const SensorMeasurements measurements1 = sampleSensorSuite(
            omega_B, q_BI, B_I, sun_I, config, state1, dt, rng1
        );
        const SensorMeasurements measurements2 = sampleSensorSuite(
            omega_B, q_BI, B_I, sun_I, config, state2, dt, rng2
        );
        EXPECT_EQ(measurements1.omegaMeasured_B,
                measurements2.omegaMeasured_B);

        EXPECT_EQ(measurements1.magneticMeasured_B,
                measurements2.magneticMeasured_B);

        EXPECT_EQ(measurements1.sunMeasured_B,
                measurements2.sunMeasured_B);

        EXPECT_EQ(state1.gyroBias_B, state2.gyroBias_B);
        EXPECT_EQ(state1.magBias_B, state2.magBias_B);

        EXPECT_EQ(rng1, rng2);
    }

}

TEST(SensorSuite, PropagatesBiasesAndUsesUpdatedValues) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;

    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const double dt = 2.0;

    const Eigen::Vector3d omega_bias = 
        propagateBiasRandomWalk(state.gyroBias_B, config.gyroBiasRWSigma_B, dt, rng1
    );

    const Eigen::Vector3d mag_bias = 
        propagateBiasRandomWalk(state.magBias_B, config.magBiasRWSigma_B, dt, rng1
    );

    const SensorMeasurements measurements = sampleSensorSuite(
        omega_B, q_BI, B_I, sun_I, config, state, dt, rng2
    );

    EXPECT_TRUE(state.gyroBias_B.isApprox(omega_bias, kTol));
    EXPECT_TRUE(state.magBias_B.isApprox(mag_bias, kTol));

    EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(omega_B + omega_bias, kTol));
    EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(q_BI.toRotationMatrix() * B_I + mag_bias, kTol));

    EXPECT_EQ(rng1, rng2);

}

TEST(SensorSuite, ZeroTimeStepPreservesBiasesButSamplesNoise) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;
    config.gyroNoiseSigma_B = Eigen::Vector3d(0.001, 0.002, 0.003);

    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const std::mt19937 rngBefore = rng1;

    const double dt = 0.0;

    const Eigen::Vector3d omega_bias = state.gyroBias_B;

    const Eigen::Vector3d mag_bias = state.magBias_B;

    const SensorMeasurements measurements = sampleSensorSuite(
        omega_B, q_BI, B_I, sun_I, config, state, dt, rng2
    );

    EXPECT_EQ(state.gyroBias_B, omega_bias);
    EXPECT_EQ(state.magBias_B, mag_bias);

    const Eigen::Vector3d omega_expected =
        omega_B + omega_bias +
        sampleGaussianNoise(config.gyroNoiseSigma_B, rng1);

    EXPECT_TRUE(
        measurements.omegaMeasured_B.isApprox(omega_expected, kTol)
    );

    EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(q_BI.toRotationMatrix() * B_I + mag_bias, kTol));

    EXPECT_NE(rng2, rngBefore);
    EXPECT_EQ(rng1, rng2);
}

TEST(SensorSuite, AccumulatesBiasAcrossSuccessiveSamples) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    SensorSuiteConfig config;

    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    SensorSuiteState expectedState = state;

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);
    const std::mt19937 rngBefore = rng2;

    const double dt = 2.0;

    for (int i = 0; i < 100; ++i) {
        expectedState.gyroBias_B = propagateBiasRandomWalk(
            expectedState.gyroBias_B,
            config.gyroBiasRWSigma_B,
            dt,
            rng1
        );
        expectedState.magBias_B = propagateBiasRandomWalk(
            expectedState.magBias_B,
            config.magBiasRWSigma_B,
            dt,
            rng1
        );

        const SensorMeasurements measurements = sampleSensorSuite(
            omega_B, q_BI, B_I, sun_I, config, state, dt, rng2
        );

        EXPECT_EQ(state.gyroBias_B, expectedState.gyroBias_B);
        EXPECT_EQ(state.magBias_B, expectedState.magBias_B);

        EXPECT_TRUE(measurements.omegaMeasured_B.isApprox(
            omega_B + expectedState.gyroBias_B,
            kTol
        ));
        EXPECT_TRUE(measurements.magneticMeasured_B.isApprox(
            q_BI.toRotationMatrix() * B_I + expectedState.magBias_B,
            kTol
        ));

        EXPECT_EQ(rng1, rng2);
    }
}

TEST(SensorSuite, RejectsInvalidTruthInputs) {
    const double nan = std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::Identity();

    SensorSuiteConfig config;
    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    const SensorSuiteState stateBefore = state;

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const double dt = 2.0;

    auto expectRejected = [&](const Eigen::Vector3d& omega,
                              const Quaternion& q,
                              const Eigen::Vector3d& B,
                              const Eigen::Vector3d& sun) {
        EXPECT_THROW(
            sampleSensorSuite(omega, q, B, sun, config, state, dt, rng),
            std::invalid_argument
        );

        EXPECT_EQ(state.gyroBias_B, stateBefore.gyroBias_B);
        EXPECT_EQ(state.magBias_B, stateBefore.magBias_B);
        EXPECT_EQ(rng, rngBefore);
    };

    expectRejected(
        Eigen::Vector3d(nan, 0.0, 0.0), q_BI, B_I, sun_I
    );

    expectRejected(
        omega_B, Quaternion(0.0, 0.0, 0.0, 0.0), B_I, sun_I
    );

    expectRejected(
        omega_B, q_BI, Eigen::Vector3d(nan, 0.0, 0.0), sun_I
    );

    expectRejected(
        omega_B, q_BI, B_I, Eigen::Vector3d::Zero()
    );
}

TEST(SensorSuite, RejectsInvalidSensorStateAndTimeStep) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::Identity();

    SensorSuiteConfig config;
    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState validState;
    validState.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    validState.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    auto expectRejected = [&](SensorSuiteState state, double dt) {
        const SensorSuiteState stateBefore = state;

        EXPECT_THROW(
            sampleSensorSuite(
                omega_B, q_BI, B_I, sun_I, config, state, dt, rng
            ),
            std::invalid_argument
        );

        EXPECT_EQ(state.gyroBias_B, stateBefore.gyroBias_B);
        EXPECT_EQ(state.magBias_B, stateBefore.magBias_B);
        EXPECT_EQ(rng, rngBefore);
    };

    for (double dt : {-1.0, nan, inf, -inf}) {
        expectRejected(validState, dt);
    }

    SensorSuiteState invalidState = validState;
    invalidState.gyroBias_B(0) = inf;

    expectRejected(invalidState, 2.0);
    expectRejected(invalidState, 0.0);

    invalidState = validState;
    invalidState.magBias_B(1) = -inf;

    expectRejected(invalidState, 2.0);
    expectRejected(invalidState, 0.0);
}

TEST(SensorSuite, RollsBackOnInvalidSensorConfiguration) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::Identity();

    SensorSuiteConfig validConfig;

    validConfig.gyroNoiseSigma_B =
        Eigen::Vector3d(0.001, 0.002, 0.003);

    validConfig.magNoiseSigma_B =
        Eigen::Vector3d(1e-6, 2e-6, 3e-6);

    validConfig.sunNoiseSigma_B =
        Eigen::Vector3d(0.01, 0.02, 0.03);

    validConfig.gyroBiasRWSigma_B =
        Eigen::Vector3d(1e-4, 2e-4, 3e-4);

    validConfig.magBiasRWSigma_B =
        Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    const SensorSuiteState stateBefore = state;

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const double dt = 2.0;

    for (auto member : {
        &SensorSuiteConfig::gyroNoiseSigma_B,
        &SensorSuiteConfig::magNoiseSigma_B,
        &SensorSuiteConfig::sunNoiseSigma_B,
        &SensorSuiteConfig::gyroBiasRWSigma_B,
        &SensorSuiteConfig::magBiasRWSigma_B
    }) {
        for (double invalid : {-1.0, nan, inf, -inf}) {
            for (int axis = 0; axis < 3; ++axis) {
                SensorSuiteConfig config = validConfig;
                (config.*member)(axis) = invalid;

                EXPECT_THROW(
                    sampleSensorSuite(
                        omega_B, q_BI, B_I, sun_I,
                        config, state, dt, rng
                    ),
                    std::invalid_argument
                );

                EXPECT_EQ(state.gyroBias_B, stateBefore.gyroBias_B);
                EXPECT_EQ(state.magBias_B, stateBefore.magBias_B);
                EXPECT_EQ(rng, rngBefore);
            }
        }
    }
}

TEST(SensorSuite, RollsBackOnMeasurementOverflow) {
    const double max = std::numeric_limits<double>::max();

    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);

    const Quaternion q_BI = Quaternion::Identity();

    SensorSuiteConfig config;
    config.gyroNoiseSigma_B = Eigen::Vector3d(max / 4.0, 0.0, 0.0);
    config.gyroBiasRWSigma_B = Eigen::Vector3d(1e-4, 2e-4, 3e-4);
    config.magBiasRWSigma_B = Eigen::Vector3d(1e-7, 2e-7, 3e-7);

    SensorSuiteState state;
    state.gyroBias_B = Eigen::Vector3d(0.01, 0.02, -0.03);
    state.magBias_B = Eigen::Vector3d(1e-6, -2e-6, 3e-6);

    const SensorSuiteState stateBefore = state;
    const Eigen::Vector3d unitSigma(1.0, 0.0, 0.0);

    const double dt = 2.0;
    std::mt19937 rng(42);

    for (int i = 0; i < 1000; ++i) {
        std::mt19937 probeRng = rng;

        // Reproduce the random draws used for bias propagation.
        propagateBiasRandomWalk(
            state.gyroBias_B, config.gyroBiasRWSigma_B, dt, probeRng
        );

        propagateBiasRandomWalk(
            state.magBias_B, config.magBiasRWSigma_B, dt, probeRng
        );

        const Eigen::Vector3d noise =
            sampleGaussianNoise(unitSigma, probeRng);

        if (std::abs(noise(0)) >= 0.5 &&
            std::abs(noise(0)) <= 2.0) {

            const Eigen::Vector3d omega_B(
                std::copysign(max, noise(0)), 0.0, 0.0
            );

            const std::mt19937 rngBefore = rng;

            EXPECT_THROW(
                sampleSensorSuite(
                    omega_B, q_BI, B_I, sun_I,
                    config, state, dt, rng
                ),
                std::overflow_error
            );

            EXPECT_EQ(state.gyroBias_B, stateBefore.gyroBias_B);
            EXPECT_EQ(state.magBias_B, stateBefore.magBias_B);
            EXPECT_EQ(rng, rngBefore);

            return;
        }

        rng = probeRng;
    }

    FAIL() << "Could not generate a suitable noise sample.";
}