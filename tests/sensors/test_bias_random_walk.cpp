#include "sac/sensors/GaussianNoise.hpp"
#include "sac/sensors/BiasRandomWalk.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>


using sac::sensors::sampleGaussianNoise;
using sac::sensors::propagateBiasRandomWalk;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(BiasRW, ReturnsUnchangedBiasForZeroTimeStep) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);
    const double dt = 0.0;
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const Eigen::Vector3d biasRW = propagateBiasRandomWalk(bias, sigmaRW, dt, rng);

    EXPECT_EQ(rng, rngBefore);
    EXPECT_EQ(biasRW, bias);
}

TEST(BiasRW, ReturnsUnchangedBiasForZeroRandomWalk) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW = Eigen::Vector3d::Zero();
    const double dt = 10.0;
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    const Eigen::Vector3d biasRW = propagateBiasRandomWalk(bias, sigmaRW, dt, rng);

    EXPECT_EQ(rng, rngBefore);
    EXPECT_EQ(biasRW, bias);
}

TEST(BiasRW, MatchesGaussianIncrement) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);
    const double dt = 4.0;

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const Eigen::Vector3d increment = sampleGaussianNoise(sigmaRW * std::sqrt(dt), rng1);
    const Eigen::Vector3d biasRW = propagateBiasRandomWalk(bias, sigmaRW, dt, rng2);

    EXPECT_EQ(rng1, rng2);
    EXPECT_TRUE(biasRW.isApprox(bias + increment, kTol));
}

TEST(BiasRW, ScalesIncrementWithSquareRootOfTime) {
    const Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);

    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    const double dt1 = 1.0;
    const double dt2 = 4.0;

    const Eigen::Vector3d biasRW1 = propagateBiasRandomWalk(bias, sigmaRW, dt1, rng1);
    const Eigen::Vector3d biasRW2 = propagateBiasRandomWalk(bias, sigmaRW, dt2, rng2);

    EXPECT_TRUE(biasRW2.isApprox(biasRW1 * 2.0, kTol));
    EXPECT_EQ(rng1, rng2);
}

TEST(BiasRW, ZeroSigmaAxesPreserveBias) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW(0.0, 0.002, 0.0);
    const double dt = 2.0;
    std::mt19937 rng(42);

    Eigen::Vector3d biasRW = bias;

    for (int i = 0 ; i < 100 ; i++) {
        biasRW = propagateBiasRandomWalk(biasRW, sigmaRW, dt, rng);

        EXPECT_EQ(biasRW(0), bias(0));
        EXPECT_EQ(biasRW(2), bias(2));
    }
}

TEST(BiasRW, MatchesExpectedIncrementMeanAndCovariance) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);
    const double dt = 4.0;
    const int N = 100000;
    std::mt19937 rng(42);

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sumOuter = Eigen::Matrix3d::Zero();

    for (int i = 0; i < N; ++i) {
        const Eigen::Vector3d increment = propagateBiasRandomWalk(bias, sigmaRW, dt, rng) - bias;
        sum += increment;
        sumOuter += increment * increment.transpose();
    }

    const Eigen::Vector3d mean = sum / static_cast<double>(N);
    const Eigen::Matrix3d covariance = 
        (sumOuter - N * mean * mean.transpose()) / (static_cast<double>(N) - 1);
    
    const Eigen::Vector3d sigma = sigmaRW * std::sqrt(dt);
    for (int i = 0; i < 3; ++i) {
        // Expected standard deviation

        // Expected mean
        EXPECT_NEAR(mean(i), 0.0, 0.02 * sigma(i));

        // Expected variance
        const double variance = sigma(i) * sigma(i);

        EXPECT_NEAR(
            covariance(i, i),
            variance,
            0.03 * variance
        );

        // Expected cross-axis covariance
        for (int j = i + 1; j < 3; ++j) {
            EXPECT_NEAR(
                covariance(i, j),
                0.0,
                0.02 * sigma(i) * sigma(j)
            );
        }
    }
}

TEST(BiasRW, RejectsNonFiniteBias) {
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d bias(0.01, -0.02, 0.03);
            bias(axis) = invalid;

            for (double dt : {0.0, 1.0}) {
                EXPECT_THROW(
                    propagateBiasRandomWalk(bias, sigmaRW, dt, rng),
                    std::invalid_argument
                );

                EXPECT_EQ(rng, rngBefore);
            }
        }
    }
}

TEST(BiasRW, RejectsInvalidSigma) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    for (double invalid : {-0.001, NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);
            sigmaRW(axis) = invalid;

            for (double dt : {0.0, 1.0}) {
                EXPECT_THROW(
                    propagateBiasRandomWalk(bias, sigmaRW, dt, rng),
                    std::invalid_argument
                );

                EXPECT_EQ(rng, rngBefore);
            }
        }
    }
}

TEST(BiasRW, RejectsInvalidTimeStep) {
    const Eigen::Vector3d bias(0.01, -0.02, 0.03);
    const Eigen::Vector3d sigmaRW(0.001, 0.002, 0.003);

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    for (double dt : {-1.0, NaN, inf, -inf}) {
        EXPECT_THROW(
            propagateBiasRandomWalk(bias, sigmaRW, dt, rng),
            std::invalid_argument
        );

        EXPECT_EQ(rng, rngBefore);
    }
}

TEST(BiasRW, RejectsOverflowingStepSigma) {
    const double max = std::numeric_limits<double>::max();

    const Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    const Eigen::Vector3d sigmaRW(max, 0.0, 0.0);
    const double dt = 4.0;

    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    EXPECT_THROW(
        propagateBiasRandomWalk(bias, sigmaRW, dt, rng),
        std::overflow_error
    );

    EXPECT_EQ(rng, rngBefore);
}

TEST(BiasRW, RejectsOverflowingBias) {
    const double max = std::numeric_limits<double>::max();

    const Eigen::Vector3d sigmaRW(max / 4.0, 0.0, 0.0);
    const Eigen::Vector3d unitSigma(1.0, 0.0, 0.0);

    const double dt = 1.0;
    std::mt19937 rng(42);

    for (int i = 0; i < 1000; ++i) {
        std::mt19937 rngBefore = rng;

        const Eigen::Vector3d noise =
            sampleGaussianNoise(unitSigma, rng);

        if (std::abs(noise(0)) >= 0.5 &&
            std::abs(noise(0)) <= 2.0) {

            const Eigen::Vector3d bias(
                std::copysign(max, noise(0)),
                0.0,
                0.0
            );

            EXPECT_THROW(
                propagateBiasRandomWalk(
                    bias, sigmaRW, dt, rngBefore
                ),
                std::overflow_error
            );

            return;
        }
    }

    FAIL() << "Could not generate a suitable noise sample.";
}