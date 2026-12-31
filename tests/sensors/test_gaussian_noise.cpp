#include "sac/sensors/GaussianNoise.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>


using sac::sensors::sampleGaussianNoise;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(GaussianNoise, ReturnsZeroNoiseWithoutAdvancingGenerator) {
    const Eigen::Vector3d sigma(0.0, 0.0, 0.0);
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    EXPECT_TRUE(sampleGaussianNoise(sigma, rng).isZero(0.0));
    EXPECT_TRUE(rng == rngBefore);
}

TEST(GaussianNoise, ReproducesSequenceWithSameSeed) {
    const Eigen::Vector3d sigma(0.01, 0.02, 0.03);
    std::mt19937 rng1(42);
    std::mt19937 rng2(42);

    for (int i = 0; i < 100; ++i) {
        const Eigen::Vector3d noise_1 = sampleGaussianNoise(sigma, rng1);
        const Eigen::Vector3d noise_2 = sampleGaussianNoise(sigma, rng2);

        EXPECT_EQ(noise_1, noise_2);
    }
}

TEST(GaussianNoise, AdvancesGeneratorForNonZeroNoise) {
    const Eigen::Vector3d sigma(0.01, 0.02, 0.03);
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    sampleGaussianNoise(sigma, rng);

    EXPECT_TRUE(rng != rngBefore);
}

TEST(GaussianNoise, ZeroSigmaAxesRemainZero) {
    const Eigen::Vector3d sigma(0.0, 0.02, 0.0);
    std::mt19937 rng(42);

    for (int i = 0; i < 100; ++i) {
        const Eigen::Vector3d noise = sampleGaussianNoise(sigma, rng);

        EXPECT_EQ(noise(0), 0.0);
        EXPECT_EQ(noise(2), 0.0);
    }
}

TEST(GaussianNoise, MatchesExpectedMeanAndCovariance) {
    const Eigen::Vector3d sigma(0.01, 0.02, 0.03);
    std::mt19937 rng(42);
    const int N = 100'000;

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sumOuter = Eigen::Matrix3d::Zero();

    for (int i = 0; i < N; ++i) {
        const Eigen::Vector3d noise = sampleGaussianNoise(sigma, rng);
        sum += noise;
        sumOuter += noise * noise.transpose();
    }

    const Eigen::Vector3d mean = sum / static_cast<double>(N);
    const Eigen::Matrix3d covariance = 
        (sumOuter - N * mean * mean.transpose()) / (static_cast<double>(N) - 1);
    
    for (int i = 0; i < 3; ++i) {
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

TEST(GaussianNoise, RejectsNegativeStandardDeviation) {
    const Eigen::Vector3d sigma(0.01, 0.02, -0.03);
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    EXPECT_THROW(
        sampleGaussianNoise(sigma, rng),
        std::invalid_argument
    );
    EXPECT_TRUE(rng == rngBefore);
}

TEST(GaussianNoise, RejectsNonFiniteStandardDeviation) {
    std::mt19937 rng(42);
    const std::mt19937 rngBefore = rng;

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d sigma(0.01, 0.02, 0.03);
            sigma[axis] = invalid;

            EXPECT_THROW(
                sampleGaussianNoise(sigma, rng),
                std::invalid_argument
            );
            EXPECT_TRUE(rng == rngBefore);
        }
    }
}

TEST(GaussianNoise, RejectsOverflowingNoise) {
    std::mt19937 rng(42);

    const Eigen::Vector3d unitSigma(1.0, 1.0, 1.0);

    const Eigen::Vector3d hugeSigma =
        Eigen::Vector3d::Constant(
            std::numeric_limits<double>::max()
        );

    for (int i = 0; i < 1000; ++i) {
        std::mt19937 rngBefore = rng;

        const Eigen::Vector3d noise =
            sampleGaussianNoise(unitSigma, rng);

        if (noise.cwiseAbs().maxCoeff() > 1.1) {
            EXPECT_THROW(
                sampleGaussianNoise(hugeSigma, rngBefore),
                std::overflow_error
            );

            return;
        }
    }

    FAIL() << "Could not find a suitable noise sample.";
}