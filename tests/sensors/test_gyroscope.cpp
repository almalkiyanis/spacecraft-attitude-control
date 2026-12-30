#include "sac/sensors/Gyroscope.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::sensors::gyroscopeMeasurement;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(Gyroscope, ReturnsTrueRateForIdealGyroscope) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);

    EXPECT_EQ(gyroscopeMeasurement(omega_B),omega_B);
}

TEST(Gyroscope, AddsConstantBias) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d bias_B(0.01, 0.02, -0.03);

    const Eigen::Vector3d expected_omega_B(0.11, -0.18, 0.27);

    const Eigen::Vector3d measure = gyroscopeMeasurement(omega_B, bias_B);

    EXPECT_TRUE(measure.isApprox(expected_omega_B, kTol));
}

TEST(Gyroscope, ReturnsBiasAtZeroAngularVelocity) {
    const Eigen::Vector3d omega_B(0.0, 0.0, 0.0);
    const Eigen::Vector3d bias_B(0.01, 0.02, -0.03);

    const Eigen::Vector3d measure = gyroscopeMeasurement(omega_B, bias_B);
    
    EXPECT_EQ(measure, bias_B);
}

TEST(Gyroscope, ReturnsZeroWhenBiasCancelsTrueRate) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d bias_B = - omega_B;

    const Eigen::Vector3d measure = gyroscopeMeasurement(omega_B, bias_B);
    
    EXPECT_TRUE(measure.isZero(0.0));
}

TEST(Gyroscope, RejectsNonFiniteInputs) {
    const Eigen::Vector3d omega_B(0.1, -0.2, 0.3);
    const Eigen::Vector3d bias_B(0.01, 0.02, -0.03);

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d omega_B_invalid(0.1, -0.2, 0.3);
            omega_B_invalid[axis] = invalid;
            Eigen::Vector3d bias_B_invalid(0.01, 0.02, -0.03);
            bias_B_invalid[axis] = invalid;

            EXPECT_THROW(
                gyroscopeMeasurement(omega_B_invalid, bias_B),
                std::invalid_argument
            );
            EXPECT_THROW(
                gyroscopeMeasurement(omega_B, bias_B_invalid),
                std::invalid_argument
            );
        }
    }
}

TEST(Gyroscope, RejectsOverflowingMeasurement) {
    const Eigen::Vector3d omega_B(1e308, 0.0, 0.0);
    const Eigen::Vector3d bias_B(1e308, 0.0, 0.0);

    EXPECT_THROW(
        gyroscopeMeasurement(omega_B, bias_B),
        std::overflow_error
    );
}