#include "sac/sensors/Magnetometer.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::sensors::magnetometerMeasurement;
using sac::attitude::Quaternion;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(Magnetometer, ReturnsInertialFieldForIdentityAttitude) {
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Quaternion q_BI = Quaternion::Identity();

    EXPECT_EQ(magnetometerMeasurement(B_I, q_BI),B_I);
}

TEST(Magnetometer, TransformsFieldIntoBodyFrame) {
    const Eigen::Vector3d B_I = Eigen::Vector3d(2.0, -3.0, 4.0) * 1e-5;
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const Eigen::Vector3d expected_B_B = Eigen::Vector3d(-3.0, -2.0, 4.0) * 1e-5;

    const Eigen::Vector3d measure = magnetometerMeasurement(B_I, q_BI);

    EXPECT_TRUE(measure.isApprox(expected_B_B, kTol));
}

TEST(Magnetometer, AddsBiasInBodyFrame) {
    const Eigen::Vector3d B_I = Eigen::Vector3d(2.0, -3.0, 4.0) * 1e-5;
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const Eigen::Vector3d bias_B = Eigen::Vector3d(1.0, -2.0, 3.0) * 1e-6;

    const Eigen::Vector3d expected_B_B = Eigen::Vector3d(-2.9, -2.2, 4.3) * 1e-5;

    const Eigen::Vector3d measure = magnetometerMeasurement(B_I, q_BI, bias_B);

    EXPECT_TRUE(measure.isApprox(expected_B_B, kTol));
}

TEST(Magnetometer, PreservesFieldMagnitudeWithoutBias) {
    const Eigen::Vector3d B_I = Eigen::Vector3d(2.0, -3.0, 4.0) * 1e-5;
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d(1.0, 2.0, 3.0),
        57.0 * pi / 180.0
    );

    const Eigen::Vector3d measure = magnetometerMeasurement(B_I, q_BI);

    EXPECT_NEAR(measure.norm(), B_I.norm(), kTol);
}

TEST(Magnetometer, InvariantUnderQuaternionsSignReversal) {
    const Eigen::Vector3d B_I = Eigen::Vector3d(2.0, -3.0, 4.0) * 1e-5;
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const Quaternion q_negative(-q_BI.coeffs());

    const Eigen::Vector3d bias_B = Eigen::Vector3d(1.0, -2.0, 3.0) * 1e-6;

    const Eigen::Vector3d measure = magnetometerMeasurement(B_I, q_BI, bias_B);
    const Eigen::Vector3d measure_negative = magnetometerMeasurement(B_I, q_negative, bias_B);

    EXPECT_TRUE(measure.isApprox(measure_negative, kTol));
}

TEST(Magnetometer, ReturnsBiasForZeroMagneticField) {
    const Eigen::Vector3d B_I(0.0, 0.0, 0.0);
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const Eigen::Vector3d bias_B = Eigen::Vector3d(1.0, -2.0, 3.0) * 1e-6;

    const Eigen::Vector3d measure = magnetometerMeasurement(B_I, q_BI, bias_B);
    
    EXPECT_EQ(measure, bias_B);
}



TEST(Magnetometer, RejectsNonFiniteInputs) {
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d bias_B(0.01, 0.02, -0.03);
    const Quaternion q_BI = Quaternion::Identity();

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d B_I_invalid(0.1, -0.2, 0.3);
            B_I_invalid[axis] = invalid;
            Eigen::Vector3d bias_B_invalid(0.01, 0.02, -0.03);
            bias_B_invalid[axis] = invalid;

            EXPECT_THROW(
                magnetometerMeasurement(B_I_invalid, q_BI, bias_B),
                std::invalid_argument
            );
            EXPECT_THROW(
                magnetometerMeasurement(B_I, q_BI, bias_B_invalid),
                std::invalid_argument
            );
        }
    }
}

TEST(Magnetometer, RejectsInvalidAttitude) {
    const Eigen::Vector3d B_I(2e-5, -3e-5, 4e-5);
    const Eigen::Vector3d bias_B(0.01, 0.02, -0.03);

    const Quaternion q0 = Quaternion(0.0, 0.0, 0.0, 0.0);
    const Quaternion q2 = Quaternion(2.0, 0.0, 0.0, 0.0);
    const Quaternion qNaN = Quaternion(NaN, 0.0, 0.0, 0.0);

    for (const Quaternion& invalid : {q0, q2, qNaN}) {
        EXPECT_THROW(
            magnetometerMeasurement(B_I, invalid, bias_B),
            std::invalid_argument
        );
    }
}


TEST(Magnetometer, RejectsOverflowingMeasurement) {
    const Eigen::Vector3d B_I(1e308, 0.0, 0.0);
    const Quaternion q_BI = Quaternion::Identity();
    const Eigen::Vector3d bias_B(1e308, 0.0, 0.0);

    EXPECT_THROW(
        magnetometerMeasurement(B_I, q_BI, bias_B),
        std::overflow_error
    );
}