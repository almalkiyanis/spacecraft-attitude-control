#include "sac/sensors/SunSensor.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::sensors::sunSensorMeasurement;
using sac::attitude::Quaternion;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(SunSensor, ReturnsNormalizedDirectionForIdentityAttitude) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);
    const Quaternion q_BI = Quaternion::Identity();
    
    const Eigen::Vector3d s_expected(0.6, 0.8, 0.0);

    EXPECT_TRUE(sunSensorMeasurement(sun_I, q_BI).isApprox(s_expected, kTol));
}

TEST(SunSensor, TransformsSunDirectionIntoBodyFrame) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );
    
    const Eigen::Vector3d s_expected(0.8, -0.6, 0.0);

    EXPECT_TRUE(sunSensorMeasurement(sun_I, q_BI).isApprox(s_expected, kTol));
}

TEST(SunSensor, ReturnsUnitVector) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 5.0);
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d(1.0, 2.0, 3.0),
        -pi / 2.0
    );
    
    const Eigen::Vector3d measure = sunSensorMeasurement(sun_I, q_BI);

    EXPECT_NEAR(measure.norm(), 1.0, kTol);
}

TEST(SunSensor, InvariantUnderPositiveScaling) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );
    
    const Eigen::Vector3d measure = sunSensorMeasurement(sun_I, q_BI);

    for (double scale : {1e-200, 0.5, 2.0, 1e200}) {
        const Eigen::Vector3d scaled_measure = sunSensorMeasurement(scale * sun_I, q_BI);
        
        EXPECT_TRUE(scaled_measure.isApprox(measure, kTol));
    }
}

TEST(SunSensor, InvariantUnderQuaternionsReversal) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 0.0);
    const Quaternion q_BI = Quaternion::fromAxisAngle(
        Eigen::Vector3d::UnitZ(),
        -pi / 2.0
    );

    const Quaternion q_neg = Quaternion(-q_BI.coeffs());

    const Eigen::Vector3d measure = sunSensorMeasurement(sun_I, q_BI);
    const Eigen::Vector3d measure_neg = sunSensorMeasurement(sun_I, q_neg);

    EXPECT_TRUE(measure.isApprox(measure_neg, kTol));

}

TEST(SunSensor, RejectsZeroSunDirection) {
    const Eigen::Vector3d sun_I = Eigen::Vector3d::Zero();
    const Quaternion q_BI = Quaternion::Identity();

    EXPECT_THROW(
        sunSensorMeasurement(sun_I, q_BI),
        std::invalid_argument
    );
}

TEST(SunSensor, RejectsNonFiniteSunDirection) {
    const Quaternion q_BI = Quaternion::Identity();

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d sun_I(3.0, 4.0, 5.0);
            sun_I[axis] = invalid;

            EXPECT_THROW(
                sunSensorMeasurement(sun_I, q_BI),
                std::invalid_argument
            );
        }
    }
}

TEST(SunSensor, RejectsNonFiniteDirectionNorm) {
    const Eigen::Vector3d sun_I(1.5e308, 1.5e308, 0.0);
    const Quaternion q_BI = Quaternion::Identity();

    EXPECT_THROW(
        sunSensorMeasurement(sun_I, q_BI),
        std::invalid_argument
    );
}

TEST(SunSensor, RejectsInvalidAttitude) {
    const Eigen::Vector3d sun_I(3.0, 4.0, 5.0);

    const Quaternion qZero(0.0, 0.0, 0.0, 0.0);
    const Quaternion qNonUnit(2.0, 0.0, 0.0, 0.0);
    const Quaternion qNaN(NaN, 0.0, 0.0, 0.0);

    for (const Quaternion& invalid : {qZero, qNonUnit, qNaN}) {
        EXPECT_THROW(
            sunSensorMeasurement(sun_I, invalid),
            std::invalid_argument
        );
    }
}