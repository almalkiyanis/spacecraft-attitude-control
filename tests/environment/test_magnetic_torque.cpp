#include "sac/environment/MagneticTorque.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::environment::magneticTorque;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(MagneticTorque, MatchesAnalyticalTorque) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B(4.0e-5, 5.0e-5, 6.0e-5);

    const Eigen::Vector3d expected_torque(-3.0e-5, 6.0e-5, -3.0e-5);

    const Eigen::Vector3d torque_B = magneticTorque(dipole_B, B_B);

    EXPECT_TRUE(torque_B.isApprox(expected_torque, kTol));
}

TEST(MagneticTorque, ZeroTorqueForParallelVectors) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B_1 = 1.0e-5 * dipole_B;
    const Eigen::Vector3d B_B_2 = -1.0e-5 * dipole_B;

    const Eigen::Vector3d torque_B_1 = magneticTorque(dipole_B, B_B_1);
    const Eigen::Vector3d torque_B_2 = magneticTorque(dipole_B, B_B_2);

    EXPECT_NEAR(torque_B_1.norm(), 0.0, kTol);
    EXPECT_NEAR(torque_B_2.norm(), 0.0, kTol);
}

TEST(MagneticTorque, ZeroTorqueForZeroDipolarField) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B(4.0e-5, 5.0e-5, 6.0e-5);

    const Eigen::Vector3d zero(0.0, 0.0, 0.0);

    const Eigen::Vector3d torque_B_1 = magneticTorque(dipole_B, zero);
    const Eigen::Vector3d torque_B_2 = magneticTorque(zero, B_B);
    const Eigen::Vector3d torque_B_3 = magneticTorque(zero, zero);

    EXPECT_TRUE(torque_B_1.isZero(0.0));
    EXPECT_TRUE(torque_B_2.isZero(0.0));
    EXPECT_TRUE(torque_B_3.isZero(0.0));

}

TEST(MagneticTorque, TorqueIsOrthogonalToDipoleAndField) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B(4.0e-5, 5.0e-5, 6.0e-5);

    const Eigen::Vector3d torque_B = magneticTorque(dipole_B, B_B);

    EXPECT_FALSE(torque_B.isZero(0.0));
    EXPECT_NEAR(torque_B.dot(dipole_B), 0.0, kTol);
    EXPECT_NEAR(torque_B.dot(B_B), 0.0, kTol);
 
}

TEST(MagneticTorque, TorqueScalesLinearWithDipoleAndField) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B(4.0e-5, 5.0e-5, 6.0e-5);

    const Eigen::Vector3d torque_B_scale = magneticTorque( 2 * dipole_B, -3 * B_B);
    const Eigen::Vector3d torque_B = magneticTorque(dipole_B, B_B);


    EXPECT_TRUE(torque_B_scale.isApprox( -6 * torque_B, kTol));

    EXPECT_TRUE(
        magneticTorque(2.0 * dipole_B, B_B)
            .isApprox(2.0 * torque_B, kTol)
    );

    EXPECT_TRUE(
        magneticTorque(dipole_B, -3.0 * B_B)
            .isApprox(-3.0 * torque_B, kTol)
    );
}

TEST(MagneticTorque, RejectsNonFiniteInputs) {
    const Eigen::Vector3d dipole_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d B_B(4.0e-5, 5.0e-5, 6.0e-5);

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d dipole_B_invalid(3.0, 4.0, 0.0);
            dipole_B_invalid[axis] = invalid;
            Eigen::Vector3d B_B_invalid(5.0, 5.0, 5.0);
            B_B_invalid[axis] = invalid;

            EXPECT_THROW(
                magneticTorque(dipole_B_invalid, B_B),
                std::invalid_argument
            );
            EXPECT_THROW(
                magneticTorque(dipole_B, B_B_invalid),
                std::invalid_argument
            );
        }
    }
}

TEST(MagneticTorque, RejectsOverflowingTorque) {
    const Eigen::Vector3d dipole_B(1e200, 0.0, 0.0);
    const Eigen::Vector3d B_B(0.0, 1e200, 0.0);

    EXPECT_THROW(
        magneticTorque(dipole_B, B_B),
        std::overflow_error
    );
}
