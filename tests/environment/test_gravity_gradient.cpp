#include "sac/environment/GravityGradient.hpp"
#include "sac/dynamics/RigidBody.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::environment::gravityGradientTorque;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(GravityGradient, ZeroTorqueForSphericalInertia) {
    Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d r_B(3.0, 4.0, 0.0);
    const double mu = 125.0;

    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);

    EXPECT_NEAR(torque_B.stableNorm(), 0.0, kTol);
}

TEST(GravityGradient, ZeroTorqueAlongPrincipalAxis) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const double mu = 125.0;

    for(int axis = 0; axis < 3; axis++) {
        Eigen::Vector3d r_B = Eigen::Vector3d::Zero();
        r_B[axis] = 5.0;
        
        const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);
        EXPECT_NEAR(torque_B.stableNorm(), 0.0, kTol);
    }

}

TEST(GravityGradient, MatchesAnalyticalTorque) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B(3.0, 4.0, 0.0);
    const double mu = 125.0;

    const Eigen::Vector3d torque_expected(0.0, 0.0, 1.44);
    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);

    EXPECT_TRUE(torque_B.isApprox(torque_expected, kTol));

}

TEST(GravityGradient, TorqueScalesWithInverseCubeOfRadius) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B_1(3.0, 4.0, 0.0);
    const Eigen::Vector3d r_B_2(6.0, 8.0, 0.0);
    const double mu = 125.0;

    const Eigen::Vector3d torque_B_1 = gravityGradientTorque(inertia_B, r_B_1, mu);
    const Eigen::Vector3d torque_B_2 = gravityGradientTorque(inertia_B, r_B_2, mu);

    const Eigen::Vector3d torque_expected_1(0.0, 0.0, 1.44);    
    const Eigen::Vector3d torque_expected_2(0.0, 0.0, 0.18);    

    EXPECT_TRUE(torque_B_1.isApprox(torque_expected_1, kTol));
    EXPECT_TRUE(torque_B_2.isApprox(torque_expected_2, kTol));

}

TEST(GravityGradient, HandlesNonDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.5, 0.0,
                 0.5, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B(5.0, 0.0, 0.0);
    const double mu = 125.0;

    const Eigen::Vector3d torque_expected(0.0, 0.0, 1.5);
    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);

    EXPECT_TRUE(torque_B.isApprox(torque_expected, kTol));

}

TEST(GravityGradient, TorqueIsOrthogonalToRadialDirection) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B(2.0, 3.0, 6.0);
    const double mu = 343.0;

    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);

    EXPECT_GT(torque_B.norm(), kTol);
    EXPECT_NEAR(torque_B.dot(r_B), 0.0, kTol);

}

TEST(GravityGradient, TorqueIsInvariantUnderRadialReversal) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B(2.0, 3.0, 6.0);
    const double mu = 343.0;

    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);
    const Eigen::Vector3d torque_B_reversed_r_B = gravityGradientTorque(inertia_B, -r_B, mu);

    EXPECT_TRUE(torque_B.isApprox(torque_B_reversed_r_B, kTol));
}

TEST(GravityGradient, TorqueScalesLinearWithMu) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d r_B(2.0, 3.0, 6.0);
    const double mu = 343.0;

    const Eigen::Vector3d torque_B = gravityGradientTorque(inertia_B, r_B, mu);
    const Eigen::Vector3d torque_B_2 = gravityGradientTorque(inertia_B, r_B, 2 * mu);

    EXPECT_TRUE(torque_B_2.isApprox(2 * torque_B, kTol));
}

// --- Gravity gradient: input validation ---------------------------------

TEST(GravityGradient, RejectsInvalidInertia) {
    const Eigen::Vector3d r_B(3.0, 4.0, 0.0);
    const double mu = 125.0;

    const Eigen::Matrix3d zero_inertia = Eigen::Matrix3d::Zero();

    Eigen::Matrix3d asymmetric_inertia;
    asymmetric_inertia << 2.0, 0.5, 0.0,
                          0.0, 3.0, 0.0,
                          0.0, 0.0, 4.0;

    EXPECT_THROW(
        gravityGradientTorque(zero_inertia, r_B, mu),
        std::invalid_argument
    );

    EXPECT_THROW(
        gravityGradientTorque(asymmetric_inertia, r_B, mu),
        std::invalid_argument
    );
}

TEST(GravityGradient, RejectsInvalidMu) {
    const Eigen::Matrix3d inertia_B =
        Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal();

    const Eigen::Vector3d r_B(3.0, 4.0, 0.0);

    for (double invalid : {0.0, -1.0, NaN, inf, -inf}) {
        EXPECT_THROW(
            gravityGradientTorque(inertia_B, r_B, invalid),
            std::invalid_argument
        );
    }
}

TEST(GravityGradient, RejectsZeroPosition) {
    const Eigen::Matrix3d inertia_B =
        Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal();

    const Eigen::Vector3d r_B = Eigen::Vector3d::Zero();
    const double mu = 125.0;

    EXPECT_THROW(
        gravityGradientTorque(inertia_B, r_B, mu),
        std::invalid_argument
    );
}

TEST(GravityGradient, RejectsNonFinitePosition) {
    const Eigen::Matrix3d inertia_B =
        Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal();

    const double mu = 125.0;

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d r_B(3.0, 4.0, 1.0);
            r_B[axis] = invalid;

            EXPECT_THROW(
                gravityGradientTorque(inertia_B, r_B, mu),
                std::invalid_argument
            );
        }
    }
}

TEST(GravityGradient, RejectsOverflowingTorque) {
    const Eigen::Matrix3d inertia_B =
        Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal();

    const Eigen::Vector3d r_B(3e-110, 4e-110, 0.0);
    const double mu = 125.0;

    EXPECT_THROW(
        gravityGradientTorque(inertia_B, r_B, mu),
        std::overflow_error
    );
}