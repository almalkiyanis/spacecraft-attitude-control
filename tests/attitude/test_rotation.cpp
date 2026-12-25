#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>

#include "sac/attitude/Rotation.hpp"

using sac::attitude::axisAngleToRotationMatrix;
using sac::attitude::EulerAngles;

using sac::attitude::eulerZYXToRotationMatrix;
using sac::attitude::rotationMatrixToEulerZYX;
using sac::attitude::rotationMatrixDerivative;

using sac::attitude::skew;

namespace {
constexpr double kTol = 1e-9;
}

// --- Skew-symmetric matrix ----------------------------------------------------

TEST(Rotation, SkewMatchesCrossProduct) {
    const Eigen::Vector3d u(1.0, -2.0, 0.5);
    const Eigen::Vector3d v(0.3, 4.0, -1.1);

    EXPECT_TRUE((skew(u) * v).isApprox(u.cross(v), kTol));
}

// --- Axis-angle to rotation matrix: basic properties -------------------------

TEST(Rotation, ThetaZeroGivesIdentity) {
    const Eigen::Vector3d anyAxis(0.4, -1.1, 2.0);
    const Eigen::Matrix3d R =
        axisAngleToRotationMatrix(anyAxis, 0.0);

    EXPECT_TRUE(R.isApprox(Eigen::Matrix3d::Identity(), kTol));
}

TEST(Rotation, IsOrthogonal_RtR_IsIdentity) {
    const Eigen::Vector3d axis(1.0, 2.0, 3.0);
    const double angle = 0.7345;

    const Eigen::Matrix3d R =
        axisAngleToRotationMatrix(axis, angle);

    EXPECT_TRUE(
        (R.transpose() * R).isApprox(
            Eigen::Matrix3d::Identity(), kTol)
    );
}

TEST(Rotation, DeterminantIsOne) {
    const Eigen::Vector3d axis(-0.3, 0.9, 1.4);
    const double angle = -2.1;

    const Eigen::Matrix3d R =
        axisAngleToRotationMatrix(axis, angle);

    EXPECT_NEAR(R.determinant(), 1.0, kTol);
}

TEST(Rotation, NinetyDegAboutZGivesExpectedMatrix) {
    const Eigen::Vector3d zAxis(0.0, 0.0, 1.0);
    const double angle = std::acos(-1.0) / 2.0;

    const Eigen::Matrix3d R =
        axisAngleToRotationMatrix(zAxis, angle);

    Eigen::Matrix3d expected;
    expected << 0.0, -1.0, 0.0,
                1.0,  0.0, 0.0,
                0.0,  0.0, 1.0;

    EXPECT_TRUE(R.isApprox(expected, kTol));

    // Physical cross-check: +90 deg about z sends ex onto ey.
    const Eigen::Vector3d ex(1.0, 0.0, 0.0);
    const Eigen::Vector3d ey(0.0, 1.0, 0.0);

    EXPECT_TRUE((R * ex).isApprox(ey, kTol));
}

TEST(Rotation, PreservesVectorNorm) {
    const Eigen::Vector3d axis(0.2, -0.5, 0.8);
    const double angle = 1.234;
    const Eigen::Vector3d v(3.0, -1.5, 2.2);

    const Eigen::Matrix3d R =
        axisAngleToRotationMatrix(axis, angle);

    EXPECT_NEAR((R * v).norm(), v.norm(), kTol);
}

// --- Axis normalization ------------------------------------------------------

TEST(Rotation, AxisDoesNotNeedToBePreNormalized) {
    // Same direction, different magnitudes produce the same rotation.
    const double angle = 0.9;

    const Eigen::Matrix3d R1 =
        axisAngleToRotationMatrix(
            Eigen::Vector3d(0.0, 0.0, 2.0), angle);

    const Eigen::Matrix3d R2 =
        axisAngleToRotationMatrix(
            Eigen::Vector3d(0.0, 0.0, 0.5), angle);

    EXPECT_TRUE(R1.isApprox(R2, kTol));
}

TEST(Rotation, SmallAxisProducesSameRotation) {
    const double angle = 0.9;

    const Eigen::Matrix3d R1 =
        axisAngleToRotationMatrix(
            Eigen::Vector3d(0.0, 0.0, 1.0), angle);

    const Eigen::Matrix3d R2 =
        axisAngleToRotationMatrix(
            Eigen::Vector3d(0.0, 0.0, 1e-11), angle);

    EXPECT_TRUE(R1.isApprox(R2, kTol));
}

// --- Axis-angle input validation ---------------------------------------------

TEST(Rotation, ZeroAxisThrows) {
    EXPECT_THROW(
        axisAngleToRotationMatrix(Eigen::Vector3d::Zero(), 1.0),
        std::invalid_argument
    );
}

TEST(Rotation, NonFiniteAxisThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector3d axis(nan, 0.0, 1.0);

    EXPECT_THROW(
        axisAngleToRotationMatrix(axis, 1.0),
        std::invalid_argument
    );
}

TEST(Rotation, NonFiniteAngleThrows) {
    const double angle =
        std::numeric_limits<double>::infinity();

    const Eigen::Vector3d axis(0.0, 0.0, 1.0);

    EXPECT_THROW(
        axisAngleToRotationMatrix(axis, angle),
        std::invalid_argument
    );
}

// --- Euler ZYX to rotation matrix --------------------------------------------

TEST(Rotation, EulerZeroAnglesProducesIdentity) {
    const EulerAngles angles{0.0, 0.0, 0.0};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(angles);

    EXPECT_TRUE(R.isApprox(Eigen::Matrix3d::Identity(), kTol));
}

TEST(Rotation, EULERZYXCompositionOrder) {
    const double halfPi = std::acos(-1.0) / 2.0;
    const EulerAngles angles{halfPi, 0.0, halfPi};

    const Eigen::Matrix3d R1 =
        eulerZYXToRotationMatrix(angles);

    Eigen::Matrix3d R2;
    R2 << 0.0, 0.0, 1.0,
          1.0, 0.0, 0.0,
          0.0, 1.0, 0.0;

    EXPECT_TRUE(R1.isApprox(R2, kTol));
}

TEST(Rotation, EulerRotationBelongsToSO3) {
    const EulerAngles angles{0.3, -0.8, 1.2};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(angles);

    const Eigen::Matrix3d Rt = R.transpose();

    EXPECT_TRUE(
        Eigen::Matrix3d::Identity().isApprox(Rt * R, kTol)
    );

    EXPECT_NEAR(R.determinant(), 1.0, kTol);
}

TEST(Rotation, NonFiniteEulerAnglesThrow) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const EulerAngles angles1{nan, 0.0, 0.0};
    const EulerAngles angles2{0.0, inf, 0.0};
    const EulerAngles angles3{0.0, 0.0, nan};

    EXPECT_THROW(
        eulerZYXToRotationMatrix(angles1),
        std::invalid_argument
    );

    EXPECT_THROW(
        eulerZYXToRotationMatrix(angles2),
        std::invalid_argument
    );

    EXPECT_THROW(
        eulerZYXToRotationMatrix(angles3),
        std::invalid_argument
    );
}

// --- Rotation matrix to Euler ZYX --------------------------------------------

TEST(Rotation, EulerZYXRoundTrip) {
    const EulerAngles original{0.3, -0.8, 1.2};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(original);

    const EulerAngles recovered =
        rotationMatrixToEulerZYX(R);

    EXPECT_NEAR(original.roll, recovered.roll, kTol);
    EXPECT_NEAR(original.pitch, recovered.pitch, kTol);
    EXPECT_NEAR(original.yaw, recovered.yaw, kTol);
}

TEST(Rotation, EulerZYXOutsideCanonicalRange) {
    const double pi = std::acos(-1.0);
    const EulerAngles original{0.3, 2.0, 1.2};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(original);

    const EulerAngles recovered =
        rotationMatrixToEulerZYX(R);

    EXPECT_TRUE(
        eulerZYXToRotationMatrix(recovered).isApprox(R, kTol)
    );

    EXPECT_NEAR(pi - 2.0, recovered.pitch, kTol);
}

// --- Euler ZYX singularities: gimbal lock -------------------------------------

TEST(Rotation, EulerZYXPositiveGimbalLock) {
    const double halfPi = std::acos(-1.0) / 2.0;
    const EulerAngles original{0.3, halfPi, 1.2};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(original);

    const EulerAngles recovered =
        rotationMatrixToEulerZYX(R);

    EXPECT_NEAR(0.0, recovered.roll, kTol);
    EXPECT_NEAR(halfPi, recovered.pitch, kTol);
    EXPECT_NEAR(0.9, recovered.yaw, kTol);

    EXPECT_TRUE(
        eulerZYXToRotationMatrix(recovered).isApprox(R, kTol)
    );
}

TEST(Rotation, EulerZYXNegativeGimbalLock) {
    const double halfPi = std::acos(-1.0) / 2.0;
    const EulerAngles original{0.3, -halfPi, 1.2};

    const Eigen::Matrix3d R =
        eulerZYXToRotationMatrix(original);

    const EulerAngles recovered =
        rotationMatrixToEulerZYX(R);

    EXPECT_NEAR(0.0, recovered.roll, kTol);
    EXPECT_NEAR(-halfPi, recovered.pitch, kTol);
    EXPECT_NEAR(1.5, recovered.yaw, kTol);

    EXPECT_TRUE(
        eulerZYXToRotationMatrix(recovered).isApprox(R, kTol)
    );
}

// --- Rotation matrix input validation ----------------------------------------

TEST(Rotation, FromNonOrthogonalMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    R(0, 0) = 2.0;
    R(1, 1) = 0.5;

    EXPECT_THROW(
        rotationMatrixToEulerZYX(R),
        std::invalid_argument
    );
}

TEST(Rotation, FromReflectionMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    R(0, 0) = -1.0;

    EXPECT_THROW(
        rotationMatrixToEulerZYX(R),
        std::invalid_argument
    );
}

TEST(Rotation, FromNonFiniteMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    R(0, 0) = nan;

    EXPECT_THROW(
        rotationMatrixToEulerZYX(R),
        std::invalid_argument
    );

    R(0, 0) = inf;

    EXPECT_THROW(
        rotationMatrixToEulerZYX(R),
        std::invalid_argument
    );
}

// --- rotationMatrixDerivative() -------------------------------------------

TEST(Rotation, ZeroAngularVelocityProducesZeroDerivative) {
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();
    const Eigen::Matrix3d R_BI = axisAngleToRotationMatrix(Eigen::Vector3d(1.0, 0.0, 0.0), 0.2);

    const Eigen::Matrix3d R_BI_der = rotationMatrixDerivative(R_BI, omega_B);

    EXPECT_TRUE(R_BI_der.isZero(kTol));
}

TEST(Rotation, DerivativeIdentity) {
    const Eigen::Vector3d omega_B = Eigen::Vector3d(0.0, 0.0, 2.0);
    const Eigen::Matrix3d R_BI = Eigen::Matrix3d::Identity();

    const Eigen::Matrix3d R_BI_der = rotationMatrixDerivative(R_BI, omega_B);

    Eigen::Matrix3d expected;
    expected <<  0.0, 2.0, 0.0,
                -2.0, 0.0, 0.0,
                 0.0, 0.0, 0.0;
    
    EXPECT_TRUE(R_BI_der.isApprox(expected, kTol));
}

TEST(Rotation, DerivativeMatchesFiniteDifference) {
    const double h = 1e-6;
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    const Eigen::Matrix3d R_BI =
        axisAngleToRotationMatrix(Eigen::Vector3d::UnitX(), 0.7);

    const Eigen::Vector3d u = omega_B.normalized();

    const Eigen::Matrix3d R_p = axisAngleToRotationMatrix(u,-omega_B.norm() * h)* R_BI;
    const Eigen::Matrix3d R_m = axisAngleToRotationMatrix(u, omega_B.norm() * h)* R_BI;

    const Eigen::Matrix3d R_BI_der = rotationMatrixDerivative(R_BI, omega_B);
    const Eigen::Matrix3d R_num_der = (R_p - R_m) / (2 * h);

    EXPECT_TRUE(R_num_der.isApprox(R_BI_der, 1e-8));

}

TEST(Rotation, DerivativeFromNonOrthogonalMatrixThrows) {
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    R(0, 0) = 2.0;
    R(1, 1) = 0.5;

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B),
        std::invalid_argument
    );
}

TEST(Rotation, DerivativeFromReflectionMatrixThrows) {
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    R(0, 0) = -1.0;

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B),
        std::invalid_argument
    );
}

TEST(Rotation, DerivativeFromNonFiniteMatrixThrows) {
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    R(0, 0) = nan;

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B),
        std::invalid_argument
    );

    R(0, 0) = inf;

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B),
        std::invalid_argument
    );
}

TEST(Rotation, DerivativeFromNonFiniteAngulaeVelocityThrows) {
    
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const Eigen::Vector3d omega_B1(nan, -0.5, 0.8);

    const Eigen::Vector3d omega_B2(1.0, inf, 0.8);

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B1),
        std::invalid_argument
    );

    EXPECT_THROW(
        rotationMatrixDerivative(R, omega_B2),
        std::invalid_argument
    );
}