#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>

#include "sac/attitude/Quaternion.hpp"
#include "sac/attitude/Rotation.hpp"

using sac::attitude::AxisAngle;
using sac::attitude::EulerAngles;
using sac::attitude::Quaternion;

using sac::attitude::axisAngleToRotationMatrix;
using sac::attitude::eulerZYXToRotationMatrix;
using sac::attitude::rotationMatrixToEulerZYX;
using sac::attitude::rotationMatrixDerivative;

namespace {
constexpr double kTol = 1e-9;
const double kPi = std::acos(-1.0);
}

// --- Construction and accessors ----------------------------------------------

TEST(Quaternion, ComponentsRoundTrip) {
    const Quaternion q(1.0, 2.0, -3.0, 0.5);

    EXPECT_DOUBLE_EQ(q.q0(), 1.0);
    EXPECT_DOUBLE_EQ(q.q1(), 2.0);
    EXPECT_DOUBLE_EQ(q.q2(), -3.0);
    EXPECT_DOUBLE_EQ(q.q3(), 0.5);

    const Eigen::Vector3d expectedVec(2.0, -3.0, 0.5);
    EXPECT_TRUE(q.vec().isApprox(expectedVec, kTol));

    const Eigen::Vector4d expectedCoeffs(1.0, 2.0, -3.0, 0.5);
    EXPECT_TRUE(q.coeffs().isApprox(expectedCoeffs, kTol));
}

TEST(Quaternion, VectorConstructorMatchesComponentConstructor) {
    const Eigen::Vector4d v(0.1, 0.2, 0.3, 0.4);
    const Quaternion fromVec(v);
    const Quaternion fromComponents(0.1, 0.2, 0.3, 0.4);

    EXPECT_TRUE(fromVec.isApprox(fromComponents, kTol));
}

// --- Identity ----------------------------------------------------------------

TEST(Quaternion, IdentityIsOneZeroZeroZero) {
    const Quaternion id = Quaternion::Identity();

    EXPECT_DOUBLE_EQ(id.q0(), 1.0);
    EXPECT_DOUBLE_EQ(id.q1(), 0.0);
    EXPECT_DOUBLE_EQ(id.q2(), 0.0);
    EXPECT_DOUBLE_EQ(id.q3(), 0.0);
}

TEST(Quaternion, IdentityIsUnit) {
    EXPECT_TRUE(Quaternion::Identity().isUnit());
}

TEST(Quaternion, IdentityIsLeftAndRightMultiplicativeIdentity) {
    const Quaternion q(0.4, -0.1, 0.2, 0.3);  // arbitrary, not necessarily unit
    const Quaternion id = Quaternion::Identity();

    EXPECT_TRUE((id * q).isApprox(q, kTol));
    EXPECT_TRUE((q * id).isApprox(q, kTol));
}

// --- Norm and unit quaternion validation -------------------------------------

TEST(Quaternion, SquaredNormMatchesNormSquared) {
    const Quaternion q(1.0, 2.0, -1.0, 0.5);

    EXPECT_NEAR(q.squaredNorm(), q.norm() * q.norm(), kTol);
    EXPECT_NEAR(q.squaredNorm(), 1.0 + 4.0 + 1.0 + 0.25, kTol);
}

TEST(Quaternion, NormOfUnitQuaternionIsOne) {
    // cos(theta/2), sin(theta/2)*axis for an arbitrary axis/angle: unit by
    // construction (cos^2 + sin^2 * ||axis||^2 = 1 for a unit axis).
    const double theta = 0.9;
    Eigen::Vector3d axis(0.2, -0.4, 0.8);
    axis.normalize();
    const Quaternion q(std::cos(theta / 2.0),
                        std::sin(theta / 2.0) * axis.x(),
                        std::sin(theta / 2.0) * axis.y(),
                        std::sin(theta / 2.0) * axis.z());

    EXPECT_NEAR(q.norm(), 1.0, kTol);
    EXPECT_TRUE(q.isUnit());
}

TEST(Quaternion, NonUnitQuaternionIsNotUnit) {
    const Quaternion q(1.0, 1.0, 0.0, 0.0); // norm = sqrt(2)
    EXPECT_FALSE(q.isUnit());
}

// --- Normalization -----------------------------------------------------------

TEST(Quaternion, NormalizedHasUnitNorm) {
    const Quaternion q(2.0, 0.0, 0.0, 0.0);
    const Quaternion n = q.normalized();

    EXPECT_NEAR(n.norm(), 1.0, kTol);
    EXPECT_TRUE(n.isApprox(Quaternion(1.0, 0.0, 0.0, 0.0), kTol));
}

TEST(Quaternion, NormalizedZeroThrows) {
    const Quaternion zero(0.0, 0.0, 0.0, 0.0);
    EXPECT_THROW(zero.normalized(), std::invalid_argument);
}

TEST(Quaternion, NormalizedNaNThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const Quaternion q(1, nan, 0.0, 0.0);

    EXPECT_THROW(
        q.normalized(),
        std::invalid_argument
    );
}

TEST(Quaternion, NormalizedInfinityThrows) {
    const double inf =
        std::numeric_limits<double>::infinity();

    const Quaternion q(inf, 0.0, 0.0, 0.0);

    EXPECT_THROW(
        q.normalized(),
        std::invalid_argument
    );
}

TEST(Quaternion, NormalizedSmallQuaternion) {
    const Quaternion q1(1e-15, 0.0, 0.0, 0.0);

    EXPECT_TRUE(q1.normalized().isApprox(
        Quaternion::Identity(), kTol));
}

// --- Conjugate ---------------------------------------------------------------

TEST(Quaternion, ConjugateNegatesVectorPartOnly) {
    const Quaternion q(1.0, 2.0, -3.0, 0.5);
    const Quaternion c = q.conjugate();

    EXPECT_DOUBLE_EQ(c.q0(), 1.0);
    EXPECT_DOUBLE_EQ(c.q1(), -2.0);
    EXPECT_DOUBLE_EQ(c.q2(), 3.0);
    EXPECT_DOUBLE_EQ(c.q3(), -0.5);
}

TEST(Quaternion, ConjugateOfNonUnitQuaternionIsDefined) {
    // conjugate() must not require/assume unit norm.
    const Quaternion q(2.0, 4.0, 0.0, 0.0); // norm = sqrt(20), not unit
    const Quaternion c = q.conjugate();

    EXPECT_TRUE(c.isApprox(Quaternion(2.0, -4.0, 0.0, 0.0)));
}

// --- Inverse -----------------------------------------------------------------

TEST(Quaternion, InverseOfUnitQuaternionEqualsConjugate) {
    const double theta = 1.1;
    Eigen::Vector3d axis(0.3, 0.6, -0.1);
    axis.normalize();
    const Quaternion q(std::cos(theta / 2.0),
                        std::sin(theta / 2.0) * axis.x(),
                        std::sin(theta / 2.0) * axis.y(),
                        std::sin(theta / 2.0) * axis.z());

    ASSERT_TRUE(q.isUnit());

    EXPECT_TRUE(q.inverse().isApprox(q.conjugate(), kTol));
}

TEST(Quaternion, InverseNaNThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const Quaternion q(1.0, nan, 0.0, 0.0);

    EXPECT_THROW(q.inverse(), std::invalid_argument);
}

TEST(Quaternion, InverseInfinityThrows) {
    const double inf =
        std::numeric_limits<double>::infinity();

    const Quaternion q(inf, 0.0, 0.0, 0.0);

    EXPECT_THROW(q.inverse(), std::invalid_argument);
}

TEST(Quaternion, InverseSmallQuaternion) {
    const Quaternion q(1e-200, 0.0, 0.0, 0.0);
    const Quaternion qInv = q.inverse();

    EXPECT_TRUE(
        (q * qInv).isApprox(Quaternion::Identity(), kTol)
    );
}

TEST(Quaternion, InverseLargeQuaternion) {
    const Quaternion q(1e200, 0.0, 0.0, 0.0);
    const Quaternion qInv = q.inverse();

    EXPECT_TRUE(
        (q * qInv).isApprox(Quaternion::Identity(), kTol)
    );
}

TEST(Quaternion, InverseOverflowThrows) {
    const Quaternion q(1e-310, 0.0, 0.0, 0.0);

    EXPECT_THROW(q.inverse(), std::overflow_error);
}

TEST(Quaternion, InverseWorksForNonUNitQuaternion) {
    // General property being tested here: q^{-1} is defined via
    // q* / ||q||^2 for ANY non-zero quaternion, not only unit ones, and it
    // is a genuine two-sided inverse under the Hamilton product regardless.
    const Quaternion q(1.0, 2.0, -1.0, 0.5);
    ASSERT_FALSE(q.isUnit());

    const Quaternion qInv = q.inverse();
    const Quaternion identity = Quaternion::Identity();

    EXPECT_TRUE((q * qInv).isApprox(identity, kTol));
    EXPECT_TRUE((qInv * q).isApprox(identity, kTol));
}

TEST(Quaternion, QTimesInverseIsIdentity_UnitCase) {
    // q (x) q^{-1} = 1, explicitly for a unit quaternion too (the case
    // that will matter most once this feeds attitude/control code).
    const double theta = kPi / 3.0;
    Eigen::Vector3d axis(0.0, 0.0, 1.0);
    const Quaternion q(std::cos(theta / 2.0), 0.0, 0.0,
                        std::sin(theta / 2.0) * axis.z());

    const Quaternion result = q * q.inverse();
    EXPECT_TRUE(result.isApprox(Quaternion::Identity(), kTol));
}

TEST(Quaternion, InverseOfZeroThrows) {
    const Quaternion zero(0.0, 0.0, 0.0, 0.0);
    EXPECT_THROW(zero.inverse(), std::invalid_argument);
}

// --- Hamilton product --------------------------------------------------------

TEST(Quaternion, ProductIsNotCommutativeInGeneral) {
    const Quaternion a(0.1, 0.2, 0.3, 0.4);
    const Quaternion b(0.5, -0.1, 0.2, 0.05);

    const Quaternion ab = a * b;
    const Quaternion ba = b * a;

    EXPECT_FALSE(ab.isApprox(ba, kTol));
}

TEST(Quaternion, ProductMatchesHandComputedExample) {
    // Cross-check against an independently computed Hamilton product
    // (verified numerically before writing this test), to catch sign or
    // term-ordering mistakes in the implementation rather than relying
    // only on algebraic identities that could hide a consistent-but-wrong
    // convention.
    const Quaternion a(0.1, 0.2, 0.3, 0.4);
    const Quaternion b(0.5, -0.1, 0.2, 0.05);

    const Quaternion expectedAB(-0.01, 0.025, 0.12, 0.275);
    const Quaternion expectedBA(-0.01, 0.155, 0.22, 0.135);

    EXPECT_TRUE((a * b).isApprox(expectedAB, 1e-6));
    EXPECT_TRUE((b * a).isApprox(expectedBA, 1e-6));
}

TEST(Quaternion, QuaternionCompositionMatchesMatrixComposition) {
    const Quaternion q1 = Quaternion::fromAxisAngle(Eigen::Vector3d(1.0, 0.0, 0.0), 0.7);
    const Quaternion q2 = Quaternion::fromAxisAngle(Eigen::Vector3d(0.0, 0.0, 1.0), 0.9);

    const Eigen::Matrix3d R1 = (q1 * q2).toRotationMatrix();
    const Eigen::Matrix3d R2 = q1.toRotationMatrix() * q2.toRotationMatrix();

    EXPECT_TRUE(R1.isApprox(R2, kTol));
}

// --- Coefficient comparison --------------------------------------------------

TEST(Quaternion, IsApproxTrueForEqualCoefficients) {
    const Quaternion a(1.0, 2.0, 3.0, 4.0);
    const Quaternion b(1.0, 2.0, 3.0, 4.0);

    EXPECT_TRUE(a.isApprox(b, kTol));
}

TEST(Quaternion, IsApproxFalseForDifferentCoefficients) {
    const Quaternion a(1.0, 0.0, 0.0, 0.0);
    const Quaternion b(0.9, 0.1, 0.0, 0.0);

    EXPECT_FALSE(a.isApprox(b, kTol));
}

TEST(Quaternion, IsApproxDoesNotTreatQAndMinusQAsEqual) {
    // isApprox() compares raw coefficients, not equivalent rotations.
    // Use representsSameRotation() for unit-quaternion attitude comparisons.
    const Quaternion q(0.6, 0.2, -0.3, 0.7);
    const Quaternion negQ(-0.6, -0.2, 0.3, -0.7);

    EXPECT_FALSE(q.isApprox(negQ, kTol));
}

// --- Rotation equivalence ----------------------------------------------------

TEST(Quaternion, SameQuaternionRepresentsSameRotation) {
    const Quaternion q(1.0, 0.0, 0.0, 0.0);

    EXPECT_TRUE(q.representsSameRotation(q, kTol));
}

TEST(Quaternion, OppositeQuaternionRepresentsSameRotation) {
    const Quaternion q1(0.5, 0.5, 0.5, 0.5);
    const Quaternion q2(-q1.coeffs());

    EXPECT_TRUE(q1.representsSameRotation(q2, kTol));
}

TEST(Quaternion, DifferentQuaternionRepresentsDifferentRotation) {
    const Quaternion q1(1.0, 0.0, 0.0, 0.0);
    const Quaternion q2(0.5, 0.5, 0.5, 0.5);

    EXPECT_FALSE(q1.representsSameRotation(q2, kTol));
}

TEST(Quaternion, NonUnitQuaternionComparisonThrows) {
    const Quaternion q1(1.0, 2.0, 3.0, 4.0);
    const Quaternion q2(0.5, 0.5, 0.5, 0.5);

    EXPECT_THROW(
        q1.representsSameRotation(q2, kTol),
        std::invalid_argument
    );

    EXPECT_THROW(
        q2.representsSameRotation(q1, kTol),
        std::invalid_argument
    );
}

TEST(Quaternion, InvalidRotationToleranceThrows) {
    const Quaternion q(1.0, 0.0, 0.0, 0.0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        q.representsSameRotation(q, nan),
        std::invalid_argument
    );

    EXPECT_THROW(
        q.representsSameRotation(q, inf),
        std::invalid_argument
    );

    EXPECT_THROW(
        q.representsSameRotation(q, -kTol),
        std::invalid_argument
    );
}

// --- Axis-angle to quaternion ------------------------------------------------

TEST(Quaternion, FromAxisAngleIsAlwaysUnitNorm) {
    // True for any finite angle, since q0 = cos(angle / 2), qv=u*sin(angle/2)
    // with ||u|| = 1 gives cos^2 + sin^2 = 1 regardless of the angle's value.
    for (double angle : {0.0, 2.0 * kPi, -3.5, 10.0}) {
        const Quaternion q =
            Quaternion::fromAxisAngle(Eigen::Vector3d(1.0, 2.0, 3.0), angle);
        EXPECT_NEAR(q.norm(), 1.0, kTol) << "angle = " << angle;
    }
}

TEST(Quaternion, FromAxisAngleDoesNotRequirePreNormalizedAxis) {
    const double angle = 0.9;
    const Quaternion q1 =
        Quaternion::fromAxisAngle(Eigen::Vector3d(0.0, 0.0, 2.0), angle);
    const Quaternion q2 =
        Quaternion::fromAxisAngle(Eigen::Vector3d(0.0, 0.0, 0.5), angle);

    EXPECT_TRUE(q1.isApprox(q2, kTol));
}

TEST(Quaternion, FromAxisAngleZeroAxisThrows) {
    EXPECT_THROW(
        Quaternion::fromAxisAngle(Eigen::Vector3d::Zero(), 1.0),
        std::invalid_argument
    );
}

TEST(Quaternion, NonFiniteAxisThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector3d axis(nan, 0.0, 1.0);

    EXPECT_THROW(
        Quaternion::fromAxisAngle(axis, 1.0),
        std::invalid_argument
    );
}

TEST(Quaternion, NonFiniteAngleThrows) {
    const double angle =
        std::numeric_limits<double>::infinity();

    const Eigen::Vector3d axis(0.0, 0.0, 1.0);

    EXPECT_THROW(
        Quaternion::fromAxisAngle(axis, angle),
        std::invalid_argument
    );
}

TEST(Quaternion, SmallAxisProducesSameRotation) {
    const double angle = 0.9;
    const Quaternion R1 =
        Quaternion::fromAxisAngle(Eigen::Vector3d(0.0, 0.0, 1.0), angle);
    const Quaternion R2 =
        Quaternion::fromAxisAngle(Eigen::Vector3d(0.0, 0.0, 1e-11), angle);

    EXPECT_TRUE(R1.isApprox(R2, kTol));
}

// --- Quaternion to rotation matrix -------------------------------------------

TEST(Quaternion, ToRotationMatrixOnNonUnitThrows) {
    const Quaternion q(1.0, 1.0, 0.0, 0.0); // norm = sqrt(2)
    ASSERT_FALSE(q.isUnit());

    EXPECT_THROW(q.toRotationMatrix(), std::invalid_argument);
}

TEST(Quaternion, NearUnitQuaternionProducesValidRotation) {
    const Quaternion q(0.0, 1.0 + 9e-10, 0.0, 0.0);

    ASSERT_TRUE(q.isUnit());

    const Eigen::Matrix3d R = q.toRotationMatrix();

    EXPECT_TRUE(
        (R.transpose() * R).isApprox(
            Eigen::Matrix3d::Identity(), kTol)
    );

    EXPECT_NEAR(R.determinant(), 1.0, kTol);
}

// --- Cross-validation against Rodrigues --------------------------------------
// Compare the quaternion route with Rodrigues' formula.

TEST(QuaternionRotationMatrixCrossCheck, Identity) {
    const Eigen::Vector3d axis(0.4, -1.1, 2.0); // direction irrelevant at angle 0
    const double angle = 0.0;

    const Eigen::Matrix3d viaQuaternion =
        Quaternion::fromAxisAngle(axis, angle).toRotationMatrix();
    const Eigen::Matrix3d viaRodrigues = axisAngleToRotationMatrix(axis, angle);

    EXPECT_TRUE(viaQuaternion.isApprox(viaRodrigues, kTol));
    EXPECT_TRUE(viaQuaternion.isApprox(Eigen::Matrix3d::Identity(), kTol));
}

TEST(QuaternionRotationMatrixCrossCheck, NinetyDegAboutX) {
    const Eigen::Vector3d axis(1.0, 0.0, 0.0);
    const double angle = kPi / 2.0;

    const Eigen::Matrix3d viaQuaternion =
        Quaternion::fromAxisAngle(axis, angle).toRotationMatrix();
    const Eigen::Matrix3d viaRodrigues = axisAngleToRotationMatrix(axis, angle);

    EXPECT_TRUE(viaQuaternion.isApprox(viaRodrigues, kTol));
}

TEST(QuaternionRotationMatrixCrossCheck, NinetyDegAboutZ) {
    const Eigen::Vector3d axis(0.0, 0.0, 1.0);
    const double angle = kPi / 2.0;

    const Eigen::Matrix3d viaQuaternion =
        Quaternion::fromAxisAngle(axis, angle).toRotationMatrix();
    const Eigen::Matrix3d viaRodrigues = axisAngleToRotationMatrix(axis, angle);

    EXPECT_TRUE(viaQuaternion.isApprox(viaRodrigues, kTol));
}

TEST(QuaternionRotationMatrixCrossCheck, ArbitraryNormalizedAxis) {
    Eigen::Vector3d axis(0.3, -0.6, 0.74);
    axis.normalize();
    const double angle = 1.234;

    const Eigen::Matrix3d viaQuaternion =
        Quaternion::fromAxisAngle(axis, angle).toRotationMatrix();
    const Eigen::Matrix3d viaRodrigues = axisAngleToRotationMatrix(axis, angle);

    EXPECT_TRUE(viaQuaternion.isApprox(viaRodrigues, kTol));
}

TEST(QuaternionRotationMatrixCrossCheck, QAndNegQGiveExactlySameRotationMatrix) {
    const Eigen::Vector3d axis(0.2, 0.5, 0.8);
    const double angle = 0.77;

    const Quaternion q = Quaternion::fromAxisAngle(axis, angle);
    const Quaternion negQ(-q.q0(), -q.q1(), -q.q2(), -q.q3());

    // Sanity: negQ is a different set of coefficients...
    EXPECT_FALSE(q.isApprox(negQ, kTol));
    // ...but represents the exact same rotation (double cover).
    EXPECT_TRUE(q.toRotationMatrix().isApprox(negQ.toRotationMatrix(), kTol));

    // And both still agree with the independent Rodrigues computation.
    const Eigen::Matrix3d viaRodrigues = axisAngleToRotationMatrix(axis, angle);
    EXPECT_TRUE(q.toRotationMatrix().isApprox(viaRodrigues, kTol));
    EXPECT_TRUE(negQ.toRotationMatrix().isApprox(viaRodrigues, kTol));
}

// --- Quaternion to axis-angle ------------------------------------------------

TEST(Quaternion, ToAxisAngleOnNonUnitThrows) {
    const Quaternion q(1.0, 1.0, 0.0, 0.0); // norm = sqrt(2)
    ASSERT_FALSE(q.isUnit());

    EXPECT_THROW(q.toAxisAngle(), std::invalid_argument);
}

TEST(Quaternion, ToAxisAngleIdentity) {
    const AxisAngle result = Quaternion::Identity().toAxisAngle();

    EXPECT_NEAR(result.angle, 0.0, kTol);
    EXPECT_TRUE(result.axis.isApprox(Eigen::Vector3d(1.0, 0.0, 0.0), kTol));
}

TEST(Quaternion, ToAxisAngleIdentityAngleIsCanonicalRange) {
    const AxisAngle result = Quaternion::Identity().toAxisAngle();
    EXPECT_GE(result.angle, 0.0);
    EXPECT_LE(result.angle, kPi);
}

TEST(Quaternion, ToAxisAngleNinetyDegAboutX) {
    const Eigen::Vector3d axisIn(1.0, 0.0, 0.0);
    const double angleIn = kPi / 2.0;

    const AxisAngle result =
        Quaternion::fromAxisAngle(axisIn, angleIn).toAxisAngle();

    EXPECT_NEAR(result.angle, angleIn, kTol);
    EXPECT_TRUE(result.axis.isApprox(axisIn, kTol));
}

TEST(Quaternion, ToAxisAngleNinetyDegAboutZ) {
    const Eigen::Vector3d axisIn(0.0, 0.0, 1.0);
    const double angleIn = kPi / 2.0;

    const AxisAngle result =
        Quaternion::fromAxisAngle(axisIn, angleIn).toAxisAngle();

    EXPECT_NEAR(result.angle, angleIn, kTol);
    EXPECT_TRUE(result.axis.isApprox(axisIn, kTol));
}

TEST(Quaternion, ToAxisAngleArbitraryAxis) {
    Eigen::Vector3d axisIn(0.3, -0.6, 0.74);
    axisIn.normalize();
    const double angleIn = 1.234;

    const AxisAngle result =
        Quaternion::fromAxisAngle(axisIn, angleIn).toAxisAngle();

    EXPECT_NEAR(result.angle, angleIn, kTol);
    EXPECT_TRUE(result.axis.isApprox(axisIn, kTol));
    EXPECT_GE(result.angle, 0.0);
    EXPECT_LE(result.angle, kPi);
}

TEST(Quaternion, ToAxisAngleQAndNegQGiveIdenticalCanonicalResult) {
    const Eigen::Vector3d axisIn(0.2, 0.5, 0.8);
    const double angleIn = 0.77;

    const Quaternion q = Quaternion::fromAxisAngle(axisIn, angleIn);
    const Quaternion negQ(-q.q0(), -q.q1(), -q.q2(), -q.q3());
    ASSERT_FALSE(q.isApprox(negQ, kTol)); // different coefficients...

    const AxisAngle fromQ = q.toAxisAngle();
    const AxisAngle fromNegQ = negQ.toAxisAngle();

    // For this non-singular angle, both signs yield the same axis-angle pair.
    EXPECT_NEAR(fromQ.angle, fromNegQ.angle, kTol);
    EXPECT_TRUE(fromQ.axis.isApprox(fromNegQ.axis, kTol));
}

TEST(Quaternion, ToAxisAngleNearPiIsWellConditioned) {
    // Near pi, sin(angle/2) is close to one, so axis recovery is
    // well-conditioned even though the axis sign is ambiguous at pi.
    const Eigen::Vector3d axisIn(0.2, 0.4, 0.9);
    const double angleIn = kPi - 1e-7;

    const AxisAngle result =
        Quaternion::fromAxisAngle(axisIn, angleIn).toAxisAngle();

    EXPECT_NEAR(result.angle, angleIn, 1e-6);
    Eigen::Vector3d axisInNormalized = axisIn;
    axisInNormalized.normalize();
    EXPECT_TRUE(result.axis.isApprox(axisInNormalized, 1e-6));
}

TEST(Quaternion, ToAxisAngleRoundTripMatchesRotationMatrix) {
    // Compare rotations rather than raw quaternion coefficients.
    Eigen::Vector3d axisIn(-0.4, 0.1, 0.9);
    axisIn.normalize();
    const double angleIn = 2.0;

    const Quaternion qOriginal = Quaternion::fromAxisAngle(axisIn, angleIn);
    const AxisAngle recovered = qOriginal.toAxisAngle();
    const Quaternion qRoundTrip =
        Quaternion::fromAxisAngle(recovered.axis, recovered.angle);

    EXPECT_TRUE(qOriginal.toRotationMatrix().isApprox(
        qRoundTrip.toRotationMatrix(), kTol));

    // And the recovered matrix still agrees with the independent
    // Rodrigues computation from the ORIGINAL axis/angle.
    const Eigen::Matrix3d viaRodrigues =
        axisAngleToRotationMatrix(axisIn, angleIn);
    EXPECT_TRUE(qRoundTrip.toRotationMatrix().isApprox(viaRodrigues, kTol));
}

TEST(Quaternion, ToAxisAnglePreservesSmallAngle) {
    const double angle = 1e-12;
    const Eigen::Vector3d axis(0.0, 0.0, 1.0);

    const Quaternion q = Quaternion::fromAxisAngle(axis, angle);
    const AxisAngle result = q.toAxisAngle();

    EXPECT_NEAR(result.angle, angle, 1e-15);
    EXPECT_TRUE(result.axis.isApprox(axis, kTol));
}

// --- Rotation matrix to quaternion -------------------------------------------

TEST(Quaternion, FromRotationMatrixIdentity) {
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();

    const Quaternion q = Quaternion::fromRotationMatrix(R);

    EXPECT_TRUE(q.isApprox(Quaternion::Identity(), kTol));
}

TEST(Quaternion, FromRotationMatrixRoundTrip) {
    const Eigen::Matrix3d R1 = axisAngleToRotationMatrix(Eigen::Vector3d(1.0, 2.0, 3.0), 0.9);

    const Quaternion q = Quaternion::fromRotationMatrix(R1);

    ASSERT_TRUE(q.isUnit(kTol));

    const Eigen::Matrix3d R2 = q.toRotationMatrix();

    EXPECT_TRUE(R2.isApprox(R1, kTol));
}

TEST(Quaternion, FromRotationMatrixNearPiAllAxes) {
    const double angle = std::acos(-1.0) - 1e-10;

    for (int i = 0; i < 3; ++i) {
        const Eigen::Vector3d axis = Eigen::Vector3d::Unit(i);

        const Eigen::Matrix3d R1 =
            axisAngleToRotationMatrix(axis, angle);

        const Quaternion q =
            Quaternion::fromRotationMatrix(R1);

        ASSERT_TRUE(q.isUnit(kTol));

        EXPECT_TRUE(q.toRotationMatrix().isApprox(R1, kTol));
    }
}

TEST(Quaternion, FromNonOrthogonalMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    R(0, 0) = 2.0;
    R(1, 1) = 0.5;

    EXPECT_THROW(
        Quaternion::fromRotationMatrix(R),
        std::invalid_argument
    );
}

TEST(Quaternion, FromReflectionMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    R(0, 0) = -1.0;

    EXPECT_THROW(
        Quaternion::fromRotationMatrix(R),
        std::invalid_argument
    );
}

TEST(Quaternion, FromNonFiniteMatrixThrows) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    R(0, 0) = nan;

    EXPECT_THROW(
        Quaternion::fromRotationMatrix(R),
        std::invalid_argument
    );

    R(0, 0) = inf;

    EXPECT_THROW(
        Quaternion::fromRotationMatrix(R),
        std::invalid_argument
    );
}

TEST(Quaternion, QuaternionRotationMatrixRoundTrip) {
    const Quaternion q1 = Quaternion::fromAxisAngle(Eigen::Vector3d(1.0, 2.0, 3.0), 4.5);

    const Eigen::Matrix3d R = q1.toRotationMatrix();

    const Quaternion q2 = Quaternion::fromRotationMatrix(R);

    EXPECT_TRUE(q1.representsSameRotation(q2, kTol));
}

// --- derivative() ------------------------------------------------------------

TEST(Quaternion, ZeroAngularVelocityProducesZeroDerivative) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();

    EXPECT_NEAR(q.derivative(omega_B).norm(), 0.0, kTol);
}

TEST(Quaternion, DerivativeAtIdentity) {
    const Quaternion q(1.0, 0.0, 0.0, 0.0);
    const Eigen::Vector3d omega_B(0.0, 0.0, 2.0);

    const Quaternion expected(0.0, 0.0, 0.0, -1.0);

    EXPECT_TRUE(q.derivative(omega_B).isApprox(expected, kTol));
}

TEST(Quaternion, DerivativeIsOrthogonalToQuaternion) {
    const Quaternion q = Quaternion(2.0, -0.5, 0.0, 0.0).normalized();
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    
    const double result = q.coeffs().dot(q.derivative(omega_B).coeffs());
    EXPECT_NEAR(result, 0.0, kTol);
}

TEST(Quaternion, DerivativeNormMatchesHalfAngularSpeed) {
    const Quaternion q = Quaternion(2.0, -0.5, 0.0, 0.0).normalized();
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);

    const double q_dot_norm = q.derivative(omega_B).norm();
    const double half_omega_B_norm = omega_B.stableNorm() / 2;
    
    EXPECT_NEAR(q_dot_norm, half_omega_B_norm , kTol);
}

TEST(Quaternion, DerivativeMatchesFiniteDifference) {
    const double h = 1e-6;
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    const Eigen::Vector3d u = omega_B.normalized();

    const Quaternion q_p = Quaternion::fromAxisAngle(u,-omega_B.norm() * h)* q;
    const Quaternion q_m = Quaternion::fromAxisAngle(u, omega_B.norm() * h)* q;

    const Quaternion q_dot = q.derivative(omega_B);
    const Quaternion q_num_dot = Quaternion((q_p.coeffs()- q_m.coeffs()) / (2 * h));

    EXPECT_TRUE(q_num_dot.isApprox(q_dot, 1e-8));
}

TEST(Quaternion, DerivativeFromNonUnitQuaternionThrows) {
    const Quaternion q = Quaternion(2.0, -0.5, 0.0, 0.0);
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);

    EXPECT_THROW(
        q.derivative(omega_B),
        std::invalid_argument
    );
}


TEST(Quaternion, DerivativeFromNonFiniteAngularVelocityThrows) {
    
    const Quaternion q = Quaternion::Identity();

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const Eigen::Vector3d omega_B1(nan, -0.5, 0.8);

    const Eigen::Vector3d omega_B2(1.0, inf, 0.8);

    EXPECT_THROW(
        q.derivative(omega_B1),
        std::invalid_argument
    );

    EXPECT_THROW(
        q.derivative(omega_B2),
        std::invalid_argument
    );
}

TEST(Quaternion, QuaternionAndMatrixDerivativesAreConsistent) {
    const double h = 1e-6;
    const Quaternion q = Quaternion(2.0, -0.5, 3.0, -5.0).normalized();
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    
    const Quaternion q_dot = q.derivative(omega_B);

    const Quaternion q_p = 
        Quaternion(q.coeffs() + h * q_dot.coeffs()).normalized();
    const Quaternion q_m = 
        Quaternion(q.coeffs() - h * q_dot.coeffs()).normalized();

    const Eigen::Matrix3d R_dot = rotationMatrixDerivative(q.toRotationMatrix(), omega_B);

    const Eigen::Matrix3d R_num_dot = (q_p.toRotationMatrix() - q_m.toRotationMatrix()) / (2 * h);

    EXPECT_TRUE(R_dot.isApprox(R_num_dot, 1e-8));


}

// --- propagateConstantRate() ------------------------------------------------

TEST(Quaternion, ZeroAngularVelocityPreservesAttitude) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);

    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();
    const double dt = 5.4;

    EXPECT_TRUE(q.isApprox(q.propagateConstantRate(omega_B, dt), kTol));
}

TEST(Quaternion, ZeroTimeStepPreservesAttitude) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);

    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    const double dt = 0.0;

    EXPECT_TRUE(q.isApprox(q.propagateConstantRate(omega_B, dt), kTol));
}

TEST(Quaternion, ConstantRateProducesExpectedRotation) {
    const Quaternion q = Quaternion::Identity();
    const Eigen::Vector3d omega_B(0.0, 0.0, 2.0);
    const double dt = std::acos(-1.0) / 4.0;

    const Quaternion expected = Quaternion(1.0 / std::sqrt(2.0) , 0.0, 0.0, - 1.0 / std::sqrt(2.0));

    const Quaternion result = q.propagateConstantRate(omega_B, dt);

    EXPECT_TRUE(result.isUnit(kTol));
    EXPECT_TRUE(result.isApprox(expected, kTol));
}

TEST(Quaternion, ConstantRatePropagationMatchesMatrixRotation) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    const double dt = 2.3;

    const Eigen::Matrix3d R_dt = q.propagateConstantRate(omega_B, dt).toRotationMatrix();

    const Eigen::Matrix3d R = q.toRotationMatrix();

    const Eigen::Matrix3d R_axis = axisAngleToRotationMatrix(omega_B.normalized(), -omega_B.stableNorm() * dt);

    const Eigen::Matrix3d R_comp = R_axis * R;

    EXPECT_TRUE(R_dt.isApprox(R_comp, kTol));
}

TEST(Quaternion, ConstantRatePropagationIsComposable) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);
    
    const Quaternion q_single = q.propagateConstantRate(omega_B, 5.0);
    const Quaternion q_double = q.propagateConstantRate(omega_B, 2.0).propagateConstantRate(omega_B, 3.0);

    EXPECT_TRUE(q_single.isApprox(q_double, kTol));
    EXPECT_TRUE(q_single.isUnit(kTol));
    EXPECT_TRUE(q_double.isUnit(kTol));
}

TEST(Quaternion, ConstantRatePropagationIsReversible) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);

    const Quaternion q_prop = q.propagateConstantRate(omega_B, 2.3).propagateConstantRate(omega_B, -2.3);

    EXPECT_TRUE(q_prop.isApprox(q, kTol));
}

TEST(Quaternion, PropagationFromNonUnitQuaternionThrows) {
    const Quaternion q(2.0, -0.5, 0.0, 0.0);
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);

    EXPECT_THROW(
        q.propagateConstantRate(omega_B, 2.0),
        std::invalid_argument
    );
}

TEST(Quaternion, PropagationFromNonFiniteAngularVelocityThrows) {
    const Quaternion q = Quaternion::Identity();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Vector3d omega_B1(nan, -0.5, 0.8);
    const Eigen::Vector3d omega_B2(0.3, inf, 0.8);

    EXPECT_THROW(
        q.propagateConstantRate(omega_B1, 2.0),
        std::invalid_argument
    );

    EXPECT_THROW(
        q.propagateConstantRate(omega_B2, 2.0),
        std::invalid_argument
    );
}

TEST(Quaternion, PropagationFromNonFiniteTimeStepThrows) {
    const Quaternion q = Quaternion::Identity();
    const Eigen::Vector3d omega_B(0.3, -0.5, 0.8);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        q.propagateConstantRate(omega_B, nan),
        std::invalid_argument
    );

    EXPECT_THROW(
        q.propagateConstantRate(omega_B, inf),
        std::invalid_argument
    );
}

TEST(Quaternion, PropagationFromOverflowingAngularSpeedThrows) {
    const Quaternion q = Quaternion::Identity();
    const double max = std::numeric_limits<double>::max();

    const Eigen::Vector3d omega_B(max, max, max);

    EXPECT_THROW(
        q.propagateConstantRate(omega_B, 2.0),
        std::invalid_argument
    );
}