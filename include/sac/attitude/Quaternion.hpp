#pragma once

#include <Eigen/Dense>

namespace sac::attitude {


// Output of Quaternion : toAxisAngle(): the canonical axis-angle pair for a
// unit quaternion, with 0 <= angle <= pi (see toAxisAngle() for exactly
// what "canonical" means and why that range is always achievable).
struct AxisAngle {
    Eigen::Vector3d axis;
    double angle;
};

// Scalar first quaternion q = [q0, q1, q2, q3] = [q0, qv],
// Hamilton convention, consistent with docs/conventions.md
//
// Immutable: every operation returns a new Quaternion; nothing is mutated
// in place (mirrors how Rotation.cpp always returns Eigne::Matrix3d by
// value)
//
// The constructor does NOT enforce unit norm. A Quaternion can hold any
// 4-vector (useful for differences, intermediate interpolation results,
// etc.); operations that require unit norm as precondition document that 
// requirement instead of enforcing it silently.
//
// Quaternion kinematics and arithmetic operators for time
// integration will be introduced in subsequent milestones.

class Quaternion {
public:
    // --- construction ---------------------------------------------------

    // Raw component constructor, scalar-first: q0 is the scalar part.
    Quaternion(double q0, double q1, double q2, double q3);

    // From an Eigen::Vector4d already in [q0, q1, q2, q3] order.
    explicit Quaternion(const Eigen::Vector4d& q);

    // The multiplicative identity: [1, 0, 0, 0] (zero rotation).
    static Quaternion Identity();

    // Builds the unit quatenrion representing an ACTIVE rotation of 
    // 'angle' radians about 'axis', following the same right-hand-rule
    // conventions as axisAngleToRotationMatrix() in Rotation.hpp:
    //
    //  q0 = cos(angle/2)
    //  qv = normalize(axis) * sin(angle/2)
    //
    // 'axis' does not need to be pre-normalized (normalized internally),
    // mirroring axisAngleToRotationMatrix(). Throws std::invalid_argument if 'axis'
    // is (numerically) the zero vector. The result always ahs unit norm
    // by construction, for any finite 'angle'.
    //
    // This is the same quaternion whose toRotationMatrix() reproduces
    // axisAnlgleToRotationMatrix(axis, angle) exactly (see test_quaternion.cpp) - NOT
    // q_BI from docs/conventions.md, which is the quaternion's conjugate.
    static Quaternion fromAxisAngle(const Eigen::Vector3d& axis,
                                     double angle);
    
    // Converts a rotation matrix in SO(3) to a unit quaternion.
    // Throws std::invalid_argument if the matrix is not a valid rotation.   
    static Quaternion fromRotationMatrix(const Eigen::Matrix3d& R
    );

    // --- accessors -------------------------------------------------------

    double q0() const; // scalar part
    double q1() const;
    double q2() const;
    double q3() const;

    // Vector part (q1, q2, q3), i.e. qv
    Eigen::Vector3d vec() const;

    // All components as [q0, q1, q2, q3]
    Eigen::Vector4d coeffs() const;

    // --- core operations --------------------------------------------------

    // q0^2 + q1^2 + q2^2 + q3^2. Cheaper than norm() when only used for
    // comparisons (avoids the sqrt); norm() is defined in terms of this.
    double squaredNorm() const;

    // Euclidean norm sqrt(squaredNorm()).
    double norm() const;

    // True if norm() is within 'tol' of 1.
    bool isUnit(double tol = 1e-9) const;

    // Returns q / norm(). Throws std::invalid_argument if norm() is
    // (numerically) zero - never returns NaNs silently.
    Quaternion normalized() const;

    // [q0, -qv]. Defined for any quaternion, unit or not.
    Quaternion conjugate() const;

    // General formula: q* / ||q||^2/ Defined for any non-zero quaternion,
    // not just unit ones (the class does not restrict itself to unit
    // quaternions, so this operation shouldn't either). For a unit
    // quaternion this reduces to conjugate(), i.e. q^{-1} = q*, but that
    // is a property to verify in tests, not something inverse() assumes.
    // Throws std::invalid_argument if norm() is (numerically) zero.
    Quaternion inverse() const;

    // Hamilton product: this ⊗ other. NOT commutative.
    Quaternion operator*(const Quaternion& other) const;
    
    // --- conversion ------------------------------------------------------

    // Converts this quaternion to the (active) rotatio  matrix it
    // represents, via the sandwich-product formula consistent with
    // docs/conventions.md's Hamilton, scalar-first convention/
    //
    //  R = I + 2*q0[qv]_x + 2*[qv]_x^2
    //
    // Requires isUnit(): throws std::invalid_argument if the quaternion is
    // not (numerically) unit norm. This is hard precondition, unlike
    // conjugate()/inverse(): the formula only yields an orthogonal,
    // det=1 matrix ||q|| = 1 - for any other norm the result is not
    // a rotation at all (verified numerically before writing this), so
    // there is no sensible "best effort" behaviour to fall back to.
    //
    // By construction, q and -q amways produce the exact same matrix
    // (the double-cover property): R is quadrate in q's coefficients.
    Eigen::Matrix3d toRotationMatrix() const;

    // Converts this quaternion to an axis-angle representation
    // of the same rotation as toRotationMatrix().
    //
    // Requires isUnit(): throws std::invalid_argument if the
    // quaternion does not have approximately unit norm.
    //
    // The returned angle lies in [0, pi]. The quaternion sign
    // is flipped internally if q0 < 0.
    //
    // The angle is recovered using:
    //   angle = 2 * atan2(||qv||, q0)
    // which preserves accuracy near zero rotation.
    //
    // The rotation axis is recovered as:
    //   axis = qv / ||qv||
    //
    // Special cases:
    // - Identity rotation: the axis is undefined. By convention,
    //   returns axis = (1, 0, 0) and angle = 0.
    // - Rotation by pi: axis recovery is well-conditioned,
    //   but axis and -axis represent the same rotation.
        AxisAngle toAxisAngle() const;
    
    // --- comparison ------------------------------------------------------

    // Tests whether two quaternion coefficient vectors are numerically
    // equal, componetwise, within 'tol'. This is a raw coefficient
    // comparison: it does NOT account for the double-cover property
    // (q and -q representing the same rotation). 
    // Compares quaternion coefficients within the given tolerance.
    // Does not account for the double-cover property.
    // Use representsSameRotation() to compare attitudes.
    
    bool isApprox(const Quaternion& other, double tol = 1e-9) const;

    // Compares the rotation represented by two unit quaternions.
    // Accounts for the double-cover property: q and -q represent
    // the same rotation.
    // tol is finite, non-negative coefficient-distance tolerance.
    // Throws std::invalid_argument for invalid inputs.

    bool representsSameRotation(const Quaternion& other, double tol = 1e-9) const;

    Quaternion derivative(const Eigen::Vector3d& omega_B) const;

    Quaternion propagateConstantRate(const Eigen::Vector3d& omega_B, double dt) const;

private:
    Eigen::Vector4d q_; // [q0, q1, q2, q3]

};





} // namespace sac::attitude



