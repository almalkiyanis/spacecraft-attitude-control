#include "sac/attitude/Quaternion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "sac/attitude/Rotation.hpp" // reuses skew() for toRtationMatrix()

namespace sac::attitude {

// --- construction ------------------------------------------------------------------

Quaternion::Quaternion(double q0, double q1, double q2, double q3)
    : q_(q0, q1, q2, q3) {}

Quaternion::Quaternion(const Eigen::Vector4d& q) : q_(q) {}

Quaternion Quaternion::Identity() {
    return Quaternion(1.0, 0.0, 0.0, 0.0);
}

Quaternion Quaternion::fromAxisAngle(const Eigen::Vector3d& axis, double angle) {
    if (!axis.allFinite() || !std::isfinite(angle)) {
        throw std::invalid_argument(
            "Quaternion::fromAxisAngle(): axis and angle need to be finite");
    }

    const double axisNorm = axis.stableNorm();
    if (axisNorm == 0.0 || !std::isfinite(axisNorm)) {
        throw std::invalid_argument(
            "Quaternion::fromAxisAngle(): axis norm must be finite and non-zero.");
    }

    // Normalizing here (instead of requiring a pre-normalized unit vector)
    // mirrors axisAngleToRotationMatrix() in Rotation.cpp
    const Eigen::Vector3d u = axis / axisNorm;
    const double halfAngle = angle / 2.0;
    const Eigen::Vector3d qv = std::sin(halfAngle) * u;

    return Quaternion(std::cos(halfAngle), qv.x(), qv.y(), qv.z());

}

// --- accessors ---------------------------------------------------------------------

double Quaternion::q0() const { return q_(0); }
double Quaternion::q1() const { return q_(1); }
double Quaternion::q2() const { return q_(2); }
double Quaternion::q3() const { return q_(3); }

Eigen::Vector3d  Quaternion::vec() const {
    return q_.tail<3>();
}

Eigen::Vector4d Quaternion::coeffs() const {
    return q_;
}

// --- core operations ----------------------------------------------------------------

double Quaternion::squaredNorm() const {
    return q_.squaredNorm();
}

double Quaternion::norm() const {
    return q_.norm();
}

bool Quaternion::isUnit(double tol) const {
    return std::abs(norm() - 1.0) <= tol;
}

Quaternion Quaternion::normalized() const {
     if (!q_.allFinite()) {
        throw std::invalid_argument(
            "Quaternion::normalized(): quaternion components must be finite numbers");
    }

    const double n = q_.stableNorm();

    if (n == 0.0 || !std::isfinite(n)) {
        throw std::invalid_argument(
            "Quaternion::normalized(): quaternion has "
            "zero or not-finite norm; cannot normalize.");
    } 
    return Quaternion(q_ / n);
}

Quaternion Quaternion::conjugate() const {
    //[q0, -qv] Defined for any quaternion, unit or not.
    return Quaternion(q0(), -q1(), -q2(), -q3());
}

Quaternion Quaternion::inverse() const {
    
    // General formula: q^{-1} = (1 / ||q||)(q* / ||q||). For a unit quaternion this
    // reduces to conjugate() (verified in tests), but the formula here
    // does not assume unit norm.
    
    if (!q_.allFinite()) {
        throw std::invalid_argument(
            "Quaternion::inverse(): quaternion components must be finite numbers");
    }

    const double n = q_.stableNorm();

    if (n == 0.0 || !std::isfinite(n)) {
        throw std::invalid_argument(
            "Quaternion::inverse(): quaternion has "
            "zero or not-finite norm; cannot normalize.");
    } 

    const Eigen::Vector4d conjCoeffs =
        conjugate().coeffs();
    
    const Eigen::Vector4d unitConj = conjCoeffs / n;
    const Eigen::Vector4d result = unitConj / n;

    if(!result.allFinite()) {
        throw std::overflow_error(
            "Quaternion::inverse(): Inverse is not finite.");
    }


    return Quaternion(result);    
}

Quaternion Quaternion::operator*(const Quaternion& other) const {
    //  Hamilton product: (a0, av)  ⊗ (b0, bv)
    //    = (a0*b0 - av.bv, a0*bv + b0.av + av x bv)
    const double a0 = q0();
    const Eigen::Vector3d av = vec();
    const double b0 = other.q0();
    const Eigen::Vector3d bv = other.vec();

    const double resultScalar = a0*b0 - av.dot(bv);
    const Eigen::Vector3d resultVec = a0*bv + b0*av + av.cross(bv);

    return Quaternion(resultScalar, resultVec.x(), resultVec.y(),
                        resultVec.z());
}

// --- conversion -------------------------------------------------------------------

Eigen::Matrix3d Quaternion::toRotationMatrix() const {
    if (!isUnit()) {
        throw std::invalid_argument(
            "Quaternion::toRotationMatrix(): quaternion must be unit norm "
            "(the formula only yields a valid rotation matrix when "
            "||q|| = 1; verified numerically that a non-unit q does not "
            "even give an orthogonal matrix()."
        );
    }

    const Quaternion qUnit = normalized();

    const double q0Val = qUnit.q0();
    const Eigen::Vector3d qv = qUnit.vec();
    const Eigen::Matrix3d K = skew(qv);

    // R = I + 2*q0*[qv]_x + 2*[qv]_x^2 (docs/conventions.md).
    return Eigen::Matrix3d::Identity() + 2.0 * q0Val * K + 2.0 * (K * K);
}

AxisAngle Quaternion::toAxisAngle() const { 
    if (!isUnit()) {
        throw std::invalid_argument(
            "Quaternion::toAxisAngle(): quaternion must be unit norm");
    }

    // Canonicaliza to q0 >= 0 so the recovered angle lands in [0, pi]
    // (q and -q represent the same rotation, so this loses nothing).
    const bool needsFlip = q0() < 0.0;
    const double q0Val = needsFlip ? -q0() : q0();
    const Eigen::Vector3d qv = needsFlip ? -vec() : vec();

    const double qvNorm =qv.stableNorm();
    if (qvNorm == 0.0) {
        // Identity case: the vector part is zero, so the axis
        // is mathematically undefined. Convention: (1, 0 , 0), angle 0.
        return AxisAngle{Eigen::Vector3d(1.0, 0.0, 0.0), 0.0};
    }

    // atan2 preserves accuracy for small rotation angles.
    const double angle = 2.0 * std::atan2(qvNorm, q0Val);

    // axis = qv / sin(angle/2), but ||qv|| already equals sin(angle/2)
    // for a unit quaternion -- reusing it avoids an independent,
    // inconsistently-rounded recomputation of the same quantity.
    const Eigen::Vector3d axis = qv / qvNorm;

    return AxisAngle{axis, angle};    
}

Quaternion Quaternion::fromRotationMatrix(const Eigen::Matrix3d& R) {
    constexpr double kTol = 1e-9;

    // Validate that R belongs approximately to SO(3).
    if (!R.allFinite() ||
        !(R.transpose() * R).isApprox(
            Eigen::Matrix3d::Identity(), kTol) ||
        std::abs(R.determinant() - 1.0) > kTol)
    {
        throw std::invalid_argument(
            "Quaternion::fromRotationMatrix(): "
            "input matrix must belong to SO(3).");
    }

    // Squared quaternion components.
    const double trace = R.trace();

    Eigen::Vector4d squared;
    squared << 1.0 + trace,
               1.0 + 2.0 * R(0, 0) - trace,
               1.0 + 2.0 * R(1, 1) - trace,
               1.0 + 2.0 * R(2, 2) - trace;

    squared *= 0.25;

    // Select the largest squared component.
    Eigen::Index dominant;
    squared.maxCoeff(&dominant);

    double q0, q1, q2, q3;

    switch (dominant) {

        case 0:
            q0 = std::sqrt(squared(0));
            q1 = (R(2, 1) - R(1, 2)) / (4.0 * q0);
            q2 = (R(0, 2) - R(2, 0)) / (4.0 * q0);
            q3 = (R(1, 0) - R(0, 1)) / (4.0 * q0);
            break;

        case 1:
            q1 = std::sqrt(squared(1));
            q0 = (R(2, 1) - R(1, 2)) / (4.0 * q1);
            q2 = (R(0, 1) + R(1, 0)) / (4.0 * q1);
            q3 = (R(0, 2) + R(2, 0)) / (4.0 * q1);
            break;

        case 2:
            q2 = std::sqrt(squared(2));
            q0 = (R(0, 2) - R(2, 0)) / (4.0 * q2);
            q1 = (R(0, 1) + R(1, 0)) / (4.0 * q2);
            q3 = (R(1, 2) + R(2, 1)) / (4.0 * q2);
            break;

        case 3:
            q3 = std::sqrt(squared(3));
            q0 = (R(1, 0) - R(0, 1)) / (4.0 * q3);
            q1 = (R(0, 2) + R(2, 0)) / (4.0 * q3);
            q2 = (R(1, 2) + R(2, 1)) / (4.0 * q3);
            break;

        default:
            throw std::logic_error(
                "Invalid dominant quaternion component.");
    }

    return Quaternion(q0, q1, q2, q3).normalized();
}

// --- comparison -------------------------------------------------------------------

bool Quaternion::isApprox(const Quaternion& other, double tol) const {
    // Raw coefficient comparison. Deliberately NOT double-cover-aware: see
    // the header doc comment and test_quaternion.cpp for why q and -q are
    // intentionally treated as different here.
    return (q_ - other.q_).stableNorm() <= tol;
}

bool Quaternion::representsSameRotation( const Quaternion& other, double tol) const {
    if (!other.isUnit() ||!isUnit()) {
        throw std::invalid_argument(
            "Quaternion::representsSameRotation(): quaternion must be unit norm");
    }

    if (!std::isfinite(tol) || tol < 0.0) {
        throw std::invalid_argument(
            "Quaternion::representsSameRotation(): tol must be finite and non-negative");
    }

    const Quaternion q1 = normalized();
    const Quaternion q2 = other.normalized();

    const double d1 = (q1.q_ - q2.q_).stableNorm();
    const double d2 = (q1.q_ + q2.q_).stableNorm();

    return std::min(d1, d2) <= tol;
    

}

Quaternion Quaternion::derivative(const Eigen::Vector3d& omega_B) const {
    // Validate that q is unit.
    if (!isUnit()) {
        throw std::invalid_argument(
            "Quaternion::derivative(): input quaternion must be unitary.");
    }
    // Validate omega_B is finite.
    if (!omega_B.allFinite()) {
         throw std::invalid_argument(
            "Quaternion::derivative(): omega_B must be finite.");
    }

    const Quaternion omegaQuat(0.0, omega_B(0), omega_B(1), omega_B(2));

    const Quaternion result = omegaQuat * (*this);

    return Quaternion((-0.5) * result.coeffs());
}

Quaternion Quaternion::propagateConstantRate(const Eigen::Vector3d& omega_B, double dt) const {
    // Validate that q is unit.
    if (!isUnit()) {
        throw std::invalid_argument(
            "Quaternion::propagateConstantRate(): input quaternion must be unitary.");
    }
    // Validate omega_B and dt are finite.
    if (!omega_B.allFinite() || !std::isfinite(dt)) {
         throw std::invalid_argument(
            "Quaternion::propagateConstantRate(): omega_B and dt must be finite.");
    }

    if (dt == 0.0) {
        return (*this);
    }

    const double speed = omega_B.stableNorm();

    // Validate angular speed is finite.
    if (!std::isfinite(speed)) {
         throw std::invalid_argument(
            "Quaternion::propagateConstantRate(): omega_B's norm must be finite.");
    }

    if (speed == 0.0) {
        return (*this);
    }

    const Quaternion delta_q = fromAxisAngle(omega_B / speed, -speed * dt);

    return delta_q * (*this);
}

} // namespace sac::attitude