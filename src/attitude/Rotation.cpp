#include "sac/attitude/Rotation.hpp"

#include <cmath>
#include <stdexcept>

namespace sac::attitude {

Eigen::Matrix3d skew(const Eigen::Vector3d& u) {
    Eigen::Matrix3d S;
    S <<     0.0, -u.z(),  u.y(),
           u.z(),    0.0, -u.x(),
          -u.y(),  u.x(),    0.0;
    
    return S;

}

Eigen::Matrix3d axisAngleToRotationMatrix(const Eigen::Vector3d& axis, double angle) {
    if (!axis.allFinite() || !std::isfinite(angle)) {
        throw std::invalid_argument(
            "axisAngleToRotationMatrix: axis and angle must be a finite number");

    }

    const double axisNorm = axis.stableNorm();
    
    if (axisNorm == 0.0 || !std::isfinite(axisNorm)) {
        throw std::invalid_argument(
            "axisAngleToRotationMatrix: rotation axis must be non-zero.");
        
    }


    // Normalizing here (instead of requiring a pre-normalized unit vector)
    // means the function is well-defined for any non-zero 'axis, and the
    // magnitude of 'axis' never silently distorts the rotation angle.
    const Eigen::Vector3d u = axis / axisNorm;
    const Eigen::Matrix3d K = skew(u);

    // Rodrigues' formula: R = I + sin(theta) K + (1 - cos(theta)) K^2
    const Eigen::Matrix3d R = 
        Eigen::Matrix3d::Identity()
        + std::sin(angle) * K 
        + (1.0 - std::cos(angle)) * (K * K);

    return R;

}

Eigen::Matrix3d eulerZYXToRotationMatrix(const EulerAngles& angles) {
    const Eigen::Matrix3d Rx = axisAngleToRotationMatrix(Eigen::Vector3d::UnitX(), angles.roll);
    const Eigen::Matrix3d Ry = axisAngleToRotationMatrix(Eigen::Vector3d::UnitY(), angles.pitch);
    const Eigen::Matrix3d Rz = axisAngleToRotationMatrix(Eigen::Vector3d::UnitZ(), angles.yaw);

    return Rz * Ry * Rx;
}

EulerAngles rotationMatrixToEulerZYX(const Eigen::Matrix3d& R) {
    constexpr double kTol = 1e-9;
    constexpr double kGimbalLockTol = 1e-12;
    // Validate that R belongs approximately to SO(3).
    if (!R.allFinite() ||
        !(R.transpose() * R).isApprox(Eigen::Matrix3d::Identity(), kTol) ||
        std::abs(R.determinant() - 1.0) > kTol) {
        throw std::invalid_argument(
            "rotationMatrixToEulerZYX: input matrix must belong to SO(3).");
    }

    const double cosPitch =  std::hypot(R(0,0), R(1,0));
    const double pitch = std::atan2(-R(2,0), cosPitch);
    
    if (cosPitch < kGimbalLockTol) {
        const double yaw = std::atan2(-R(0,1), R(1,1));

        return EulerAngles {0.0, pitch, yaw};
    }
    const double roll = std::atan2(R(2,1), R(2,2));
    const double yaw = std::atan2(R(1,0), R(0,0));

    return EulerAngles {roll, pitch, yaw};
}

Eigen::Matrix3d rotationMatrixDerivative(const Eigen::Matrix3d& R_BI, const Eigen::Vector3d& omega_B) {
    constexpr double kTol = 1e-9;
    // Validate that R_BI belongs approximately to SO(3).
    if (!R_BI.allFinite() ||
        !(R_BI.transpose() * R_BI).isApprox(Eigen::Matrix3d::Identity(), kTol) ||
        std::abs(R_BI.determinant() - 1.0) > kTol) {
        throw std::invalid_argument(
            "rotationMatrixDerivative: input matrix must belong to SO(3).");
    }
    // Validate omega_B is finite.
    if (!omega_B.allFinite()) {
         throw std::invalid_argument(
            "rotationMatrixDerivative: omega_B must be finite.");
    }

    return -skew(omega_B) * R_BI;
}
} // namespace sac::attitude



