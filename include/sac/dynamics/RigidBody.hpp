#pragma once

#include <Eigen/Dense>

namespace sac::dynamics {

// --- Inertia tensor validation --------------------------------------------

bool isValidInertiaTensor(const Eigen::Matrix3d& inertia_B);

// --- Angular momentum -----------------------------------------------------

Eigen::Vector3d angularMomentum(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B
);

// --- Rotational kinetic energy --------------------------------------------

double rotationalKineticEnergy(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B
);

// --- Rotational dynamics --------------------------------------------------

Eigen::Vector3d angularVelocityDerivative(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B,
    const Eigen::Vector3d& torque_B
);

} // namespace sac::dynamics