#pragma once

#include <Eigen/Dense>

#include "sac/attitude/Quaternion.hpp"

namespace sac::dynamics {

// --- Inertia tensor validation ---------------------------------------------

// Checks whether inertia_B is a physically valid, positive-definite
// inertia tensor, expressed in the body frame about the center of mass.
bool isValidInertiaTensor(const Eigen::Matrix3d& inertia_B);

// --- Angular momentum ------------------------------------------------------

// Computes body-frame angular momentum:
// H_B = I_B * omega_B [kg m^2/s].
// Throws std::invalid_argument for invalid inputs.
Eigen::Vector3d angularMomentum(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B
);

// --- Rotational kinetic energy ---------------------------------------------

// Computes rotational kinetic energy:
// T = 0.5 * omega_B^T * I_B * omega_B [J].
// Throws std::invalid_argument for invalid inputs.
double rotationalKineticEnergy(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B
);

// --- Rotational dynamics ---------------------------------------------------

// Computes body-frame angular acceleration using Euler's equations:
// I_B * omega_B_dot = torque_B - omega_B x (I_B * omega_B).
//
// Solves the linear system using Cholesky decomposition.
// Throws std::invalid_argument for invalid inputs and
// std::runtime_error if the decomposition fails.
Eigen::Vector3d angularVelocityDerivative(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B,
    const Eigen::Vector3d& torque_B
);

// --- Coupled attitude and angular-rate state -------------------------------

struct RigidBodyState {
    sac::attitude::Quaternion q_BI; // Unit attitude quaternion.
    Eigen::Vector3d omega_B;        // Body-frame angular velocity [rad/s].
};

struct RigidBodyStateDerivative {
    sac::attitude::Quaternion q_BI_dot; // Not necessarily unit norm.
    Eigen::Vector3d omega_B_dot;        // Angular acceleration [rad/s^2].
};

// --- Coupled state dynamics ------------------------------------------------

// Computes the coupled kinematic and dynamic state derivative.
// Requires a unit attitude quaternion, a valid inertia tensor,
// and finite angular velocity and torque.
RigidBodyStateDerivative stateDerivative(
    const Eigen::Matrix3d& inertia_B,
    const RigidBodyState& state,
    const Eigen::Vector3d& torque_B
);

} // namespace sac::dynamics