#include "sac/dynamics/RigidBody.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>

namespace {
constexpr double kTol = 1e-9;
const double kPi = std::acos(-1.0);
}

namespace sac::dynamics {

using sac::attitude::Quaternion;
// --- Inertia tensor validation --------------------------------------------

bool isValidInertiaTensor(const Eigen::Matrix3d& inertia_B) {
    // Validate finite components.
    if(!inertia_B.allFinite()) {
        return false;
    }

    // Validate tensor symetry.
    if (!(inertia_B.transpose().isApprox(inertia_B, kTol))) {
       return false;
    }

    // Validate positive-definite tensor.
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>
        solver(inertia_B);

    if (solver.info() != Eigen::Success) {
        return false;
    }

    const Eigen::Vector3d eigenValues = solver.eigenvalues();

    if(!eigenValues.allFinite() || eigenValues.minCoeff() <= 0.0) {
        return false;
    }

    // Validate triangular inequalities.
    if ((eigenValues(0) + eigenValues(1) < eigenValues(2))) {
        return false;
    }

    return true;

}


// --- Angular momentum -----------------------------------------------------

Eigen::Vector3d angularMomentum(const Eigen::Matrix3d& inertia_B, const Eigen::Vector3d& omega_B) {
    // Validate inertia tensor.
    if(!isValidInertiaTensor(inertia_B)) {
        throw std::invalid_argument(
            "angularMomentum: Invalid inertia tensor."
        );
    }

    // Validate omega_B is finite.
    if(!omega_B.allFinite()) {
        throw std::invalid_argument(
            "angularMomentum: omega_B components must be finite."
        );
    }

    return inertia_B * omega_B;
}


// --- Rotational kinetic energy --------------------------------------------

double rotationalKineticEnergy(const Eigen::Matrix3d& inertia_B, const Eigen::Vector3d& omega_B) {
    return 0.5 * omega_B.dot(angularMomentum(inertia_B, omega_B));
}


// --- Rotational dynamics --------------------------------------------------

Eigen::Vector3d angularVelocityDerivative(
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& omega_B,
    const Eigen::Vector3d& torque_B
) {
    //Compute Angular Momentum.
    const Eigen::Vector3d H_B = angularMomentum(inertia_B, omega_B);

    // Validate finite torque.
    if(!torque_B.allFinite()) {
        throw std::invalid_argument(
            "angularVelocityDerivative: torque_B components must be finite."
        );
    }

    // Cholesky decomposition.
    const Eigen::LLT<Eigen::Matrix3d> solver(inertia_B);

    if (solver.info() != Eigen::Success) {
        throw std::runtime_error(
            "angularVelocityDerivative: Cholesky decomposition failed."
        );
    }

    const Eigen::Vector3d rhs = torque_B - omega_B.cross(H_B);
    const Eigen::Vector3d omega_B_dot = solver.solve(rhs);

    return omega_B_dot;
}

// --- Coupled state dynamics ------------------------------------------------

RigidBodyStateDerivative stateDerivative(
    const Eigen::Matrix3d& inertia_B,
    const RigidBodyState& state,
    const Eigen::Vector3d& torque_B
) {
    const Quaternion q_BI_dot =
        state.q_BI.derivative(state.omega_B);

    const Eigen::Vector3d omega_B_dot =
        angularVelocityDerivative(inertia_B, state.omega_B, torque_B);

    return RigidBodyStateDerivative{q_BI_dot, omega_B_dot};
}



} // namespace sac::dynamics