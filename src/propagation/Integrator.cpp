#include "sac/propagation/Integrator.hpp"

#include <cmath>
#include <stdexcept>

namespace sac::propagation {

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::dynamics::RigidBodyStateDerivative;
using sac::dynamics::stateDerivative;

// --- Explicit Euler integration --------------------------------------------

RigidBodyState eulerStep(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    double dt
) {
    //Validate that dt is finite.
    if(!std::isfinite(dt)) {
        throw std::invalid_argument(
            "eulerStep: Time interval is not finite."
        );
    }

    const RigidBodyStateDerivative state_dot = stateDerivative(inertia_B, state, torque_B);

    if (dt == 0.0) {
        return state;
    }

    const Quaternion q_new = 
        Quaternion (state.q_BI.coeffs() + dt * state_dot.q_BI_dot.coeffs()).normalized();
    const Eigen::Vector3d omega_new = 
        state.omega_B + dt * state_dot.omega_B_dot;
    
    if (!omega_new.allFinite()) {
        throw std::runtime_error(
            "eulerStep:Propagated angular velocity is not finite."
        );
    }

    return RigidBodyState{q_new, omega_new};

}

// --- Fourth-order Runge-Kutta integration -----------------------------------

RigidBodyState rk4Step(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    double dt
) {
    //Validate that dt is finite.
    if(!std::isfinite(dt)) {
        throw std::invalid_argument(
            "rk4Step: Time interval is not finite."
        );
    }

    const RigidBodyStateDerivative k1 = stateDerivative(inertia_B, state, torque_B);

    if (dt == 0.0) {
        return state;
    }

    const RigidBodyStateDerivative k2 = stateDerivative(
        inertia_B, 
        RigidBodyState{Quaternion(state.q_BI.coeffs() + (dt / 2.0) * k1.q_BI_dot.coeffs()).normalized(),
            state.omega_B + (dt / 2.0) * k1.omega_B_dot
        },
        torque_B 
    );
    
    const RigidBodyStateDerivative k3 = stateDerivative(
        inertia_B, 
        RigidBodyState{Quaternion(state.q_BI.coeffs() + (dt / 2.0) * k2.q_BI_dot.coeffs()).normalized(),
            state.omega_B + (dt / 2.0) * k2.omega_B_dot
        },
        torque_B 
    );

    const RigidBodyStateDerivative k4 = stateDerivative(
        inertia_B, 
        RigidBodyState{Quaternion(state.q_BI.coeffs() + dt * k3.q_BI_dot.coeffs()).normalized(),
            state.omega_B + dt * k3.omega_B_dot
        },
        torque_B 
    );

    const Quaternion q_new = Quaternion(
            state.q_BI.coeffs() +
            (dt / 6.0) *
            (k1.q_BI_dot.coeffs() +
                2.0 * k2.q_BI_dot.coeffs() +
                2.0 * k3.q_BI_dot.coeffs() +
                k4.q_BI_dot.coeffs()
            )  
        ).normalized();

    const Eigen::Vector3d omega_new =
        state.omega_B + (dt / 6.0) * (k1.omega_B_dot + 2.0 * k2.omega_B_dot + 2.0 * k3.omega_B_dot +
            k4.omega_B_dot); 
    
    if (!omega_new.allFinite()) {
        throw std::runtime_error(
            "rk4Step: Propagated angular velocity is not finite."
        );
    }

    return RigidBodyState{q_new, omega_new};

}

} // namespace sac::propagation