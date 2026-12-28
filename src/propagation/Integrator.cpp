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

// Euler integration with a time- and state-dependent torque model.
RigidBodyState eulerStep(
    const Eigen::Matrix3d& inertia_B,
    const RigidBodyState& state,
    const TorqueModel& torque_model,
    double time,
    double dt
) {
    // Validate that time, dt are finite.
    if(!std::isfinite(dt) || !std::isfinite(time)) {
        throw std::invalid_argument(
            "eulerStep: Time and timestep must be finite."
        );
    }

    // Validate torque_B:
    if(!torque_model) {
        throw std::invalid_argument(
            "eulerStep: Torque model must not be empty."
        );
    }

    const Eigen::Vector3d torque_B = torque_model(time, state);

    return eulerStep(inertia_B, state, torque_B, dt);
}


// --- Fourth-order Runge-Kutta integration -----------------------------------

// --- RK4: generalized torque model -----------------------------------------
// Main RK4 implementation.
RigidBodyState rk4Step(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const TorqueModel& torque_model,
    double time,
    double dt
) {

    const double time_mid = time + dt / 2.0;
    const double time_end = time + dt;

    // Validate initial and intermediate integration times.
    if(!std::isfinite(dt) || 
       !std::isfinite(time) || 
       !std::isfinite(time_mid) || 
       !std::isfinite(time_end)) {
        throw std::invalid_argument(
            "rk4Step: Time and timestep must be finite."
        );
    }

    // Validate Torque model.
    if(!torque_model) {
        throw std::invalid_argument(
            "rk4Step: Torque model must not be empty."
        );
    }
    // --- k1 construction ------------------------------------------------------------------------------
    const RigidBodyStateDerivative k1 = stateDerivative(inertia_B, state, torque_model(time, state));

    if (dt == 0.0) {
        return state;
    }

    // --- k2 construction ------------------------------------------------------------------------------
    const RigidBodyState state_2{
        Quaternion(
            state.q_BI.coeffs() + (dt / 2.0) * k1.q_BI_dot.coeffs()
        ).normalized(),
        state.omega_B + (dt / 2.0) * k1.omega_B_dot
    };

    const RigidBodyStateDerivative k2 = stateDerivative(
        inertia_B, 
        state_2,
        torque_model(time_mid, state_2)
    );

    // --- k3 construction ------------------------------------------------------------------------------
    const RigidBodyState state_3{
        Quaternion(
            state.q_BI.coeffs() + (dt / 2.0) * k2.q_BI_dot.coeffs()
        ).normalized(),
        state.omega_B + (dt / 2.0) * k2.omega_B_dot
    };
    
    const RigidBodyStateDerivative k3 = stateDerivative(
        inertia_B, 
        state_3,
        torque_model(time_mid, state_3)
    );

    // --- k4 construction ------------------------------------------------------------------------------
    const RigidBodyState state_4{
        Quaternion(
            state.q_BI.coeffs() + dt * k3.q_BI_dot.coeffs()
        ).normalized(),
        state.omega_B + dt * k3.omega_B_dot
    };
    
    const RigidBodyStateDerivative k4 = stateDerivative(
        inertia_B, 
        state_4,
        torque_model(time_end, state_4)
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
// --- RK4: constant torque --------------------------------------------------
// Wrapper around the generalized RK4 implementation.
RigidBodyState rk4Step(
    const Eigen::Matrix3d& inertia_B,
    const RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    double dt
) {
    // Set constant torque model
    const TorqueModel torque_model =
        [torque_B](double, const RigidBodyState&)
        ->Eigen::Vector3d{
            return torque_B;
        };
    // Use main rk4 implementation for constant torque propagation.
    return rk4Step(inertia_B, state, torque_model, 0.0, dt);

}



} // namespace sac::propagation