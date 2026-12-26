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

} // namespace sac::propagation