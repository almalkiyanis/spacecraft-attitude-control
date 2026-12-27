#include "sac/propagation/Simulator.hpp"
#include "sac/propagation/Integrator.hpp"

#include <cmath>
#include <stdexcept>

namespace sac::propagation{

using sac::dynamics::RigidBodyState;
using sac::dynamics::stateDerivative;

// --- Trajectory simulation -------------------------------------------------

std::vector<SimulationSample> simulate(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    const double dt,
    const std::size_t num_steps,
    const IntegrationMethod method
) {
    // Validate the integration time step.
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument(
            "simulate: Time step must be finite and positive."
        );
    }

    // Validate the initial state and physical parameters.
    stateDerivative(inertia_B, state, torque_B);

    // Validate the selected integration method.
    if (method != IntegrationMethod::Euler &&
        method != IntegrationMethod::RK4) {
        throw std::invalid_argument(
            "simulate: Undefined propagation method."
        );
    }

    std::vector<SimulationSample> result;

    // Ensure the sample count and total simulation time are representable.
    if (num_steps >= result.max_size()) {
        throw std::length_error(
            "simulate: Too many simulation steps."
        );
    }

    if (!std::isfinite(num_steps * dt)) {
        throw std::invalid_argument(
            "simulate: Total simulation time is not finite."
        );
    }

    // Reserve storage for the initial sample and all subsequent states.
    result.reserve(num_steps + 1);

    // Store the initial condition at t = 0.
    result.push_back({0.0, state});

    if (num_steps == 0) {
        return result;
    }

    RigidBodyState state_temp = state;

    // Propagate the trajectory using the selected integrator.
    for (std::size_t i = 0; i < num_steps; i++) {
        switch (method) {
        case IntegrationMethod::Euler:
            state_temp = eulerStep(
                inertia_B, result[i].state, torque_B, dt
            );
            break;

        case IntegrationMethod::RK4:
            state_temp = rk4Step(
                inertia_B, result[i].state, torque_B, dt
            );
            break;

        default:
            throw std::invalid_argument(
                "simulate: Undefined propagation method."
            );
        }

        result.push_back({(i + 1) * dt, state_temp});
    }

    return result;
}

} // namespace sac::propagation