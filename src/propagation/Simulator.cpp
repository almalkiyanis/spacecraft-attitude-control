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
    const sac::dynamics::RigidBodyState& initial_state,
    const TorqueModel& torque_model,
    double dt,
    std::size_t num_steps,
    IntegrationMethod method
) {
    // Validate the integration time step.
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument(
            "simulate: Time step must be finite and positive."
        );
    }

    // Validate the torque model.
    if (!torque_model) {
        throw std::invalid_argument(
            "simulate: Torque model must not be empty."
        );
    }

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
    result.push_back({0.0, initial_state});

    // Validate physical inputs even when no propagation is requested.
    if (num_steps == 0) {
        stateDerivative(
            inertia_B,
            initial_state,
            torque_model(0.0, initial_state)
        );
        return result;
    }

    RigidBodyState state_temp = initial_state;

    // Propagate the trajectory using the selected integrator.
    for (std::size_t i = 0; i < num_steps; i++) {
        const double time = result[i].time;

        switch (method) {

        case IntegrationMethod::Euler:
            state_temp = eulerStep(
                inertia_B, result[i].state, torque_model, time, dt
            );
            break;

        case IntegrationMethod::RK4:
            state_temp = rk4Step(
                inertia_B, result[i].state,torque_model, time, dt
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

// Wrapper around the generalized simulate function.
std::vector<SimulationSample> simulate(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    const double dt,
    const std::size_t num_steps,
    const IntegrationMethod method
) {
    // Set constant torque model
    const TorqueModel torque_model =
        [torque_B](double, const RigidBodyState&)
        ->Eigen::Vector3d{
            return torque_B;
        };
    // Use main simulate() implementation for constant torque propagation.
    return simulate(inertia_B, state, torque_model, dt, num_steps, method);

}

} // namespace sac::propagation