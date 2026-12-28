#pragma once

#include "sac/dynamics/RigidBody.hpp"
#include "sac/propagation/TorqueModel.hpp"

#include <vector>
#include <cstddef>

namespace sac::propagation {
// --- Simulation data structures --------------------------------------------
struct SimulationSample {
    double time;
    sac::dynamics::RigidBodyState state;
};
// --- Integration method selection ------------------------------------------
enum class IntegrationMethod{
    Euler,
    RK4
};
// --- Trajectory simulation -------------------------------------------------

// Simulates the coupled rigid-body state over a fixed number of time steps.
// Returns the initial state and all subsequent propagated states.
std::vector<SimulationSample> simulate(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& state,
    const Eigen::Vector3d& torque_B,
    const double dt,
    const std::size_t num_steps,
    const IntegrationMethod method
);

std::vector<SimulationSample> simulate(
    const Eigen::Matrix3d& inertia_B,
    const sac::dynamics::RigidBodyState& initial_state,
    const TorqueModel& torque_model,
    double dt,
    std::size_t num_steps,
    IntegrationMethod method
);

} // namespace sac::propagation