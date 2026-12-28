#include "sac/propagation/Simulator.hpp"
#include "sac/propagation/TrajectoryCsv.hpp"

#include <filesystem>
#include <iostream>
#include <cmath>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::IntegrationMethod;
using sac::propagation::TorqueModel;

using sac::propagation::simulate;
using sac::propagation::writeTrajectoryCsv;

int main() {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.5, 1.0, 0.2)
    };

    const double k = 1.0;
    const double dt = 0.01;
    const std::size_t num_steps = 2000;
    const IntegrationMethod method = IntegrationMethod::RK4;

    const TorqueModel torque_model =
        [k](double , const RigidBodyState& state) 
        -> Eigen::Vector3d{
            return -k * state.omega_B;
        };

    const std::vector<SimulationSample> trajectory = simulate(inertia_B, state, torque_model, dt, num_steps, method);
    
    const std::filesystem::path output_dir = "build/results";
    std::filesystem::create_directories(output_dir);

    std::filesystem::path path = output_dir / "angular_velocity_damping.csv";

    writeTrajectoryCsv(trajectory, path);

    std::cout << "Simulation completed successfully.\n";

}