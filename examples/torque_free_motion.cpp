#include "sac/propagation/Simulator.hpp"
#include "sac/propagation/TrajectoryCsv.hpp"

#include <filesystem>
#include <iostream>
#include <cmath>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::IntegrationMethod;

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
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();
    const double dt = 0.01;
    const std::size_t num_steps = 2000;

    const std::vector<SimulationSample> trajectoryEuler = simulate(inertia_B, state, torque_B, dt, num_steps, IntegrationMethod::Euler);
    const std::vector<SimulationSample> trajectoryRK4 = simulate(inertia_B, state, torque_B, dt, num_steps, IntegrationMethod::RK4);
    
    const std::filesystem::path output_dir = "build/results";
    std::filesystem::create_directories(output_dir);

    std::filesystem::path pathEuler = output_dir / "torque_free_euler.csv";
    std::filesystem::path pathRK4 = output_dir / "torque_free_rk4.csv";

    writeTrajectoryCsv(trajectoryEuler, pathEuler);
    writeTrajectoryCsv(trajectoryRK4, pathRK4);

    std::cout << "Simulation completed successfully.\n";
}