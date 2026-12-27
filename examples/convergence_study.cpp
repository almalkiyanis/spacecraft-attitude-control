#include "sac/propagation/Simulator.hpp"
#include "sac/propagation/TrajectoryCsv.hpp"

#include <filesystem>
#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>
#include <fstream>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::IntegrationMethod;

using sac::propagation::simulate;
using sac::propagation::writeTrajectoryCsv;

double quaternionError(
    const Quaternion& q_numerical,
    const Quaternion& q_exact
) {

    return std::min( // Compute the sign-invariant distance between two unit quaternions.
        (q_numerical.coeffs() - q_exact.coeffs()).norm(),
        (q_numerical.coeffs() + q_exact.coeffs()).norm()
    );
}

int main() {
    Eigen::Matrix3d inertia_B;
    inertia_B << 4.0, 0.0, 0.0,
                 0.0, 4.0, 0.0,
                 0.0, 0.0, 4.0;
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);
    const double dt = 0.2;
    const std::size_t num_steps = 5;
    const double t_final = dt * num_steps;

    const Quaternion q_exact = Quaternion(std::cos(t_final * t_final / 4.0), 0.0, 0.0, -std::sin(t_final * t_final / 4.0));


    const std::filesystem::path output_dir = "build/results";
    std::filesystem::create_directories(output_dir);

    const std::filesystem::path path = output_dir / "convergence_study.csv";

    std::ofstream file(path);

    // Validate file opening.
    if (!file.is_open()) {
        throw std::runtime_error(
            "Failed to open output file."
        );
    }

    // Set precision and numeric format.
    file <<
    std::setprecision(std::numeric_limits<double>::max_digits10);
    file.imbue(std::locale::classic());
    
    // Output file header.
    file << "dt_s,num_steps,error_euler,error_rk4\n";

    double dt_i = dt;
    std::size_t num_steps_i = num_steps;

    for (int i=0; i<6; i++) {

        const std::vector<SimulationSample> trajectoryEuler = simulate(inertia_B, state, torque_B, dt_i, num_steps_i, IntegrationMethod::Euler);
        const std::vector<SimulationSample> trajectoryRK4 = simulate(inertia_B, state, torque_B, dt_i, num_steps_i, IntegrationMethod::RK4);

        const RigidBodyState final_stat_euler = trajectoryEuler.back().state;
        const RigidBodyState final_stat_rk4 = trajectoryRK4.back().state;        
 

        const double error_euler = quaternionError(final_stat_euler.q_BI, q_exact);
        const double error_rk4 = quaternionError(final_stat_rk4.q_BI, q_exact);

        file << dt_i << ','
            << num_steps_i << ','
            << error_euler << ','
            << error_rk4 << '\n';

        dt_i /= 2.0;
        num_steps_i *= 2;
    }
    
    file.close();
    // Validate file closure.
    if(!file) {
        throw std::runtime_error(
            "Failed to write or close output file"
        );
    }

}