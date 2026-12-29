#include "sac/environment/CircularOrbit.hpp"
#include "sac/environment/OrbitalFrame.hpp"
#include "sac/environment/GravityGradient.hpp"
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

using sac::environment::CircularOrbit;
using sac::environment::OrbitalState;
using sac::environment::gravityGradientTorque;

int main() {
    const double pi = std::acos(-1.0);
    const double mu = 3.986e14;
    const double r = 7.0e6;

    const CircularOrbit orbit(r, mu);

    const double n = orbit.meanMotion();
    const double T = orbit.period();

    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state{
        Quaternion::fromAxisAngle(
            Eigen::Vector3d::UnitZ(),
            -20.0 * pi / 180.0
        ),
        Eigen::Vector3d(0.0, 0.0, n)
    };

    const std::size_t steps_per_orbit = 2000;
    const std::size_t num_orbits = 3;

    const double dt = T / steps_per_orbit;
    const std::size_t num_steps = num_orbits * steps_per_orbit;
    
    const IntegrationMethod method = IntegrationMethod::RK4;

    const TorqueModel torque_model =
        [&orbit, &inertia_B, mu](
            double t,
            const RigidBodyState& state
        ) -> Eigen::Vector3d{
            
            // 1. Obtain the orbital state.
            const OrbitalState o_state = orbit.stateAt(t);

            // 2. Obtain R_BI from the current quaternion.
            const Eigen::Matrix3d R_BI = state.q_BI.toRotationMatrix();

            // 3. Express the radial vector in B.
            const Eigen::Vector3d r_B = R_BI * o_state.r_I;

            // 4. Compute and return the gravity-gradient torque.
            return gravityGradientTorque(inertia_B, r_B, mu);
        };

    const std::vector<SimulationSample> trajectory = simulate(inertia_B, state, torque_model, dt, num_steps, method);
    
    const std::filesystem::path output_dir = "build/results";
    std::filesystem::create_directories(output_dir);

    std::filesystem::path path = output_dir / "gravity_gradient_motion.csv";

    writeTrajectoryCsv(trajectory, path);

    std::cout << "Simulation completed successfully.\n";

}