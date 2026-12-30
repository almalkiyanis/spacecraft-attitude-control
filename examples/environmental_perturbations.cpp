#include "sac/environment/CircularOrbit.hpp"
#include "sac/environment/OrbitalFrame.hpp"
#include "sac/environment/GravityGradient.hpp"
#include "sac/environment/MagneticField.hpp"
#include "sac/environment/MagneticTorque.hpp"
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
using sac::environment::dipoleMagneticField;
using sac::environment::magneticTorque;

int main() {
    const double pi = std::acos(-1.0);
    const double tilt = 15.0 * pi / 180.0;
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

    const Eigen::Vector3d earth_dipole_I =
        8.0e22 * Eigen::Vector3d(
            std::sin(tilt),
            0.0,
            -std::cos(tilt)
        );

    const Eigen::Vector3d spacecraft_dipole_B(0.05, 0.0, 0.0);

    const std::size_t steps_per_orbit = 2000;
    const std::size_t num_orbits = 3;

    const double dt = T / steps_per_orbit;
    const std::size_t num_steps = num_orbits * steps_per_orbit;
    
    const IntegrationMethod method = IntegrationMethod::RK4;

    const TorqueModel torque_model =
        [&orbit, &inertia_B, &earth_dipole_I, &spacecraft_dipole_B, mu](
            double t,
            const RigidBodyState& state
        ) -> Eigen::Vector3d{
            
            // 1. Obtain the orbital state.
            const OrbitalState o_state = orbit.stateAt(t);

            // 2. Obtain R_BI from the current quaternion.
            const Eigen::Matrix3d R_BI = state.q_BI.toRotationMatrix();

            // 3. Express the radial vector in B.
            const Eigen::Vector3d r_B = R_BI * o_state.r_I;

            // 4. Compute gravity-gradient torque.
            const Eigen::Vector3d torque_gg = gravityGradientTorque(inertia_B, r_B, mu);

            // 5. Get B_I
            const Eigen::Vector3d B_I = dipoleMagneticField(o_state.r_I, earth_dipole_I);

            // 6. Transform B_I into B_B
            const Eigen::Vector3d B_B = R_BI * B_I;

            // 7. Compute magnetic torque
            const Eigen::Vector3d torque_mag = magneticTorque(spacecraft_dipole_B, B_B);

            //8. Return global torque
            return torque_gg + torque_mag;
        };



    std::cout << "Initial environmental torque [N m]: "
          << torque_model(0.0, state).transpose()
          << '\n';

    const std::vector<SimulationSample> trajectory = simulate(inertia_B, state, torque_model, dt, num_steps, method);
    
    const std::filesystem::path output_dir = "build/results";
    std::filesystem::create_directories(output_dir);

    std::filesystem::path path = output_dir / "environmental_perturbations.csv";

    writeTrajectoryCsv(trajectory, path);

    std::cout << "Simulation completed successfully.\n";

}