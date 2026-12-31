#include "sac/environment/CircularOrbit.hpp"
#include "sac/environment/OrbitalFrame.hpp"
#include "sac/environment/GravityGradient.hpp"
#include "sac/environment/MagneticField.hpp"
#include "sac/environment/MagneticTorque.hpp"
#include "sac/propagation/Simulator.hpp"
#include "sac/propagation/TrajectoryCsv.hpp"
#include "sac/sensors/SensorSuite.hpp"

#include <filesystem>
#include <iostream>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::IntegrationMethod;
using sac::propagation::TorqueModel;
using sac::sensors::SensorSuiteConfig;
using sac::sensors::SensorSuiteState;
using sac::sensors::SensorMeasurements;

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
    
    SensorSuiteConfig config;

    config.gyroNoiseSigma_B = Eigen::Vector3d::Constant(2e-5);
    config.magNoiseSigma_B = Eigen::Vector3d::Constant(2e-7);
    config.sunNoiseSigma_B = Eigen::Vector3d::Constant(0.003);

    config.gyroBiasRWSigma_B = Eigen::Vector3d::Constant(1e-7);
    config.magBiasRWSigma_B = Eigen::Vector3d::Constant(2e-9);

    SensorSuiteState sensorState;
    sensorState.gyroBias_B = Eigen::Vector3d(4e-5, -3e-5, 6e-5);
    sensorState.magBias_B = Eigen::Vector3d(5e-7, -3e-7, 4e-7);

    std::mt19937 rng(42);

    const Eigen::Vector3d sun_I = Eigen::Vector3d::UnitX();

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

    writeTrajectoryCsv(
        trajectory,
        output_dir / "patata2_truth.csv"
    );

    std::ofstream sensorFile(output_dir / "patata2_sensors.csv");

    if (!sensorFile) {
        throw std::runtime_error("Could not open sensor CSV.");
    }

    sensorFile << std::setprecision(17);

    sensorFile
        << "time_s,"
        << "gyro_measured_B_x,gyro_measured_B_y,gyro_measured_B_z,"
        << "mag_measured_B_x,mag_measured_B_y,mag_measured_B_z,"
        << "sun_measured_B_x,sun_measured_B_y,sun_measured_B_z,"
        << "B_I_x,B_I_y,B_I_z,"
        << "sun_I_x,sun_I_y,sun_I_z,"
        << "gyro_bias_true_B_x,gyro_bias_true_B_y,gyro_bias_true_B_z,"
        << "mag_bias_true_B_x,mag_bias_true_B_y,mag_bias_true_B_z\n";

        std::cout << "Simulation completed successfully.\n";
    
    auto writeVector = [&sensorFile](const Eigen::Vector3d& v) {
        sensorFile << ',' << v.x() << ',' << v.y() << ',' << v.z();
    };

    for (std::size_t i = 0; i < trajectory.size(); ++i) {
        const SimulationSample& sample = trajectory[i];

        const double sensorDt = (i == 0)
            ? 0.0
            : sample.time - trajectory[i - 1].time;

        const OrbitalState orbitalState = orbit.stateAt(sample.time);

        const Eigen::Vector3d B_I = dipoleMagneticField(
            orbitalState.r_I,
            earth_dipole_I
        );

        const SensorMeasurements measurements = sampleSensorSuite(
            sample.state.omega_B,
            sample.state.q_BI,
            B_I,
            sun_I,
            config,
            sensorState,
            sensorDt,
            rng
        );

        sensorFile << sample.time;

        writeVector(measurements.omegaMeasured_B);
        writeVector(measurements.magneticMeasured_B);
        writeVector(measurements.sunMeasured_B);

        writeVector(B_I);
        writeVector(sun_I);

        writeVector(sensorState.gyroBias_B);
        writeVector(sensorState.magBias_B);

        sensorFile << '\n';
    }

    sensorFile.close();

    if (!sensorFile) {
        throw std::runtime_error("Failed to write sensor CSV.");
    }

    std::cout << "PATATA-2 simulation completed successfully.\n";
    std::cout << "Sensor samples: " << trajectory.size() << '\n';

}