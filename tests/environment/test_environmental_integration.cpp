#include "sac/environment/CircularOrbit.hpp"
#include "sac/environment/GravityGradient.hpp"
#include "sac/environment/MagneticField.hpp"
#include "sac/environment/MagneticTorque.hpp"
#include "sac/propagation/Simulator.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

using namespace sac::environment;

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::TorqueModel;
using sac::propagation::IntegrationMethod;
using sac::propagation::simulate;

namespace {

constexpr double kTol = 1e-9;

const double pi = std::acos(-1.0);
const double mu = 3.986e14;
const double r = 7.0e6;
const double tilt = 15.0 * pi / 180.0;

const Eigen::Vector3d earth_dipole_I =
    8.0e22 * Eigen::Vector3d(
        std::sin(tilt), 0.0, -std::cos(tilt)
    );

const Eigen::Vector3d spacecraft_dipole_B(
    0.05, 0.0, 0.0
);

TorqueModel makeEnvironmentalModel(
    const CircularOrbit& orbit,
    const Eigen::Matrix3d& inertia_B,
    const Eigen::Vector3d& dipole_B
) {
    return [orbit, inertia_B, dipole_B](
        double t,
        const RigidBodyState& state
    ) -> Eigen::Vector3d {

        const Eigen::Vector3d r_I = orbit.stateAt(t).r_I;

        const Eigen::Matrix3d R_BI =
            state.q_BI.toRotationMatrix();

        const Eigen::Vector3d r_B = R_BI * r_I;

        const Eigen::Vector3d B_I =
            dipoleMagneticField(r_I, earth_dipole_I);

        const Eigen::Vector3d B_B = R_BI * B_I;

        return gravityGradientTorque(inertia_B, r_B, mu)
             + magneticTorque(dipole_B, B_B);
    };
}

RigidBodyState initialState(const CircularOrbit& orbit) {
    return {
        Quaternion::fromAxisAngle(
            Eigen::Vector3d::UnitZ(),
            -20.0 * pi / 180.0
        ),
        Eigen::Vector3d(0.0, 0.0, orbit.meanMotion())
    };
}

} // namespace


TEST(EnvironmentalIntegration, ZeroDipoleRecoversGravityGradientMotion) {

    const CircularOrbit orbit(r, mu);

    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state = initialState(orbit);

    const TorqueModel combined_model =
        makeEnvironmentalModel(
            orbit, inertia_B, Eigen::Vector3d::Zero()
        );

    const TorqueModel gravity_model =
        [&orbit, &inertia_B](
            double t,
            const RigidBodyState& state
        ) -> Eigen::Vector3d {

            const Eigen::Vector3d r_B =
                state.q_BI.toRotationMatrix()
                * orbit.stateAt(t).r_I;

            return gravityGradientTorque(
                inertia_B, r_B, mu
            );
        };

    const std::size_t steps = 1000;
    const double dt = orbit.period() / steps;

    const auto combined = simulate(
        inertia_B, state, combined_model,
        dt, steps, IntegrationMethod::RK4
    );

    const auto gravity = simulate(
        inertia_B, state, gravity_model,
        dt, steps, IntegrationMethod::RK4
    );

    ASSERT_EQ(combined.size(), gravity.size());

    for (std::size_t i = 0; i < combined.size(); ++i) {

        SCOPED_TRACE(i);

        EXPECT_TRUE(
            combined[i].state.q_BI.representsSameRotation(
                gravity[i].state.q_BI, kTol
            )
        );

        EXPECT_TRUE(
            combined[i].state.omega_B.isApprox(
                gravity[i].state.omega_B, kTol
            )
        );
    }
}


TEST(EnvironmentalIntegration, SphericalInertiaRecoversMagneticMotion) {

    const CircularOrbit orbit(r, mu);

    const Eigen::Matrix3d inertia_B =
        4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state = initialState(orbit);

    const TorqueModel combined_model =
        makeEnvironmentalModel(
            orbit, inertia_B, spacecraft_dipole_B
        );

    const TorqueModel magnetic_model =
        [&orbit](
            double t,
            const RigidBodyState& state
        ) -> Eigen::Vector3d {

            const Eigen::Vector3d B_I =
                dipoleMagneticField(
                    orbit.stateAt(t).r_I,
                    earth_dipole_I
                );

            const Eigen::Vector3d B_B =
                state.q_BI.toRotationMatrix() * B_I;

            return magneticTorque(spacecraft_dipole_B, B_B);
        };

    const std::size_t steps = 1000;
    const double dt = orbit.period() / steps;

    const auto combined = simulate(
        inertia_B, state, combined_model,
        dt, steps, IntegrationMethod::RK4
    );

    const auto magnetic = simulate(
        inertia_B, state, magnetic_model,
        dt, steps, IntegrationMethod::RK4
    );

    ASSERT_EQ(combined.size(), magnetic.size());

    for (std::size_t i = 0; i < combined.size(); ++i) {

        SCOPED_TRACE(i);

        EXPECT_TRUE(
            combined[i].state.q_BI.representsSameRotation(
                magnetic[i].state.q_BI, kTol
            )
        );

        EXPECT_TRUE(
            combined[i].state.omega_B.isApprox(
                magnetic[i].state.omega_B, kTol
            )
        );
    }
}


TEST(EnvironmentalIntegration, ConvergesUnderTimeStepRefinement) {

    const CircularOrbit orbit(r, mu);
    const double T = orbit.period();
    const double n = orbit.meanMotion();

    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state = initialState(orbit);

    const TorqueModel model =
        makeEnvironmentalModel(
            orbit, inertia_B, spacecraft_dipole_B
        );

    const auto propagate = [&](std::size_t steps) {
        return simulate(
            inertia_B, state, model,
            T / steps, steps, IntegrationMethod::RK4
        ).back().state;
    };

    const RigidBodyState coarse = propagate(32);
    const RigidBodyState fine = propagate(64);
    const RigidBodyState reference = propagate(2048);

    const auto error = [&](const RigidBodyState& actual) {

        const double attitude_error = std::min(
            (actual.q_BI.coeffs() -
             reference.q_BI.coeffs()).norm(),

            (actual.q_BI.coeffs() +
             reference.q_BI.coeffs()).norm()
        );

        const double rate_error =
            (actual.omega_B - reference.omega_B).norm() / n;

        return std::hypot(attitude_error, rate_error);
    };

    const double coarse_error = error(coarse);
    const double fine_error = error(fine);

    EXPECT_GT(coarse_error, 1e-10);
    EXPECT_LT(fine_error, 0.25 * coarse_error);
}