#include "sac/environment/CircularOrbit.hpp"
#include "sac/environment/OrbitalFrame.hpp"
#include "sac/environment/GravityGradient.hpp"
#include "sac/propagation/Simulator.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;

using sac::environment::CircularOrbit;
using sac::environment::rtnRotationMatrix;
using sac::environment::gravityGradientTorque;

using sac::propagation::TorqueModel;
using sac::propagation::IntegrationMethod;
using sac::propagation::simulate;

namespace {

constexpr double kTol = 1e-9;
const double pi = std::acos(-1.0);

// Construct an orbit-dependent gravity-gradient torque model.
TorqueModel makeGravityGradientModel(
    const CircularOrbit& orbit,
    const Eigen::Matrix3d& inertia_B,
    double mu
) {
    return [orbit, inertia_B, mu](
        double t,
        const RigidBodyState& state
    ) -> Eigen::Vector3d {

        const Eigen::Vector3d r_I = orbit.stateAt(t).r_I;

        const Eigen::Vector3d r_B =
            state.q_BI.toRotationMatrix() * r_I;

        return gravityGradientTorque(inertia_B, r_B, mu);
    };
}

} // namespace


TEST(GravityGradientIntegration, SphericalInertiaMatchesTorqueFreeMotion) {

    const CircularOrbit orbit(4.0, 16.0);

    const Eigen::Matrix3d inertia_B =
        4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::fromAxisAngle(
            Eigen::Vector3d(1.0, 2.0, 3.0),
            0.4
        ),
        Eigen::Vector3d(0.2, -0.1, 0.3)
    };

    const TorqueModel model =
        makeGravityGradientModel(orbit, inertia_B, 16.0);

    const Eigen::Vector3d zero_torque =
        Eigen::Vector3d::Zero();

    const std::size_t num_steps = 1000;
    const double dt = orbit.period() / num_steps;

    const auto gravity_gradient = simulate(
        inertia_B, state, model, dt,
        num_steps, IntegrationMethod::RK4
    );

    const auto torque_free = simulate(
        inertia_B, state, zero_torque, dt,
        num_steps, IntegrationMethod::RK4
    );

    ASSERT_EQ(gravity_gradient.size(), torque_free.size());

    for (std::size_t i = 0; i < gravity_gradient.size(); ++i) {

        SCOPED_TRACE(i);

        EXPECT_TRUE(
            gravity_gradient[i].state.q_BI.representsSameRotation(
                torque_free[i].state.q_BI, kTol
            )
        );

        EXPECT_TRUE(
            gravity_gradient[i].state.omega_B.isApprox(
                torque_free[i].state.omega_B, kTol
            )
        );
    }
}


TEST(GravityGradientIntegration, PreservesOrbitalEquilibrium) {

    const CircularOrbit orbit(4.0, 16.0);
    const double n = orbit.meanMotion();

    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, n)
    };

    const TorqueModel model =
        makeGravityGradientModel(orbit, inertia_B, 16.0);

    const std::size_t num_steps = 1000;
    const double dt = orbit.period() / num_steps;

    const auto trajectory = simulate(
        inertia_B, state, model, dt,
        num_steps, IntegrationMethod::RK4
    );

    for (const auto& sample : trajectory) {

        SCOPED_TRACE(sample.time);

        const Eigen::Matrix3d R_OI =
            rtnRotationMatrix(orbit.stateAt(sample.time));

        const Quaternion q_expected =
            Quaternion::fromRotationMatrix(R_OI);

        EXPECT_TRUE(
            sample.state.q_BI.representsSameRotation(
                q_expected, kTol
            )
        );

        EXPECT_TRUE(
            sample.state.omega_B.isApprox(
                state.omega_B, kTol
            )
        );
    }
}


TEST(GravityGradientIntegration, ConvergesUnderTimeStepRefinement) {

    const CircularOrbit orbit(4.0, 16.0);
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

    const TorqueModel model =
        makeGravityGradientModel(orbit, inertia_B, 16.0);

    const auto propagate = [&](std::size_t steps) {
        return simulate(
            inertia_B, state, model, T / steps,
            steps, IntegrationMethod::RK4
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
    EXPECT_LT(fine_error, 0.2 * coarse_error);
}