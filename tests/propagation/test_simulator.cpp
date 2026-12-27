#include <gtest/gtest.h>

#include "sac/propagation/Simulator.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include <cstddef>

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::propagation::SimulationSample;
using sac::propagation::IntegrationMethod;
using sac::propagation::simulate;

namespace {
constexpr double kTol = 1e-9;
}

// --- simulate() ------------------------------------------------------------

TEST(Simulator, SimulationProducesCorrectNumberOfSamples) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();
    const double dt = 0.1;
    const std::size_t num_steps = 10;
    const IntegrationMethod method = IntegrationMethod::RK4;

    const std::vector<SimulationSample> result = simulate(
        inertia_B,
        state,
        torque_B,
        dt,
        num_steps,
        method
    );

    ASSERT_EQ(result.size(), num_steps + 1);
    EXPECT_NEAR(result.front().time, 0.0, kTol);
    EXPECT_NEAR(result.back().time, 1.0, kTol);

    for (std::size_t i = 1; i < num_steps; i++) {
        EXPECT_NEAR(result[i].time, i * dt, kTol);
    }
}

TEST(Simulator, SimulationWithZeroStepsPreservesInitialState) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion(0.5, 0.5, 0.5, 0.5),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d(1.0, 2.0, 3.0);
    const double dt = 0.1;
    const std::size_t num_steps = 0;
    const IntegrationMethod method = IntegrationMethod::RK4;

    const std::vector<SimulationSample> result = simulate(
        inertia_B,
        state,
        torque_B,
        dt,
        num_steps,
        method
    );

    ASSERT_EQ(result.size(), num_steps + 1);
    EXPECT_NEAR(result.front().time, 0.0, kTol);

    EXPECT_TRUE(result.front().state.omega_B.isApprox(state.omega_B, kTol));
    EXPECT_TRUE(result.front().state.q_BI.isApprox(state.q_BI, kTol));

}

TEST(Simulator, SimulationPreservesStationaryState) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const RigidBodyState state{
        Quaternion(0.5, 0.5, 0.5, 0.5),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();
    const double dt = 0.1;
    const std::size_t num_steps = 100;
    const IntegrationMethod method = IntegrationMethod::Euler;

    const std::vector<SimulationSample> result = simulate(
        inertia_B,
        state,
        torque_B,
        dt,
        num_steps,
        method
    );

    ASSERT_EQ(result.size(), num_steps + 1);

    for (const SimulationSample& sample : result) {
        EXPECT_TRUE(sample.state.omega_B.isZero(kTol));
        EXPECT_TRUE(sample.state.q_BI.isApprox(state.q_BI, kTol));
    }
}

TEST(Simulator, SimulationMatchesAnalyticalSolution) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);
    const double dt = 0.1;
    const std::size_t num_steps = 10;
    const IntegrationMethod method = IntegrationMethod::RK4;

    const std::vector<SimulationSample> result = simulate(
        inertia_B,
        state,
        torque_B,
        dt,
        num_steps,
        method
    );

    ASSERT_EQ(result.size(), num_steps + 1);

    for (const SimulationSample& sample : result) {
        const double t = sample.time;
        const Quaternion q_exact = Quaternion(std::cos(t * t / 4.0), 0.0, 0.0, -std::sin(t * t / 4.0));

        EXPECT_TRUE(sample.state.omega_B.isApprox(Eigen::Vector3d(0.0, 0.0, t), kTol));
        EXPECT_TRUE(sample.state.q_BI.isApprox(q_exact, 1e-6));
        EXPECT_TRUE(sample.state.q_BI.isUnit(kTol));
    }
}

TEST(Simulator, SimulationFromInvalidTimeStepThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    for (double dt : {0.0, -0.1, nan, inf}) {
        EXPECT_THROW(
            simulate(inertia_B, state, torque_B, dt, 10,
                     IntegrationMethod::RK4),
            std::invalid_argument
        );
    }
}

TEST(Simulator, SimulationFromInvalidPhysicalInputsThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    Eigen::Matrix3d invalid_inertia;
    invalid_inertia << 1.0, 0.0,  0.0,
                       0.0, 2.0,  0.0,
                       0.0, 0.0, 10.0;

    const RigidBodyState invalid_attitude{
        Quaternion(2.0, 0.0, 0.0, 0.0),
        Eigen::Vector3d::Zero()
    };

    const RigidBodyState state_NaN{
        Quaternion::Identity(),
        Eigen::Vector3d(nan, 0.0, 0.0)
    };

    const RigidBodyState state_inf{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, inf, 0.0)
    };

    const Eigen::Vector3d torque_NaN(nan, 0.0, 0.0);
    const Eigen::Vector3d torque_inf(0.0, inf, 0.0);

    const double dt = 0.1;
    const std::size_t num_steps = 0;
    const IntegrationMethod method = IntegrationMethod::RK4;

    EXPECT_THROW(
        simulate(invalid_inertia, state, torque_B, dt, num_steps, method),
        std::invalid_argument
    );
    EXPECT_THROW(
        simulate(inertia_B, invalid_attitude, torque_B, dt, num_steps, method),
        std::invalid_argument
    );
    EXPECT_THROW(
        simulate(inertia_B, state_NaN, torque_B, dt, num_steps, method),
        std::invalid_argument
    );
    EXPECT_THROW(
        simulate(inertia_B, state_inf, torque_B, dt, num_steps, method),
        std::invalid_argument
    );
    EXPECT_THROW(
        simulate(inertia_B, state, torque_NaN, dt, num_steps, method),
        std::invalid_argument
    );
    EXPECT_THROW(
        simulate(inertia_B, state, torque_inf, dt, num_steps, method),
        std::invalid_argument
    );
}

TEST(Simulator, SimulationFromUndefinedIntegrationMethodThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const IntegrationMethod invalid_method =
        static_cast<IntegrationMethod>(67);

    EXPECT_THROW(
        simulate(inertia_B, state, torque_B, 0.1, 0, invalid_method),
        std::invalid_argument
    );
}

TEST(Simulator, SimulationFromExcessiveStepCountThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const std::size_t num_steps =
        std::numeric_limits<std::size_t>::max();

    EXPECT_THROW(
        simulate(inertia_B, state, torque_B, 0.1, num_steps,
                 IntegrationMethod::RK4),
        std::length_error
    );
}

TEST(Simulator, SimulationFromOverflowingDurationThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double dt = std::numeric_limits<double>::max();

    EXPECT_THROW(
        simulate(inertia_B, state, torque_B, dt, 2,
                 IntegrationMethod::RK4),
        std::invalid_argument
    );
}