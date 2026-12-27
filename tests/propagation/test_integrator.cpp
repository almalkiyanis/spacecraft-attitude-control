#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>

#include "sac/propagation/Integrator.hpp"

using sac::attitude::Quaternion;
using sac::dynamics::RigidBodyState;
using sac::dynamics::RigidBodyStateDerivative;
using sac::propagation::eulerStep;
using sac::propagation::rk4Step;

namespace {
constexpr double kTol = 1e-9;
}

// --- eulerStep() ------------------------------------------------------------

TEST(Integrator, EulerStepPreservesStationaryState) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double dt = 0.1;

    const RigidBodyState state_prop = eulerStep(inertia_B, state, torque_B, dt);

    EXPECT_TRUE(state.q_BI.isApprox(state_prop.q_BI, kTol));
    EXPECT_TRUE(state_prop.omega_B.isZero(kTol));

}

TEST(Integrator, EulerStepWithZeroTimeStepPreservesState) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(1.0, 2.0, 3.0);

    const double dt = 0.0;

    const RigidBodyState state_prop = eulerStep(inertia_B, state, torque_B, dt);

    EXPECT_TRUE(state.q_BI.isApprox(state_prop.q_BI, kTol));
    EXPECT_TRUE(state.omega_B.isApprox(state_prop.omega_B, kTol));

}

TEST(Integrator, EulerStepKnownConstantRateUpdate) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 2.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double dt = 0.1;

    const RigidBodyState state_prop = eulerStep(inertia_B, state, torque_B, dt);

    const Quaternion q_expected(
        1.0 / std::sqrt(1.01),
        0.0,
        0.0,
        -0.1 / std::sqrt(1.01)
    );

    EXPECT_TRUE(q_expected.isApprox(state_prop.q_BI, kTol));
    EXPECT_TRUE(state_prop.q_BI.isUnit(kTol));
    EXPECT_TRUE(state_prop.omega_B.isApprox(state.omega_B, kTol));

}

TEST(Integrator, EulerStepFromRestWithAppliedTorque) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(2.0, 6.0, 12.0);

    const double dt = 0.1;

    const RigidBodyState state_prop = eulerStep(inertia_B, state, torque_B, dt);

    const Eigen::Vector3d omega_expected(0.1, 0.2, 0.3);

    EXPECT_TRUE(state_prop.q_BI.isApprox(state.q_BI, kTol));
    EXPECT_TRUE(state_prop.omega_B.isApprox(omega_expected, kTol));
}

TEST(Integrator, EulerSolutionConvergesWithTimeStepRefinement) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);

    const double dt_1 = 0.1;
    const double dt_2 = 0.05;

    RigidBodyState state_1 = state;
    RigidBodyState state_2 = state;

    for (int i = 0; i < 10; i++) {
        state_1 = eulerStep(inertia_B, state_1, torque_B, dt_1);
    }

    for (int i = 0; i < 20; i++) {
        state_2 = eulerStep(inertia_B, state_2, torque_B, dt_2);
    }

    const Quaternion q_exact(std::cos(0.25), 0.0, 0.0, -std::sin(0.25));

    const double errorCoarse = (state_1.q_BI.coeffs() - q_exact.coeffs()).stableNorm();
    const double errorFine = (state_2.q_BI.coeffs() - q_exact.coeffs()).stableNorm();

    EXPECT_LT(errorFine, errorCoarse);
    EXPECT_NEAR(errorCoarse / errorFine, 2.0, 0.1);

}

TEST(Integrator, EulerStepFromNonFiniteTimeStepThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(), Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        eulerStep(inertia_B, state, torque_B, nan),
        std::invalid_argument
    );

    EXPECT_THROW(
        eulerStep(inertia_B, state, torque_B, inf),
        std::invalid_argument
    );
}

TEST(Integrator, EulerStepFromNonUnitQuaternionThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion(2.0, 0.0, 0.0, 0.0),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    EXPECT_THROW(
        eulerStep(inertia_B, state, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, EulerStepFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 1.0, 0.0, 0.0,
                 0.0, 2.0, 0.0,
                 0.0, 0.0, 10.0;

    const RigidBodyState state{
        Quaternion::Identity(), Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    EXPECT_THROW(
        eulerStep(inertia_B, state, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, EulerStepFromNonFiniteAngularVelocityThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const RigidBodyState stateNaN{
        Quaternion::Identity(),
        Eigen::Vector3d(nan, 0.0, 0.0)
    };

    const RigidBodyState stateInf{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, inf, 0.0)
    };

    EXPECT_THROW(
        eulerStep(inertia_B, stateNaN, torque_B, 0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        eulerStep(inertia_B, stateInf, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, EulerStepFromNonFiniteTorqueThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(), Eigen::Vector3d::Zero()
    };

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Vector3d torqueNaN(nan, 0.0, 0.0);
    const Eigen::Vector3d torqueInf(0.0, inf, 0.0);

    EXPECT_THROW(
        eulerStep(inertia_B, state, torqueNaN, 0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        eulerStep(inertia_B, state, torqueInf, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, EulerStepFromOverflowingAngularVelocityThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(), Eigen::Vector3d::Zero()
    };

    const double max = std::numeric_limits<double>::max();
    const Eigen::Vector3d torque_B(max, 0.0, 0.0);

    EXPECT_THROW(
        eulerStep(inertia_B, state, torque_B, 2.0),
        std::runtime_error
    );
}

// --- rk4Step() --------------------------------------------------------------

TEST(Integrator, RK4StepPreservesStationnaryState) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double dt = 0.1;

    const RigidBodyState state_prop = rk4Step(inertia_B, state, torque_B, dt);

    EXPECT_TRUE(state.q_BI.isApprox(state_prop.q_BI, kTol));
    EXPECT_TRUE(state_prop.omega_B.isZero(kTol));
}

TEST(Integrator, RK4StepWithZeroTimeStepPreservesState) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(1.0, 2.0, 3.0);

    const double dt = 0.0;

    const RigidBodyState state_prop = rk4Step(inertia_B, state, torque_B, dt);

    EXPECT_TRUE(state.q_BI.isApprox(state_prop.q_BI, kTol));
    EXPECT_TRUE(state.omega_B.isApprox(state_prop.omega_B, kTol));
}

TEST(Integrator, RK4StepMatchesAnalytcalConstantRateSolution) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 2.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 0.0);

    const double dt = 0.1;

    const RigidBodyState state_prop = rk4Step(inertia_B, state, torque_B, dt);

    const Quaternion q_expected(std::cos(0.5 * 2.0 * dt), 0, 0, -std::sin(0.5 * 2.0 * dt));

    EXPECT_TRUE(state_prop.q_BI.isApprox(q_expected, 1e-6));
    EXPECT_TRUE(state_prop.q_BI.isUnit(kTol));
    EXPECT_TRUE(state_prop.omega_B.isApprox(state.omega_B, kTol));
}

TEST(Integrator, RK4StepFromRestWithAppliedTorque) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);

    const double dt = 0.1;

    const double theta = 0.5 * 1.0 * dt * dt;

    const RigidBodyState state_prop = rk4Step(inertia_B, state, torque_B, dt);

    const Quaternion q_expected(std::cos(theta / 2.0), 0, 0, -std::sin(theta / 2.0));

    const Eigen::Vector3d omega_expected(0.0, 0.0, 0.1);

    EXPECT_TRUE(state_prop.q_BI.isApprox(q_expected, 1e-6));
    EXPECT_TRUE(state_prop.omega_B.isApprox(omega_expected, kTol));
    EXPECT_TRUE(state_prop.q_BI.isUnit(kTol));
}

TEST(Integrator, RK4SolutionConvergesWithFourthOrder) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);

    const double dt_1 = 0.2;
    const double dt_2 = 0.1;

    RigidBodyState state_1 = state;
    RigidBodyState state_2 = state;

    for (int i = 0; i < 5; i++) {
        state_1 = rk4Step(inertia_B, state_1, torque_B, dt_1);
    }

    for (int i = 0; i < 10; i++) {
        state_2 = rk4Step(inertia_B, state_2, torque_B, dt_2);
    }

    const Quaternion q_exact(std::cos(0.25), 0.0, 0.0, -std::sin(0.25));

    const double errorCoarse = (state_1.q_BI.coeffs() - q_exact.coeffs()).stableNorm();
    const double errorFine = (state_2.q_BI.coeffs() - q_exact.coeffs()).stableNorm();

    EXPECT_LT(errorFine, errorCoarse);
    EXPECT_NEAR(errorCoarse / errorFine, 16.0, 0.5);
}

TEST(Integrator, RK4IsMoreAccurateThanEuler) {
    const Eigen::Matrix3d inertia_B = 4 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    const Eigen::Vector3d torque_B = Eigen::Vector3d(0.0, 0.0, 4.0);

    const double dt = 0.1;
    
    RigidBodyState state_euler = state;
    RigidBodyState state_rk4 = state;

    for (int i = 0; i < 10; i++) {
        state_euler = eulerStep(inertia_B, state_euler, torque_B, dt);
    }

    for (int i = 0; i < 10; i++) {
        state_rk4 = rk4Step(inertia_B, state_rk4, torque_B, dt);
    }

    const Quaternion q_exact(std::cos(0.25), 0.0, 0.0, -std::sin(0.25));

    const double errorEuler = (state_euler.q_BI.coeffs() - q_exact.coeffs()).stableNorm();
    const double errorRK4 = (state_rk4.q_BI.coeffs() - q_exact.coeffs()).stableNorm();

    EXPECT_LT(errorRK4, errorEuler / 100000.0);
}

TEST(Integrator, RK4StepFromNonFiniteTimeStepThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d::Zero()
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B, nan),
        std::invalid_argument
    );

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B, inf),
        std::invalid_argument
    );
}

TEST(Integrator, RK4StepFromNonUnitQuaternionThrows) {
    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const RigidBodyState state{
        Quaternion(2.0, 0.0, 0.0, 0.0),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, RK4StepFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 1.0, 0.0,  0.0,
                 0.0, 2.0,  0.0,
                 0.0, 0.0, 10.0;

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, RK4StepFromNonFiniteAngularVelocityThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const RigidBodyState state_NaN{
        Quaternion::Identity(),
        Eigen::Vector3d(nan, 2.0, 3.0)
    };

    const RigidBodyState state_inf{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, inf, 3.0)
    };

    EXPECT_THROW(
        rk4Step(inertia_B, state_NaN, torque_B, 0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        rk4Step(inertia_B, state_inf, torque_B, 0.1),
        std::invalid_argument
    );
}

TEST(Integrator, RK4StepFromNonFiniteTorqueThrows) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Matrix3d inertia_B = 4.0 * Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const Eigen::Vector3d torque_B_NaN(nan, 2.0, 3.0);
    const Eigen::Vector3d torque_B_inf(1.0, inf, 3.0);

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B_NaN, 0.1),
        std::invalid_argument
    );

    EXPECT_THROW(
        rk4Step(inertia_B, state, torque_B_inf, 0.1),
        std::invalid_argument
    );
}