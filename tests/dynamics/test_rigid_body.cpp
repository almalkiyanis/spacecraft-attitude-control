#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>

#include "sac/attitude/Quaternion.hpp"
#include "sac/attitude/Rotation.hpp"
#include "sac/dynamics/RigidBody.hpp"

using sac::attitude::AxisAngle;
using sac::attitude::EulerAngles;
using sac::attitude::Quaternion;

using sac::attitude::axisAngleToRotationMatrix;
using sac::attitude::eulerZYXToRotationMatrix;
using sac::attitude::rotationMatrixToEulerZYX;
using sac::attitude::rotationMatrixDerivative;
using sac::dynamics::stateDerivative;

using sac::dynamics::isValidInertiaTensor;
using sac::dynamics::angularMomentum;
using sac::dynamics::rotationalKineticEnergy;
using sac::dynamics::angularVelocityDerivative;


using sac::dynamics::RigidBodyState;
using sac::dynamics::RigidBodyStateDerivative;

namespace {
constexpr double kTol = 1e-9;
const double kPi = std::acos(-1.0);
}

// --- isValidInertiaTensor() ---------------------------------------------------------

TEST(RigidBody, ValidDiagonalInertiaTensor) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    
    EXPECT_TRUE(isValidInertiaTensor(inertia_B));
}

TEST(RigidBody, ValidNonDiagonalInertiaTensor) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.5, -0.5, 0.0,
                 -0.5, 2.5, 0.0,
                  0.0, 0.0, 4.0;

    EXPECT_TRUE(isValidInertiaTensor(inertia_B));    
}

TEST(RigidBody, ValidPlanarInertiaTensor) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 5.0;
    
    EXPECT_TRUE(isValidInertiaTensor(inertia_B));
}    

TEST(RigidBody, NonSymmetricInertiaTensorIsRejected) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 4.0, 1.0, 0.0,
                 0.0, 5.0, 0.0,
                 0.0, 0.0, 6.0;
    
    EXPECT_FALSE(isValidInertiaTensor(inertia_B));
}    

TEST(RigidBody, SingularInertiaTensorIsRejected) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.5, -2.5, 0.0,
                 -2.5, 2.5, 0.0,
                  0.0, 0.0, 5.0;
        
    EXPECT_FALSE(isValidInertiaTensor(inertia_B));
}    

TEST(RigidBody, NegativePrincipalMomentIsRejected) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 1.5, -2.5, 0.0,
                 -2.5, 1.5, 0.0,
                  0.0, 0.0, 4.0;
        
    EXPECT_FALSE(isValidInertiaTensor(inertia_B));

}

TEST(RigidBody, TriangleInequalityViolationIsRejected) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 22.0, -20.0, 14.0,
                 -20.0, 46.0, -34.0,
                  14.0, -34.0, 49.0;
            
    EXPECT_FALSE(isValidInertiaTensor(inertia_B / 9.0));

}

TEST(RigidBody, NonFiniteInertiaTensorIsRejected) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
   
    Eigen::Matrix3d inertia_B_inf;
    inertia_B_inf << 5.0, inf, 0.0,
                 inf, 6.0, 0.0,
                 0.0, 0.0, 7.0;

    Eigen::Matrix3d inertia_B_NaN;
    inertia_B_NaN << nan, 0.0, 0.0,
                 0.0, 6.0, 0.0,
                 0.0, 0.0, 7.0;
    
    EXPECT_FALSE(isValidInertiaTensor(inertia_B_inf));
    EXPECT_FALSE(isValidInertiaTensor(inertia_B_NaN));
} 

// --- angularMomentum() -----------------------------------------------------

TEST(RigidBody, ZeroAngularVelocityProducesZeroMomentum) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();

    const Eigen::Vector3d momentum = angularMomentum(inertia_B, omega_B);

    EXPECT_TRUE(momentum.isZero(kTol));
}

TEST(RigidBody, AngularMomentumWithDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    const Eigen::Vector3d expected(2.0, 6.0, 12.0);

    EXPECT_TRUE(angularMomentum(inertia_B, omega_B).isApprox(expected, kTol));
}

TEST(RigidBody, AngularMomentumWithNonDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    const Eigen::Vector3d expected(1.5, 4.5, 12.0);

    EXPECT_TRUE(angularMomentum(inertia_B, omega_B).isApprox(expected, kTol));
}

TEST(RigidBody, AngularMomentumFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  1.0,  0.0,  0.0,
                  0.0,  2.0,  0.0,
                  0.0,  0.0,  10.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    EXPECT_THROW(
        angularMomentum(inertia_B, omega_B),
        std::invalid_argument
    );
}

TEST(RigidBody, AngularMomentumFromNonFiniteAngularVelocityThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
   
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const Eigen::Vector3d omega_B_NaN(nan, 2.0, 3.0);
    const Eigen::Vector3d omega_B_inf(1.0, inf, 3.0);
    
    EXPECT_THROW(
        angularMomentum(inertia_B, omega_B_NaN),
        std::invalid_argument
    );
    EXPECT_THROW(
        angularMomentum(inertia_B, omega_B_inf),
        std::invalid_argument
    );
} 

// --- rotationalKineticEnergy() ----------------------------------------------

TEST(RigidBody, ZeroAngularVelocityProducesZeroEnergy) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();

    const double T = rotationalKineticEnergy(inertia_B, omega_B);

    EXPECT_NEAR(T, 0.0, kTol);
}

TEST(RigidBody, RotationalKineticEnergyWithDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    const double T_expected = 25.0;

    EXPECT_NEAR(rotationalKineticEnergy(inertia_B, omega_B), T_expected, kTol);
}

TEST(RigidBody, RotationalKineticEnergyWithNonDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    const double T_expected = 23.25;

    EXPECT_NEAR(rotationalKineticEnergy(inertia_B, omega_B), T_expected, kTol);
}

TEST(RigidBody, RotationalKineticEnergyScalesQuadraticallyWithAngularVelocity) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    EXPECT_NEAR(
        rotationalKineticEnergy(inertia_B, 2 * omega_B), 
        4 * rotationalKineticEnergy(inertia_B, omega_B), 
        kTol
    );
}

TEST(RigidBody, RotationalKineticEnergyFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  1.0,  0.0,  0.0,
                  0.0,  2.0,  0.0,
                  0.0,  0.0,  10.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);

    EXPECT_THROW(
        rotationalKineticEnergy(inertia_B, omega_B),
        std::invalid_argument
    );
}

TEST(RigidBody, RotationalKineticEnergyFromNonFiniteAngularVelocityThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
   
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const Eigen::Vector3d omega_B_NaN(nan, 2.0, 3.0);
    const Eigen::Vector3d omega_B_inf(1.0, inf, 3.0);
    
    EXPECT_THROW(
        rotationalKineticEnergy(inertia_B, omega_B_NaN),
        std::invalid_argument
    );
    EXPECT_THROW(
        rotationalKineticEnergy(inertia_B, omega_B_inf),
        std::invalid_argument
    );
} 

// --- angularVelocityDerivative() --------------------------------------------

TEST(RigidBody, SphericalInertiaWithoutTorqueProducesZeroDerivative) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  4.0,  0.0,  0.0,
                  0.0,  4.0,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d torque_B(0.0, 0.0, 0.0);

    EXPECT_TRUE(angularVelocityDerivative(inertia_B, omega_B, torque_B).isZero(kTol));
}

TEST(RigidBody, TorqueFreeNonPrincipalAxisProducesAngularAcceleration) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.0,  0.0,  0.0,
                  0.0,  3.0,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 1.0, 0.0);
    const Eigen::Vector3d torque_B(0.0, 0.0, 0.0);
    const Eigen::Vector3d expected(0.0, 0.0, -0.25);

    EXPECT_TRUE(angularVelocityDerivative(inertia_B, omega_B, torque_B).isApprox(expected, kTol));
}

TEST(RigidBody, TorqueFreePrincipalAxisProducesZeroDerivative) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.0,  0.0,  0.0,
                  0.0,  3.0,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(0.0, 2.0, 0.0);
    const Eigen::Vector3d torque_B(0.0, 0.0, 0.0);
    
    EXPECT_TRUE(angularVelocityDerivative(inertia_B, omega_B, torque_B).isZero(kTol));
}

TEST(RigidBody, AppliedTorqueWithNonDiagonalInertia) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(0.0, 0.0, 0.0);
    const Eigen::Vector3d torque_B(1.5, 4.5, 12.0);
    const Eigen::Vector3d expected(1.0, 2.0, 3.0);

    EXPECT_TRUE(angularVelocityDerivative(inertia_B, omega_B, torque_B).isApprox(expected, kTol));
}

TEST(RigidBody, AppliedTorqueAndGiroscopicCoupling) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(0.0, 2.0, 0.0);
    const Eigen::Vector3d torque_B(1.5, 4.5, 12.0);
    const Eigen::Vector3d expected(1.0, 2.0, 2.5);

    EXPECT_TRUE(angularVelocityDerivative(inertia_B, omega_B, torque_B).isApprox(expected, kTol));
}

TEST(RigidBody, TorqueFreeMotionConservesKineticEnergy) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d torque_B(0.0, 0.0, 0.0);
    const double T_dot = angularMomentum(inertia_B, omega_B).dot(
        angularVelocityDerivative(inertia_B, omega_B, torque_B));

    EXPECT_NEAR(T_dot, 0.0, kTol);
}

TEST(RigidBody, TorqueFreeMotionConservesInertialAngularMomentum) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d torque_B(0.0, 0.0, 0.0);

    const Eigen::Vector3d omega_B_dot = angularVelocityDerivative(inertia_B, omega_B, torque_B);
    const Eigen::Vector3d H_B = angularMomentum(inertia_B, omega_B);

    const Eigen::Vector3d result = inertia_B * omega_B_dot + omega_B.cross(H_B);
    EXPECT_TRUE(result.isZero(kTol));
}

TEST(RigidBody, AppliedTorqueSatisfiesPowerBalance) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  2.5, -0.5,  0.0,
                 -0.5,  2.5,  0.0,
                  0.0,  0.0,  4.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d torque_B(1.2, -3.0, 5.0);

    const Eigen::Vector3d omega_B_dot = angularVelocityDerivative(inertia_B, omega_B, torque_B);
    const Eigen::Vector3d H_B = angularMomentum(inertia_B, omega_B);

    const double rhs = torque_B.dot(omega_B);
    const double lhs = omega_B_dot.dot(H_B);
    
    EXPECT_NEAR(rhs, lhs, kTol);
}

TEST(RigidBody, AngularVelocityDerivativeFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B <<  1.0,  0.0,  0.0,
                  0.0,  2.0,  0.0,
                  0.0,  0.0,  10.0;
    const Eigen::Vector3d omega_B(1.0, 2.0, 3.0);
    const Eigen::Vector3d torque_B(1.2, -3.0, 5.0);

    EXPECT_THROW(
        angularVelocityDerivative(inertia_B, omega_B, torque_B),
        std::invalid_argument
    );
}

TEST(RigidBody, AngularVelocityDerivativeFromNonFiniteAngularVelocityThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
   
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const Eigen::Vector3d omega_B_NaN(nan, 2.0, 3.0);
    const Eigen::Vector3d omega_B_inf(1.0, inf, 3.0);

    const Eigen::Vector3d torque_B(1.2, -3.0, 5.0);
    
    EXPECT_THROW(
        angularVelocityDerivative(inertia_B, omega_B_NaN, torque_B),
        std::invalid_argument
    );
    EXPECT_THROW(
        angularVelocityDerivative(inertia_B, omega_B_inf, torque_B),
        std::invalid_argument
    );
} 

TEST(RigidBody, AngularVelocityDerivativeFromNonFiniteTorqueThrows) {
    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
   
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;

    const Eigen::Vector3d torque_B_NaN(nan, 2.0, 3.0);
    const Eigen::Vector3d torque_B_inf(1.0, inf, 3.0);

    const Eigen::Vector3d omega_B(1.2, -3.0, 5.0);
    
    EXPECT_THROW(
        angularVelocityDerivative(inertia_B, omega_B, torque_B_NaN),
        std::invalid_argument
    );
    EXPECT_THROW(
        angularVelocityDerivative(inertia_B, omega_B, torque_B_inf),
        std::invalid_argument
    );
} 

// --- stateDerivative() ------------------------------------------------------

TEST(RigidBody, StationaryRigidBodyProducesZeroDerivative) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const RigidBodyStateDerivative state_dot = stateDerivative(
        inertia_B,
        RigidBodyState{q, omega_B},
        torque_B
    );

    EXPECT_TRUE(state_dot.omega_B_dot.isZero(kTol));
    EXPECT_TRUE(state_dot.q_BI_dot.coeffs().isZero(kTol));
}

TEST(RigidBody, TorqueFreeSphericalBodyProducesConstantAngularRate) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    Eigen::Matrix3d inertia_B;
    inertia_B << 4.0, 0.0, 0.0,
                 0.0, 4.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B(0.0, 0.0, 2.0);
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const Quaternion q_dot_expected(0.5, 0.5, -0.5, -0.5);

    const RigidBodyStateDerivative state_dot = stateDerivative(
        inertia_B,
        RigidBodyState{q, omega_B},
        torque_B
    );

    EXPECT_TRUE(state_dot.omega_B_dot.isZero(kTol));
    EXPECT_TRUE(state_dot.q_BI_dot.isApprox(q_dot_expected, kTol));
}

TEST(RigidBody, TorqueFreeAsymmetricBodyProducesCoupledDerivative) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B(1.0, 1.0, 0.0);
    const Eigen::Vector3d torque_B = Eigen::Vector3d::Zero();

    const Quaternion q_dot_expected(0.5, -0.5, 0.0, 0.0);
    const Eigen::Vector3d omega_B_dot_expected(0.0, 0.0, -0.25);

    const RigidBodyStateDerivative state_dot = stateDerivative(
        inertia_B,
        RigidBodyState{q, omega_B},
        torque_B
    );

    EXPECT_TRUE(state_dot.omega_B_dot.isApprox(omega_B_dot_expected, kTol));
    EXPECT_TRUE(state_dot.q_BI_dot.isApprox(q_dot_expected, kTol));
}

TEST(RigidBody, AppliedTorqueFromRestProducesAngularAcceleration) {
    const Quaternion q(0.5, 0.5, 0.5, 0.5);
    Eigen::Matrix3d inertia_B;
    inertia_B << 2.0, 0.0, 0.0,
                 0.0, 3.0, 0.0,
                 0.0, 0.0, 4.0;
    const Eigen::Vector3d omega_B = Eigen::Vector3d::Zero();
    const Eigen::Vector3d torque_B(2.0, 6.0, 12.0);

    const Eigen::Vector3d omega_B_dot_expected(1.0, 2.0, 3.0);

    const RigidBodyStateDerivative state_dot = stateDerivative(
        inertia_B,
        RigidBodyState{q, omega_B},
        torque_B
    );

    EXPECT_TRUE(state_dot.omega_B_dot.isApprox(omega_B_dot_expected, kTol));
    EXPECT_TRUE(state_dot.q_BI_dot.coeffs().isZero(kTol));
}

TEST(RigidBody, StateDerivativeFromNonUnitQuaternionThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const Eigen::Vector3d torque_B(1.0, 2.0, 3.0);

    const RigidBodyState state{
        Quaternion(2.0, 0.0, 0.0, 0.0),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    EXPECT_THROW(
        stateDerivative(inertia_B, state, torque_B),
        std::invalid_argument
    );
}

TEST(RigidBody, StateDerivativeFromInvalidInertiaThrows) {
    Eigen::Matrix3d inertia_B;
    inertia_B << 1.0, 0.0, 0.0,
                 0.0, 2.0, 0.0,
                 0.0, 0.0, 10.0;

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const Eigen::Vector3d torque_B(1.0, 2.0, 3.0);

    EXPECT_THROW(
        stateDerivative(inertia_B, state, torque_B),
        std::invalid_argument
    );
}

TEST(RigidBody, StateDerivativeFromNonFiniteAngularVelocityThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();
    const Eigen::Vector3d torque_B(1.0, 2.0, 3.0);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const RigidBodyState stateNaN{
        Quaternion::Identity(),
        Eigen::Vector3d(nan, 2.0, 3.0)
    };

    const RigidBodyState stateInf{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, inf, 3.0)
    };

    EXPECT_THROW(
        stateDerivative(inertia_B, stateNaN, torque_B),
        std::invalid_argument
    );

    EXPECT_THROW(
        stateDerivative(inertia_B, stateInf, torque_B),
        std::invalid_argument
    );
}

TEST(RigidBody, StateDerivativeFromNonFiniteTorqueThrows) {
    const Eigen::Matrix3d inertia_B = Eigen::Matrix3d::Identity();

    const RigidBodyState state{
        Quaternion::Identity(),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    const Eigen::Vector3d torqueNaN(nan, 2.0, 3.0);
    const Eigen::Vector3d torqueInf(1.0, inf, 3.0);

    EXPECT_THROW(
        stateDerivative(inertia_B, state, torqueNaN),
        std::invalid_argument
    );

    EXPECT_THROW(
        stateDerivative(inertia_B, state, torqueInf),
        std::invalid_argument
    );
}