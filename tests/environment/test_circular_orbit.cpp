#include "sac/environment/CircularOrbit.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>

using sac::environment::CircularOrbit;
using sac::environment::OrbitalState;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(CircularOrbit, MeanMotionMatchesAnalyticalSolution) {
    const double r = 4.0;
    const double mu = 16.0;

    const double n_expected = 0.5;

    const CircularOrbit orbit = CircularOrbit(r, mu);
    const double n = orbit.meanMotion();

    EXPECT_NEAR(n, n_expected, kTol);
}

TEST(CircularOrbit, PeriodMatchesAnalyticalSolution) {
    const double r = 4.0;
    const double mu = 16.0;

    const double T_expected = 4 * pi;

    const CircularOrbit orbit = CircularOrbit(r, mu);
    const double T = orbit.period();

    EXPECT_NEAR(T, T_expected, kTol);
}

TEST(CircularOrbit, InitialStateMatchesAnalyticalSolution) {
    const double r = 4.0;
    const double mu = 16.0;
    const double t = 0.0;

    const Eigen::Vector3d r_expected(4.0, 0.0, 0.0);
    const Eigen::Vector3d v_expected(0.0, 2.0, 0.0);   

    const CircularOrbit orbit = CircularOrbit(r, mu);

    const OrbitalState state = orbit.stateAt(t);
    
    EXPECT_TRUE(state.r_I.isApprox(r_expected, kTol));
    EXPECT_TRUE(state.v_I.isApprox(v_expected, kTol));

}

TEST(CircularOrbit, QuarterOrbitMatchesAnalyticalSolution) {
    const double r = 4.0;
    const double mu = 16.0;
    const double t = pi;

    const Eigen::Vector3d r_expected(0.0, 4.0, 0.0);
    const Eigen::Vector3d v_expected(-2.0, 0.0, 0.0);   

    const CircularOrbit orbit = CircularOrbit(r, mu);

    const OrbitalState state = orbit.stateAt(t);
    
    EXPECT_TRUE(state.r_I.isApprox(r_expected, kTol));
    EXPECT_TRUE(state.v_I.isApprox(v_expected, kTol));

}

TEST(CircularOrbit, OrbitalStateIsPeriodic) {
    const double r = 4.0;
    const double mu = 16.0;
    const double t = 1.37;
    const double T = 4.0 * pi;

    const CircularOrbit orbit = CircularOrbit(r, mu);

    const OrbitalState state_t = orbit.stateAt(t);
    const OrbitalState state_T = orbit.stateAt(t + T);
    
    EXPECT_TRUE(state_t.r_I.isApprox(state_T.r_I, kTol));
    EXPECT_TRUE(state_t.v_I.isApprox(state_T.v_I, kTol));

}

TEST(CircularOrbit, PreservesOrbitalRadiusAndSpeed) {
    const double r = 4.0;
    const double mu = 16.0;

    const CircularOrbit orbit = CircularOrbit(r, mu);

    for (double t: {0.0, 1.37, pi, 2.0 * pi, 4.0 * pi}) {
        const OrbitalState state = orbit.stateAt(t);
        
        EXPECT_NEAR(state.r_I.norm(), 4.0, kTol);
        EXPECT_NEAR(state.v_I.norm(), 2.0, kTol);
    }

}

TEST(CircularOrbit, PositionAndVelocityAreOrthogonal) {
    const double r = 4.0;
    const double mu = 16.0;

    const CircularOrbit orbit = CircularOrbit(r, mu);

    for (double t: {0.0, 1.37, pi, 2.0 * pi, 4.0 * pi}) {
        const OrbitalState state = orbit.stateAt(t);
        
        EXPECT_NEAR(state.r_I.dot(state.v_I), 0.0, kTol);
    }
    
}

TEST(CircularOrbit, PreservesSpecificOrbitalEnergyAndAngularMomentum) {
    const double r = 4.0;
    const double mu = 16.0;

    const double epsilon_expected = -2.0;
    const Eigen::Vector3d h_expected = Eigen::Vector3d(0.0, 0.0, 8.0);  

    const CircularOrbit orbit = CircularOrbit(r, mu);

    for (double t: {0.0, 1.37, pi, 2.0 * pi, 4.0 * pi}) {
        const OrbitalState state = orbit.stateAt(t);
        
        const double epsilon = state.v_I.squaredNorm() / 2.0 - mu / state.r_I.norm();
        const Eigen::Vector3d h_I = state.r_I.cross(state.v_I); 
        
        EXPECT_NEAR(epsilon, epsilon_expected, kTol);
        EXPECT_TRUE(h_I.isApprox(h_expected, kTol));
    }
    
}

TEST(CircularOrbit, RejectsInvalidRadiusAndMu) {
    for (double invalid: {0.0, -1.0, NaN, inf, -inf}) {
        
        EXPECT_THROW(
            CircularOrbit(invalid, 16.0),
            std::invalid_argument
        );
        EXPECT_THROW(
            CircularOrbit(4.0, invalid),
            std::invalid_argument
        );        

    }
}

TEST(CircularOrbit, RejectsInvalidTime) {

    const double r = 4.0;
    const double mu = 16.0;

    const CircularOrbit orbit = CircularOrbit(r, mu);

    for (double invalid: {NaN, inf, -inf}) {
        
        EXPECT_THROW(
            orbit.stateAt(invalid),
            std::invalid_argument
        );
    }
}

TEST(CircularOrbit, SupportsNegativeTime) {
    const double r = 4.0;
    const double mu = 16.0;
    const double t = -pi;

    const Eigen::Vector3d r_expected(0.0, -4.0, 0.0);
    const Eigen::Vector3d v_expected(2.0, 0.0, 0.0);   

    const CircularOrbit orbit = CircularOrbit(r, mu);

    const OrbitalState state = orbit.stateAt(t);
    
    EXPECT_TRUE(state.r_I.isApprox(r_expected, kTol));
    EXPECT_TRUE(state.v_I.isApprox(v_expected, kTol));

}