#include "sac/environment/OrbitalFrame.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::environment::OrbitalState;
using sac::environment::rtnRotationMatrix;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(OrbitalFrame, InitialOrbitalFrameIsIdentity) {
    const OrbitalState state{
        Eigen::Vector3d(4.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 2.0, 0.0)
    };

    const Eigen::Matrix3d R_expected = Eigen::Matrix3d::Identity();

    const Eigen::Matrix3d R_OI = rtnRotationMatrix(state);

    EXPECT_TRUE(R_OI.isApprox(R_expected, kTol));
}

TEST(OrbitalFrame, QuarterOrbitFrameMatchesAnalyticalSolution) {
    const OrbitalState state{
        Eigen::Vector3d(0.0, 4.0, 0.0),
        Eigen::Vector3d(-2.0, 0.0, 0.0)
    };

    Eigen::Matrix3d R_expected;
    R_expected << 0.0, 1.0, 0.0,
                  -1.0, 0.0, 0.0,
                  0.0, 0.0, 1.0;

    const Eigen::Matrix3d R_OI = rtnRotationMatrix(state);

    EXPECT_TRUE(R_OI.isApprox(R_expected, kTol));
}

TEST(OrbitalFrame, OrbitalFrameIsProperRotation) {
    const OrbitalState state{
        Eigen::Vector3d(2.0, 3.0, 4.0),
        Eigen::Vector3d(-1.0, 2.0, 0.5)
    };

    const Eigen::Matrix3d R_OI = rtnRotationMatrix(state);

    EXPECT_TRUE((R_OI * R_OI.transpose()).isApprox(
        Eigen::Matrix3d::Identity(), kTol
    ));

    EXPECT_NEAR(R_OI.determinant(), 1.0, kTol);
}

TEST(OrbitalFrame, MapsPositionToRadialAxis) {
    const OrbitalState state{
        Eigen::Vector3d(2.0, 3.0, 4.0),
        Eigen::Vector3d(-1.0, 2.0, 0.5)
    };

    const Eigen::Matrix3d R_OI = rtnRotationMatrix(state);

    const Eigen::Vector3d r_O = R_OI * state.r_I;
    const Eigen::Vector3d r_e(std::sqrt(29), 0.0, 0.0);

    EXPECT_TRUE(r_O.isApprox(r_e, kTol));
}

TEST(OrbitalFrame, MapsVelocityToOrbitalPlane) {
    const OrbitalState state{
        Eigen::Vector3d(2.0, 3.0, 4.0),
        Eigen::Vector3d(-1.0, 2.0, 0.5)
    };

    const double v_r = 6.0 / std::sqrt(29.0);
    const double v_t = std::sqrt(21.0 / 4.0 - 36.0 / 29.0);

    const Eigen::Matrix3d R_OI = rtnRotationMatrix(state);

    const Eigen::Vector3d v_O = R_OI * state.v_I;
    const Eigen::Vector3d v_e(v_r, v_t, 0.0);

    EXPECT_TRUE(v_O.isApprox(v_e, kTol));
}

TEST(OrbitalFrame, OrbitalFrameIsInvariantUnderPositiveScaling) {
    const OrbitalState state{
        Eigen::Vector3d(2.0, 3.0, 4.0),
        Eigen::Vector3d(-1.0, 2.0, 0.5)
    };
    const Eigen::Matrix3d R_expected = rtnRotationMatrix(state);
    for (double scale : {1e200, 1e-200}) {
        const OrbitalState scaled_state{
            scale * state.r_I,
            scale * state.v_I
        };

        const Eigen::Matrix3d R_OI =
            rtnRotationMatrix(scaled_state);

        EXPECT_TRUE(R_OI.isApprox(R_expected, kTol));
    }
}

TEST(OrbitalFrame, RejectsZeroPositionOrVelocity) {
    const OrbitalState state_1{
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(4.0, 0.0, 0.0)
    };

    const OrbitalState state_2{
        Eigen::Vector3d(0.0, 2.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0)
    };

    EXPECT_THROW(
        rtnRotationMatrix(state_1),
        std::invalid_argument
    );
    EXPECT_THROW(
        rtnRotationMatrix(state_2),
        std::invalid_argument
    );
}

TEST(OrbitalFrame, RejectsNonFiniteState) {
    
    for (double invalid : {NaN, inf, -inf}) {
        const OrbitalState state_1{
            Eigen::Vector3d(invalid, 2.0, 0.0),
            Eigen::Vector3d(4.0, 0.0, 0.0)
        };

        const OrbitalState state_2{
            Eigen::Vector3d(0.0, 2.0, 0.0),
            Eigen::Vector3d(4.0, invalid, 0.0)
        };

        EXPECT_THROW(
            rtnRotationMatrix(state_1),
            std::invalid_argument
        );
        EXPECT_THROW(
            rtnRotationMatrix(state_2),
            std::invalid_argument
        );
    }
}

TEST(OrbitalFrame, RejectsCollinearState) {
    const OrbitalState state{
        Eigen::Vector3d(1.0, 2.0, 3.0),
        Eigen::Vector3d(1.0, 2.0, 3.0)
    };

    const OrbitalState antiparallel{
        state.r_I,
        -state.v_I
    };

    EXPECT_THROW(
        rtnRotationMatrix(state),
        std::invalid_argument
    );

    EXPECT_THROW(
        rtnRotationMatrix(antiparallel),
        std::invalid_argument
    );
}

TEST(OrbitalFrame, RejectsNearCollinearState) {
    const OrbitalState state{
        Eigen::Vector3d(1.0, 0.0, 0.0),
        Eigen::Vector3d(1.0, 1e-13, 0.0)
    };

    EXPECT_THROW(
        rtnRotationMatrix(state),
        std::invalid_argument
    );
}
