#include "sac/environment/MagneticField.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/LU>

using sac::environment::dipoleMagneticField;

namespace {

constexpr double kTol = 1e-12;
const double pi = std::acos(-1.0);

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double inf = std::numeric_limits<double>::infinity();

}

TEST(MagneticField, MatchesAxialField) {
    const Eigen::Vector3d r_I(0.0, 0.0, 2.0);
    const Eigen::Vector3d dipole_I(0.0, 0.0, 8.0);

    const Eigen::Vector3d B_expected(0.0, 0.0, 2.0e-7);

    const Eigen::Vector3d B_I = dipoleMagneticField(r_I, dipole_I);

    EXPECT_TRUE(B_I.isApprox(B_expected, kTol));
}

TEST(MagneticField, MatchesEquatorField) {
    const Eigen::Vector3d r_I(2.0, 0.0, 0.0);
    const Eigen::Vector3d dipole_I(0.0, 0.0, 8.0);

    const Eigen::Vector3d B_expected(0.0, 0.0, -1.0e-7);

    const Eigen::Vector3d B_I = dipoleMagneticField(r_I, dipole_I);

    EXPECT_TRUE(B_I.isApprox(B_expected, kTol));
}

TEST(MagneticField, MatchesAnalyticalField) {
    const Eigen::Vector3d r_I(3.0, 4.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    const Eigen::Vector3d B_expected(6.08e-9, 9.44e-9, -4.0e-9);

    const Eigen::Vector3d B_I = dipoleMagneticField(r_I, dipole_I);

    EXPECT_TRUE(B_I.isApprox(B_expected, kTol));
}


TEST(MagneticField, FieldScalesWithInverseCubeOfRadius) {
    const Eigen::Vector3d r_I(3.0, 4.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    const Eigen::Vector3d B_I_r = dipoleMagneticField(r_I, dipole_I);
    const Eigen::Vector3d B_I_2r = dipoleMagneticField(2 * r_I, dipole_I);
    
    EXPECT_TRUE(B_I_r.isApprox(8 * B_I_2r, kTol));
   
}

TEST(MagneticField, FieldScalesLinearWithDipole) {
    const Eigen::Vector3d r_I(3.0, 4.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    const Eigen::Vector3d B_I_m = dipoleMagneticField(r_I, dipole_I);

    for (double scale  : {-3.0, 3.0}) {
    const Eigen::Vector3d B_I_scale = dipoleMagneticField(r_I, scale * dipole_I);
    
    EXPECT_TRUE(B_I_scale.isApprox(scale * B_I_m, kTol));
    }
   
}

TEST(MagneticField, FieldInvariantUnderRadialReversal) {
    const Eigen::Vector3d r_I(3.0, 4.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    const Eigen::Vector3d B_I_rp = dipoleMagneticField(r_I, dipole_I);
    const Eigen::Vector3d B_I_rm = dipoleMagneticField(-r_I, dipole_I);
    
    EXPECT_TRUE(B_I_rp.isApprox(B_I_rm, kTol));
   
}

TEST(MagneticField, ZeroFieldForZeroDipole) {
    const Eigen::Vector3d r_I(1e-110, 0.0, 0.0);
    const Eigen::Vector3d dipole_I(0.0, 0.0, 0.0);

    const Eigen::Vector3d B_I = dipoleMagneticField(r_I, dipole_I);

    EXPECT_TRUE(B_I.isZero(0.0));
   
}

TEST(MagneticField, RejectsZeroPosition) {
    const Eigen::Vector3d r_I(0.0, 0.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    EXPECT_THROW(
        dipoleMagneticField(r_I, dipole_I),
        std::invalid_argument
    );
}

TEST(MagneticField, RejectsNonFiniteInputs) {
    const Eigen::Vector3d r_I(3.0, 4.0, 0.0);
    const Eigen::Vector3d dipole_I(5.0, 5.0, 5.0);

    for (double invalid : {NaN, inf, -inf}) {
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d r_I_invalid(3.0, 4.0, 0.0);
            r_I_invalid[axis] = invalid;
            Eigen::Vector3d dipole_I_invalid(5.0, 5.0, 5.0);
            dipole_I_invalid[axis] = invalid;

            EXPECT_THROW(
                dipoleMagneticField(r_I_invalid, dipole_I),
                std::invalid_argument
            );
            EXPECT_THROW(
                dipoleMagneticField(r_I, dipole_I_invalid),
                std::invalid_argument
            );
        }
    }
}

TEST(MagneticField, RejectsOverflowingField) {
    const Eigen::Vector3d r_I(1e-110, 0.0, 0.0);
    const Eigen::Vector3d dipole_I(0.0, 0.0, 1.0);

    EXPECT_THROW(
        dipoleMagneticField(r_I, dipole_I),
        std::overflow_error
    );
}
