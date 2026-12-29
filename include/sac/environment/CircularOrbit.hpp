#pragma once

#include <Eigen/Core>

namespace sac::environment {

// Orbital position and velocity expressed in the inertial frame.
struct OrbitalState {
    Eigen::Vector3d r_I; // Position [m].
    Eigen::Vector3d v_I; // Velocity [m/s].
};

// Analytical model of a circular, equatorial, prograde orbit.
// The orbital plane coincides with the inertial XY plane.
// At t = 0, the spacecraft lies on the positive inertial X-axis.
class CircularOrbit {
private:
    double radius_; // Orbital radius from the central body's center [m].
    double mu_;     // Standard gravitational parameter [m^3/s^2].

public:
    // Construct an orbit with finite, strictly positive parameters.
    CircularOrbit(double radius, double mu);

    // Return the orbital mean motion [rad/s].
    double meanMotion() const;

    // Return the orbital period [s].
    double period() const;

    // Return the analytical orbital state at time t [s].
    OrbitalState stateAt(double time) const;
};

} // namespace sac::environment