#include "sac/environment/CircularOrbit.hpp"

#include <cmath>
#include <stdexcept>

const double pi = std::acos(-1.0);

namespace sac::environment {

CircularOrbit::CircularOrbit(double radius, double mu)
    : radius_(radius), mu_(mu)
{
    if(!std::isfinite(radius) || radius <= 0.0) {
        throw std::invalid_argument(
            "CircularOrbit: radius must be finite and strictly greater than zero. "
        );
    }

    if(!std::isfinite(mu) || mu <= 0.0) {
        throw std::invalid_argument(
            "CircularOrbit: mu must be finite and strictly greater than zero. "
        );
    }
}

double CircularOrbit::meanMotion() const {
    return std::sqrt(mu_ / radius_) / radius_;
}

double CircularOrbit::period() const {
    const double n = meanMotion();
    return 2 * pi / n;
}

OrbitalState CircularOrbit::stateAt(double time) const {

    if(!std::isfinite(time)){
        throw std::invalid_argument(
            "CircularOrbit::stateAt: time must be finite."
        );
    }

    const double n = meanMotion();
    const double theta = n * time;
    
    const Eigen::Vector3d r_I = radius_ * Eigen::Vector3d(
        std::cos(theta),
        std::sin(theta),
        0.0
    );
    const Eigen::Vector3d v_I = radius_ * n * Eigen::Vector3d(
        -std::sin(theta),
        std::cos(theta),
        0.0
    );

    return {r_I, v_I};
}

} // namespace sac::environment