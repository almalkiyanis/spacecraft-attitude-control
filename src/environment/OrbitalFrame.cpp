#include "sac/environment/OrbitalFrame.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace sac::environment {
    constexpr double kCollinearityTol = 1e-12;

    Eigen::Matrix3d rtnRotationMatrix(const OrbitalState& state) {

        //Validate r_I and v_I components are all finite.
        if(!state.r_I.allFinite() || !state.v_I.allFinite()) {
            throw std::invalid_argument(
                "rtnRotationMatrix: radius and velocity components must be finite."    
            );
        }

        const double r_norm = state.r_I.stableNorm();
        const double v_norm = state.v_I.stableNorm();

        if(!std::isfinite(r_norm) || r_norm <= 0.0) {
            throw std::invalid_argument(
                "rtnRotationMatrix: radius norm must be finite and strictly greater than zero."
            );
        }

        if(!std::isfinite(v_norm) || v_norm <= 0.0) {
            throw std::invalid_argument(
                "rtnRotationMatrix: velocity norm must be finite and strictly greater than zero."
            );
        }

        const Eigen::Vector3d e_R = state.r_I / r_norm;

        const Eigen::Vector3d v_hat = state.v_I / v_norm;
        const Eigen::Vector3d normal = e_R.cross(v_hat);

        if(normal.norm() <= kCollinearityTol) {
            throw std::invalid_argument(
                "rtnRotationMatrix: radius and velocity must not be collinear."
            );
        }
        
        const Eigen::Vector3d e_N = normal.normalized();
        const Eigen::Vector3d e_T = e_N.cross(e_R);
        
        Eigen::Matrix3d R_OI;

        R_OI.row(0) = e_R.transpose();
        R_OI.row(1) = e_T.transpose();
        R_OI.row(2) = e_N.transpose();

        return R_OI;
    }




} // namespace sac::environment