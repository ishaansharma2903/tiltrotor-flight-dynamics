#include "fdyn/quaternion.hpp"

namespace fdyn{
    QuaternionDerivative body_rates_to_quat_derivative(const Quaternion &q, const Eigen::Vector3d &omega) {
          // construct quaternion [0, omega] scaled by a factor 0.5 for q_dot = 1/2 * q * [0, omega]^T
          Quaternion scaled_w(0.0, 0.5*omega.x(), 0.5*omega.y(), 0.5*omega.z());
          Quaternion q_dot = q*scaled_w;
          QuaternionDerivative q_dot_converted (q_dot.w(), q_dot.x(), q_dot.y(), q_dot.z());
          return q_dot_converted;
    }

    Eigen::Vector3d rotate_body_to_navigation(const Quaternion &q_nb, const Eigen::Vector3d &v_b) {
          RotationMatrix m = q_nb.toRotationMatrix();
          Eigen::Vector3d v_n = m*v_b;
          return v_n;
    }

    Eigen::Vector3d rotate_navigation_to_body(const Quaternion &q_nb, const Eigen::Vector3d &v_n) {
          RotationMatrix m = q_nb.toRotationMatrix().transpose();
          Eigen::Vector3d v_b = m*v_n;
          return v_b;
    }


}
