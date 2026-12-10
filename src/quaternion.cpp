#include "fdyn/quaternion.hpp"

namespace fdyn{
    QuaternionDerivative body_rates_to_quat_derivative(const Quaternion &q_nb, const Eigen::Vector3d &omega_b) {
          // construct quaternion [0, omega_b] scaled by a factor 0.5 for q_dot = 1/2 * q_nb * [0, omega_b]^T
          Quaternion scaled_w(0.0, 0.5*omega_b.x(), 0.5*omega_b.y(), 0.5*omega_b.z());
          Quaternion q_dot = q_nb*scaled_w;
          QuaternionDerivative q_dot_converted (q_dot.w(), q_dot.x(), q_dot.y(), q_dot.z());
          return q_dot_converted;
    }

    Eigen::Vector3d rotate_body_to_navigation(const Quaternion &q_nb, const Eigen::Vector3d &v_b) {
          Eigen::Matrix3d m = q_nb.toRotationMatrix();
          Eigen::Vector3d v_n = m*v_b;
          return v_n;
    }

    Eigen::Vector3d rotate_navigation_to_body(const Quaternion &q_nb, const Eigen::Vector3d &v_n) {
          Eigen::Matrix3d m = q_nb.toRotationMatrix().transpose();
          Eigen::Vector3d v_b = m*v_n;
          return v_b;
    }
}
