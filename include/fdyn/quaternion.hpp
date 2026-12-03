#include <Eigen/Geometry>

namespace fdyn {
    using Quaternion = Eigen::Quaterniond;
    using RotationMatrix = Eigen::Matrix3d;
    using QuaternionDerivative = Eigen::Vector4d;
    QuaternionDerivative body_rates_to_quat_derivative(const Quaternion &q, const Eigen::Vector3d &omega);
    Eigen::Vector3d rotate_body_to_navigation(const Quaternion &q_nb, const Eigen::Vector3d &v_b);
    Eigen::Vector3d rotate_navigation_to_body(const Quaternion &q_nb, const Eigen::Vector3d &v_n);
}
