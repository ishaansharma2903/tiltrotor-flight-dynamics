#include <Eigen/Geometry>

namespace fdyn {
    using Quaternion = Eigen::Quaterniond;
    using RotationMatrix = Eigen::Matrix3d;
    using QuaternionDerivative = Eigen::Vector4d;
    QuaternionDerivative body_rates_to_quat_derivative(const Quaternion &q, const Eigen::Vector3d &omega);
}
