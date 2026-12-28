#include "fdyn/core/rigid_body.hpp"

#include <Eigen/Core>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {

StateDerivative compute_rigid_body_derivative(const RigidBodyState& state,
                                              const MassProperties& mass_properties,
                                              const BodyWrench& body_wrench,
                                              const Eigen::Vector3d& gravity_n) {
  const Eigen::Vector3d& v_b = state.velocity_b;
  const Quaternion& q_nb = state.q_nb;

  // RK4 stage quaternions are not exactly unit length: rotate with a
  // normalized copy, but differentiate the original (q_dot is linear in q).
  const Quaternion q_unit = q_nb.normalized();
  const Eigen::Vector3d& omega_b = state.omega_b;

  const Eigen::Vector3d& force_b = body_wrench.force_b;
  const Eigen::Vector3d& moment_com_b = body_wrench.moment_com_b;

  const double mass = mass_properties.mass();
  const Eigen::Matrix3d& inertia_b = mass_properties.inertia_b();
  const Eigen::Matrix3d& inertia_inverse_b = mass_properties.inertia_inverse_b();

  const Eigen::Vector3d position_dot_n = rotate_body_to_navigation(q_unit, v_b);

  const Eigen::Vector3d velocity_dot_b =
      force_b / mass + rotate_navigation_to_body(q_unit, gravity_n) - omega_b.cross(v_b);

  const QuaternionDerivative q_dot_nb = body_rates_to_quat_derivative(q_nb, omega_b);

  const Eigen::Vector3d omega_dot_b =
      inertia_inverse_b * (moment_com_b - omega_b.cross(inertia_b * omega_b));

  StateDerivative state_dot;
  state_dot.position_dot_n = position_dot_n;
  state_dot.velocity_dot_b = velocity_dot_b;
  state_dot.q_dot_nb = q_dot_nb;
  state_dot.omega_dot_b = omega_dot_b;

  return state_dot;
}

}  // namespace fdyn
