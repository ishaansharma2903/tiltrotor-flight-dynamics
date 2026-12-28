#include "fdyn/core/propagator.hpp"

#include <Eigen/Core>
#include <cmath>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/integrator.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/rigid_body.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {

namespace {

constexpr double kInputQuaternionNormTolerance = 1.0e-6;
constexpr double kMinimumIntegratedQuaternionNorm = 1.0e-12;

}  // namespace

PropagationResult propagate_rigid_body(const RigidBodyState& initial_state,
                                       const MassProperties& mass_properties,
                                       const BodyWrench& body_wrench,
                                       const Eigen::Vector3d& gravity_n, double time_step_s) {
  PropagationResult result{};

  if (!std::isfinite(time_step_s) || time_step_s <= 0.0) {
    result.status = PropagationStatus::kInvalidTimeStep;
    return result;
  }

  if (!initial_state.position_n.allFinite() || !initial_state.velocity_b.allFinite() ||
      !initial_state.omega_b.allFinite()) {
    result.status = PropagationStatus::kInvalidInputState;
    return result;
  }

  if (!body_wrench.force_b.allFinite() || !body_wrench.moment_com_b.allFinite() ||
      !gravity_n.allFinite()) {
    result.status = PropagationStatus::kInvalidInput;
    return result;
  }

  if (!initial_state.q_nb.coeffs().allFinite()) {
    result.status = PropagationStatus::kInvalidQuaternion;
    return result;
  }

  const double input_quat_norm = initial_state.q_nb.norm();

  if (!std::isfinite(input_quat_norm) ||
      std::abs(input_quat_norm - 1.0) > kInputQuaternionNormTolerance) {
    result.status = PropagationStatus::kInvalidQuaternion;
    return result;
  }

  const StateVector state_vec = pack_state(initial_state);

  const auto derivative = [&mass_properties, &body_wrench, &gravity_n](
                              double /*stage_time_s*/, const StateVector& state_vector) {
    const RigidBodyState state = unpack_state(state_vector);
    const StateDerivative state_dot =
        compute_rigid_body_derivative(state, mass_properties, body_wrench, gravity_n);
    return pack_derivative(state_dot);
  };

  const StateVector state_new = rk4_step(state_vec, derivative, 0.0, time_step_s);

  if (!state_new.allFinite()) {
    result.status = PropagationStatus::kNonFiniteResult;
    return result;
  }

  result.state = unpack_state(state_new);
  const double raw_norm = result.state.q_nb.norm();

  if (!std::isfinite(raw_norm) || raw_norm <= kMinimumIntegratedQuaternionNorm) {
    result.status = PropagationStatus::kInvalidQuaternion;
    return result;
  }

  result.diagnostics.quaternion_norm_error_before_normalization = raw_norm - 1.0;
  result.state.q_nb.normalize();
  result.status = PropagationStatus::kSuccess;

  return result;
}

}  // namespace fdyn
