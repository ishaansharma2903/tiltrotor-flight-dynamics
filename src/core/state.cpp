#include "fdyn/core/state.hpp"

namespace fdyn {
StateVector pack_state(const RigidBodyState &state) {
  StateVector state_vec;
  state_vec.segment<3>(kPositionIndex) = state.position_n;
  state_vec.segment<3>(kVelocityIndex) = state.velocity_b;
  state_vec.segment<4>(kQuaternionIndex) << state.q_nb.w(), state.q_nb.x(), state.q_nb.y(),
      state.q_nb.z();
  state_vec.segment<3>(kOmegaIndex) = state.omega_b;
  return state_vec;
}

RigidBodyState unpack_state(const StateVector &state_vec) {
  RigidBodyState state;
  state.position_n = state_vec.segment<3>(kPositionIndex);
  state.velocity_b = state_vec.segment<3>(kVelocityIndex);
  state.q_nb.w() = state_vec(kQuaternionIndex);
  state.q_nb.x() = state_vec(kQuaternionIndex + 1);
  state.q_nb.y() = state_vec(kQuaternionIndex + 2);
  state.q_nb.z() = state_vec(kQuaternionIndex + 3);
  state.omega_b = state_vec.segment<3>(kOmegaIndex);
  return state;
}

StateVector pack_derivative(const StateDerivative &state_dot) {
  StateVector state_vec_dot;
  state_vec_dot.segment<3>(kPositionIndex) = state_dot.position_dot_n;
  state_vec_dot.segment<3>(kVelocityIndex) = state_dot.velocity_dot_b;
  state_vec_dot.segment<4>(kQuaternionIndex) = state_dot.q_dot_nb;
  state_vec_dot.segment<3>(kOmegaIndex) = state_dot.omega_dot_b;
  return state_vec_dot;
}

StateDerivative unpack_derivative(const StateVector &state_vec_dot) {
  StateDerivative state_dot;
  state_dot.position_dot_n = state_vec_dot.segment<3>(kPositionIndex);
  state_dot.velocity_dot_b = state_vec_dot.segment<3>(kVelocityIndex);
  state_dot.q_dot_nb = state_vec_dot.segment<4>(kQuaternionIndex);
  state_dot.omega_dot_b = state_vec_dot.segment<3>(kOmegaIndex);
  return state_dot;
}

}  // namespace fdyn
