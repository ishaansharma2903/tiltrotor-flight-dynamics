#pragma once

namespace fdyn {

/**
 * @brief Advances a numerical state by one classical RK4 integration step.
 *
 * @tparam State Numerical state-vector type supporting vector addition
 *               and scalar multiplication.
 * @tparam DerivativeFunction Callable accepting (time, state) and returning
 *                             the corresponding state derivative.
 *
 * @param state Current state.
 * @param derivative Function evaluating the state derivative.
 * @param time Initial time of the integration step [s].
 * @param dt Integration timestep [s].
 *
 * @return State advanced by one RK4 timestep.
 */
template <typename State, typename DerivativeFunction>
[[nodiscard]] State rk4_step(const State& state, const DerivativeFunction& derivative, double time,
                             double dt) {
  const State k1 = derivative(time, state);

  const State state_2 = state + (0.5 * dt) * k1;
  const State k2 = derivative(time + 0.5 * dt, state_2);

  const State state_3 = state + (0.5 * dt) * k2;
  const State k3 = derivative(time + 0.5 * dt, state_3);

  const State state_4 = state + dt * k3;
  const State k4 = derivative(time + dt, state_4);

  const State weighted_sum = k1 + 2.0 * k2 + 2.0 * k3 + k4;

  return state + (dt / 6.0) * weighted_sum;
}

}  // namespace fdyn
