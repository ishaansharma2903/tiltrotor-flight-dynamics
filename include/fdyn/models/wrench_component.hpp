#pragma once

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"

namespace fdyn {

/**
 * @brief Interface for aircraft components that contribute a body wrench.
 *
 * Implementations calculate their non-gravitational force and moment
 * contributions based on the current rigid-body state and control inputs.
 *
 * Returned forces and moments must be expressed in body axes, with
 * moments taken about the aircraft center of mass. Components are
 * responsible for accounting for their mounting locations.
 */
class WrenchComponent {
 public:
  virtual ~WrenchComponent() = default;

  /**
   * @brief Computes the component's contribution to the aircraft wrench.
   *
   * @param[in] state Current rigid-body state.
   * @param[in] input Current vehicle control commands.
   *
   * @return Non-gravitational force and moment in body axes, with
   *         the moment taken about the aircraft center of mass.
   */
  [[nodiscard]] virtual BodyWrench compute_wrench(const RigidBodyState& state,
                                                  const ControlInput& input) const = 0;
};

}  // namespace fdyn
