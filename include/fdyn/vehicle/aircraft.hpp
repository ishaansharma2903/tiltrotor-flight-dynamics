#pragma once

#include <memory>
#include <vector>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"
#include "fdyn/models/wrench_component.hpp"

namespace fdyn {

/**
 * @brief Assembly of mass properties and wrench-producing components
 *        representing an aircraft.
 *
 * The aircraft owns its mass properties and components. It aggregates
 * individual component contributions into a total non-gravitational
 * body wrench, with moments taken about the aircraft center of mass.
 *
 * State propagation is handled separately by the core propagator.
 */
class Aircraft {
 public:
  /**
   * @brief Constructs an aircraft with the specified mass properties.
   *
   * @param[in] mass_properties Aircraft mass and inertia properties.
   */
  explicit Aircraft(const MassProperties& mass_properties);

  /**
   * @brief Adds a wrench-producing component to the aircraft.
   *
   * Takes ownership of the supplied component.
   *
   * @param[in] component Component to add.
   *
   * @throws std::invalid_argument if component is null.
   */
  void add_component(std::unique_ptr<WrenchComponent> component);

  /**
   * @brief Computes the total wrench produced by all aircraft components.
   *
   * Sums the individual component contributions for the supplied
   * rigid-body state and control input.
   *
   * @param[in] state Current rigid-body state.
   * @param[in] input Current vehicle control commands.
   *
   * @return Total non-gravitational force and moment in body axes,
   *         with the moment taken about the aircraft center of mass.
   *         Returns a zero wrench if the aircraft has no components.
   */
  [[nodiscard]] BodyWrench total_wrench(const RigidBodyState& state,
                                        const ControlInput& input) const;

  /**
   * @brief Returns the aircraft mass and inertia properties.
   *
   * @return Constant reference to the aircraft's mass properties.
   */
  [[nodiscard]] const MassProperties& mass_properties() const noexcept;

 private:
  MassProperties mass_properties_;
  std::vector<std::unique_ptr<WrenchComponent>> components_;
};

}  // namespace fdyn
