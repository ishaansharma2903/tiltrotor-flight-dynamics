#include "fdyn/vehicle/aircraft.hpp"

#include <Eigen/Core>
#include <memory>
#include <stdexcept>
#include <utility>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"
#include "fdyn/models/wrench_component.hpp"

namespace fdyn {

Aircraft::Aircraft(const MassProperties& mass_properties) : mass_properties_(mass_properties) {}

void Aircraft::add_component(std::unique_ptr<WrenchComponent> component) {
  if (!component) {
    throw std::invalid_argument("Component is null.");
  }
  components_.push_back(std::move(component));
}

BodyWrench Aircraft::total_wrench(const RigidBodyState& state, const ControlInput& input) const {
  BodyWrench total{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  for (const auto& component : components_) {
    const BodyWrench wrench = component->compute_wrench(state, input);
    total.force_b += wrench.force_b;
    total.moment_com_b += wrench.moment_com_b;
  }
  return total;
}

const MassProperties& Aircraft::mass_properties() const noexcept { return mass_properties_; }

}  // namespace fdyn
