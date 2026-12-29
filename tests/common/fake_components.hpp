#pragma once

#include <Eigen/Core>

#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"
#include "fdyn/models/wrench_component.hpp"

namespace fdyn {
namespace test_utils {

/// Returns the same wrench for any state and input.
class ConstantComponent final : public WrenchComponent {
 public:
  ConstantComponent(const Eigen::Vector3d& force_b, const Eigen::Vector3d& moment_com_b)
      : wrench_{force_b, moment_com_b} {}

  [[nodiscard]] BodyWrench compute_wrench(const RigidBodyState& /*state*/,
                                          const ControlInput& /*input*/) const override {
    return wrench_;
  }

 private:
  BodyWrench wrench_;
};

/// Produces thrust along body -z equal to the left thrust command.
class LeftThrustComponent final : public WrenchComponent {
 public:
  [[nodiscard]] BodyWrench compute_wrench(const RigidBodyState& /*state*/,
                                          const ControlInput& input) const override {
    return {{0.0, 0.0, -input.left_thrust_newtons}, Eigen::Vector3d::Zero()};
  }
};

/// Produces a damping force opposing body velocity.
/// The damping coefficient is 2.0 kg/s.
class VelocityDampingComponent final : public WrenchComponent {
 public:
  [[nodiscard]] BodyWrench compute_wrench(const RigidBodyState& state,
                                          const ControlInput& /*input*/) const override {
    return {-2.0 * state.velocity_b, Eigen::Vector3d::Zero()};
  }
};

}  // namespace test_utils
}  // namespace fdyn
