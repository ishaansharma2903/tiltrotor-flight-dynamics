#include "fdyn/vehicle/aircraft.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <memory>
#include <stdexcept>

#include "fake_components.hpp"
#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"

namespace fdyn {
namespace {

using test_utils::ConstantComponent;
using test_utils::LeftThrustComponent;
using test_utils::VelocityDampingComponent;

Aircraft MakeAircraft() { return Aircraft{MassProperties{2.0, Eigen::Matrix3d::Identity()}}; }

TEST(Aircraft, NoComponentsGivesZeroWrench) {
  const Aircraft aircraft = MakeAircraft();
  const BodyWrench w = aircraft.total_wrench(RigidBodyState{}, ControlInput{});
  EXPECT_EQ(w.force_b, Eigen::Vector3d::Zero());
  EXPECT_EQ(w.moment_com_b, Eigen::Vector3d::Zero());
}

TEST(Aircraft, StoresMassProperties) {
  const Aircraft aircraft = MakeAircraft();
  EXPECT_DOUBLE_EQ(aircraft.mass_properties().mass(), 2.0);
}

TEST(Aircraft, RejectsNullComponent) {
  Aircraft aircraft = MakeAircraft();
  EXPECT_THROW(aircraft.add_component(nullptr), std::invalid_argument);
}

TEST(Aircraft, SingleComponentWrenchIsReturned) {
  Aircraft aircraft = MakeAircraft();
  aircraft.add_component(std::make_unique<ConstantComponent>(Eigen::Vector3d(1.0, 2.0, 3.0),
                                                             Eigen::Vector3d(4.0, 5.0, 6.0)));
  const BodyWrench w = aircraft.total_wrench(RigidBodyState{}, ControlInput{});
  EXPECT_EQ(w.force_b, Eigen::Vector3d(1.0, 2.0, 3.0));
  EXPECT_EQ(w.moment_com_b, Eigen::Vector3d(4.0, 5.0, 6.0));
}

TEST(Aircraft, SumsMultipleComponents) {
  Aircraft aircraft = MakeAircraft();
  aircraft.add_component(std::make_unique<ConstantComponent>(Eigen::Vector3d(1.0, 2.0, 3.0),
                                                             Eigen::Vector3d(4.0, 5.0, 6.0)));
  aircraft.add_component(std::make_unique<ConstantComponent>(Eigen::Vector3d(-10.0, 20.0, -30.0),
                                                             Eigen::Vector3d(0.5, -1.0, 2.0)));
  const BodyWrench w = aircraft.total_wrench(RigidBodyState{}, ControlInput{});
  EXPECT_EQ(w.force_b, Eigen::Vector3d(-9.0, 22.0, -27.0));
  EXPECT_EQ(w.moment_com_b, Eigen::Vector3d(4.5, 4.0, 8.0));
}

TEST(Aircraft, PassesControlInputToComponents) {
  Aircraft aircraft = MakeAircraft();
  aircraft.add_component(std::make_unique<LeftThrustComponent>());
  ControlInput input;
  input.left_thrust_newtons = 7.0;
  const BodyWrench w = aircraft.total_wrench(RigidBodyState{}, input);
  EXPECT_EQ(w.force_b, Eigen::Vector3d(0.0, 0.0, -7.0));
}

TEST(Aircraft, PassesStateToComponents) {
  Aircraft aircraft = MakeAircraft();
  aircraft.add_component(std::make_unique<VelocityDampingComponent>());
  RigidBodyState state;
  state.velocity_b = {1.0, -2.0, 3.0};
  const BodyWrench w = aircraft.total_wrench(state, ControlInput{});
  EXPECT_EQ(w.force_b, Eigen::Vector3d(-2.0, 4.0, -6.0));
}

}  // namespace
}  // namespace fdyn
