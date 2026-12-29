#include <gtest/gtest.h>

#include <Eigen/Core>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/propagator.hpp"
#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"
#include "fdyn/models/control_input.hpp"
#include "fdyn/vehicle/aircraft.hpp"

namespace fdyn {
namespace {
TEST(AircraftFreeFall, EmptyAircraftMatchesAnalyticalSolution) {
  const MassProperties mass_properties{2.0, Eigen::Matrix3d::Identity()};

  const Aircraft aircraft{mass_properties};

  const ControlInput input{};

  RigidBodyState state{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       Quaternion(1.0, 0.0, 0.0, 0.0), Eigen::Vector3d::Zero()};

  const Eigen::Vector3d gravity_n(0.0, 0.0, 9.81);

  constexpr int kNumSteps = 100;
  constexpr double kTimeStepS = 0.01;
  constexpr double kDurationS = kNumSteps * kTimeStepS;

  for (int i = 0; i < kNumSteps; ++i) {
    const BodyWrench wrench = aircraft.total_wrench(state, input);

    const PropagationResult result =
        propagate_rigid_body(state, aircraft.mass_properties(), wrench, gravity_n, kTimeStepS);

    ASSERT_EQ(result.status, PropagationStatus::kSuccess) << "Step " << i;

    state = result.state;
  }

  const double expected_position_down_m = 0.5 * gravity_n.z() * kDurationS * kDurationS;

  const double expected_velocity_down_m_per_s = gravity_n.z() * kDurationS;

  const Eigen::Vector3d expected_position_n(0.0, 0.0, expected_position_down_m);
  const Eigen::Vector3d expected_velocity_b(0.0, 0.0, expected_velocity_down_m_per_s);
  // q_nb.coeffs() returns an Eigen::Vector4d object in (x, y, z, w) order
  const Eigen::Vector4d expected_quaternion_coeffs(0.0, 0.0, 0.0, 1.0);

  EXPECT_LT((state.position_n - expected_position_n).norm(), 1e-9);
  EXPECT_LT((state.velocity_b - expected_velocity_b).norm(), 1e-9);
  EXPECT_LT((state.q_nb.coeffs() - expected_quaternion_coeffs).norm(), 1e-12);
  EXPECT_TRUE(state.omega_b.isZero(1e-12)) << state.omega_b.transpose();
}

}  // namespace

}  // namespace fdyn
