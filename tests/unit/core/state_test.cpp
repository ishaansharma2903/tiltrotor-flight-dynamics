#include "fdyn/core/state.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "fdyn/core/quaternion.hpp"
#include "test_utils.hpp"

// General rules for this file:
//  - pack/unpack only copy numbers, so compare with EXACT equality
//    (EXPECT_EQ), never with a tolerance. The one exception is the test that
//    ties the layout to the quaternion module's rotation convention.
//  - Layout tests use LITERAL indices 0..12. Do not use the k...Index
//    constants there: a wrong constant would make code and test agree.
//  - Build quaternions with the four-argument constructor Quaternion(w, x,
//    y, z). Never Quaternion(vec4) or q = vec4: those read/write Eigen's
//    (x, y, z, w) storage order.
//  - Compare whole vectors in one assertion. Quaternions are compared as
//    (w, x, y, z) vectors, so a failure prints readable numbers.
//  - Use distinct values (1..13) so that any swap or shift is visible.

namespace fdyn {

using test_utils::kPi;
using test_utils::kTol;
using test_utils::Wxyz;

namespace {

// Inputs holding the distinct values 1..13 in slot order. The quaternion is
// (7, 8, 9, 10) as (w, x, y, z), which is non-unit on purpose, so an
// implementation that normalizes fails.
RigidBodyState DistinctState() {
  RigidBodyState state;
  state.position_n = Eigen::Vector3d(1, 2, 3);
  state.velocity_b = Eigen::Vector3d(4, 5, 6);
  state.q_nb = Quaternion(7, 8, 9, 10);
  state.omega_b = Eigen::Vector3d(11, 12, 13);
  return state;
}

StateDerivative DistinctDerivative() {
  StateDerivative state_dot;
  state_dot.position_dot_n = Eigen::Vector3d(1, 2, 3);
  state_dot.velocity_dot_b = Eigen::Vector3d(4, 5, 6);
  state_dot.q_dot_nb = QuaternionDerivative(7, 8, 9, 10);  // (w, x, y, z)
  state_dot.omega_dot_b = Eigen::Vector3d(11, 12, 13);
  return state_dot;
}

StateVector DistinctVector() { return {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13}; }

}  // namespace

// ---------- Layout: pack ----------

TEST(StatePackingTest, PackStateMapsEachFieldToExpectedSlot) {
  EXPECT_EQ(pack_state(DistinctState()), DistinctVector());
}

TEST(StatePackingTest, PackDerivativeMapsEachFieldToExpectedSlot) {
  EXPECT_EQ(pack_derivative(DistinctDerivative()), DistinctVector());
}

// ---------- Layout: unpack ----------

TEST(StatePackingTest, UnpackStateMapsEachSlotToExpectedField) {
  const RigidBodyState state = unpack_state(DistinctVector());
  EXPECT_EQ(state.position_n, Eigen::Vector3d(1, 2, 3));
  EXPECT_EQ(state.velocity_b, Eigen::Vector3d(4, 5, 6));
  // w == 7, x == 8, y == 9, z == 10, and not normalized.
  EXPECT_EQ(Wxyz(state.q_nb), Eigen::Vector4d(7, 8, 9, 10));
  EXPECT_EQ(state.omega_b, Eigen::Vector3d(11, 12, 13));
}

TEST(StatePackingTest, UnpackDerivativeMapsEachSlotToExpectedField) {
  const StateDerivative state_dot = unpack_derivative(DistinctVector());
  EXPECT_EQ(state_dot.position_dot_n, Eigen::Vector3d(1, 2, 3));
  EXPECT_EQ(state_dot.velocity_dot_b, Eigen::Vector3d(4, 5, 6));
  EXPECT_EQ(state_dot.q_dot_nb, Eigen::Vector4d(7, 8, 9, 10));
  EXPECT_EQ(state_dot.omega_dot_b, Eigen::Vector3d(11, 12, 13));
}

// ---------- Round trips ----------

TEST(StateRoundTripTest, StateToVectorToStatePreservesAllFields) {
  const RigidBodyState state = DistinctState();
  const RigidBodyState state_new = unpack_state(pack_state(state));
  EXPECT_EQ(state_new.position_n, state.position_n);
  EXPECT_EQ(state_new.velocity_b, state.velocity_b);
  EXPECT_EQ(Wxyz(state_new.q_nb), Wxyz(state.q_nb));
  EXPECT_EQ(state_new.omega_b, state.omega_b);
}

TEST(StateRoundTripTest, VectorToStateToVectorPreservesAllSlots) {
  // This direction is what exposes a quaternion order bug in unpack_state.
  EXPECT_EQ(pack_state(unpack_state(DistinctVector())), DistinctVector());
}

TEST(StateRoundTripTest, DerivativeRoundTripsInBothDirections) {
  EXPECT_EQ(pack_derivative(unpack_derivative(DistinctVector())), DistinctVector());
  const StateDerivative state_dot = DistinctDerivative();
  const StateDerivative state_dot_new = unpack_derivative(pack_derivative(state_dot));
  EXPECT_EQ(state_dot_new.position_dot_n, state_dot.position_dot_n);
  EXPECT_EQ(state_dot_new.velocity_dot_b, state_dot.velocity_dot_b);
  EXPECT_EQ(state_dot_new.q_dot_nb, state_dot.q_dot_nb);
  EXPECT_EQ(state_dot_new.omega_dot_b, state_dot.omega_dot_b);
}

TEST(StateRoundTripTest, RandomVectorsRoundTripExactly) {
  // One generator, declared before the loop so each iteration gets new data.
  std::mt19937 rng(12345);
  for (int i = 0; i < 200; ++i) {
    SCOPED_TRACE(i);
    const StateVector v = test_utils::RandomStateVector(rng);
    EXPECT_EQ(pack_state(unpack_state(v)), v);
    EXPECT_EQ(pack_derivative(unpack_derivative(v)), v);
  }
}

TEST(StateRoundTripTest, PackAndUnpackDoNotNormalizeQuaternion) {
  RigidBodyState state;
  state.q_nb = Quaternion(0.5, 0, 0, 0);
  // Norm 0.5 survives exactly; normalization is the integrator's job.
  EXPECT_EQ(unpack_state(pack_state(state)).q_nb.norm(), 0.5);
}

// ---------- Defaults and cross-module convention ----------

TEST(StateDefaultsTest, DefaultStatePacksToIdentityAttitudeAndZeros) {
  StateVector expected = StateVector::Zero();
  expected(6) = 1.0;  // the identity quaternion's w; literal index on purpose
  EXPECT_EQ(pack_state(RigidBodyState()), expected);
}

TEST(StateDefaultsTest, DefaultDerivativePacksToZeros) {
  EXPECT_EQ(pack_derivative(StateDerivative()), StateVector::Zero());
}

TEST(StateConventionTest, PackedQuaternionMatchesRotationConvention) {
  // 120 deg about z gives q = (cos 60, 0, 0, sin 60) = (0.5, 0, 0, sqrt(3)/2).
  // w and z differ, so a swap is visible. Hand-derived values, not computed
  // with the code under test.
  const double half_sqrt3 = std::sqrt(3.0) / 2.0;
  RigidBodyState state;
  state.q_nb = Quaternion(Eigen::AngleAxisd(2.0 * kPi / 3.0, Eigen::Vector3d::UnitZ()));
  const StateVector packed = pack_state(state);

  // Slots 6..9 hold (w, x, y, z) in the packed vector.
  const Eigen::Vector4d expected_q(0.5, 0.0, 0.0, half_sqrt3);
  EXPECT_LT((packed.segment<4>(6) - expected_q).norm(), kTol);

  // And the unpacked quaternion rotates body x to nav (cos 120, sin 120, 0).
  const RigidBodyState state_new = unpack_state(packed);
  const Eigen::Vector3d expected_v(-0.5, half_sqrt3, 0.0);
  EXPECT_LT((rotate_body_to_navigation(state_new.q_nb, Eigen::Vector3d(1.0, 0.0, 0.0)) - expected_v)
                .norm(),
            kTol);
}

// ---------- Constants ----------

TEST(StateLayoutConstantsTest, IndexConstantsMatchDocumentedLayout) {
  EXPECT_EQ(kPositionIndex, 0);
  EXPECT_EQ(kVelocityIndex, 3);
  EXPECT_EQ(kQuaternionIndex, 6);
  EXPECT_EQ(kOmegaIndex, 10);
  EXPECT_EQ(kStateSize, 13);
}

}  // namespace fdyn
