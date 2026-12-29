#include "fdyn/core/propagator.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
const Eigen::Vector3d kZero = Eigen::Vector3d::Zero();
// NED navigation frame: +z points down.
const Eigen::Vector3d kGravityN(0.0, 0.0, 9.81);

MassProperties Mass() { return {2.0, Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal()}; }

RigidBodyState SpinningState() {
  RigidBodyState s;
  s.position_n.setZero();
  s.velocity_b = {10.0, 0.0, 0.0};
  s.q_nb = Quaternion{1.0, 0.0, 0.0, 0.0};
  s.omega_b = {0.3, -0.2, 0.5};
  return s;
}

PropagationResult Step(const RigidBodyState& s, const BodyWrench& w = {},
                       const Eigen::Vector3d& g = kGravityN, double dt = 0.01) {
  return propagate_rigid_body(s, Mass(), w, g, dt);
}

std::string Scientific(double value) {
  std::ostringstream out;
  out << std::scientific << value;
  return out.str();
}

TEST(Propagator, SpinningFreeFallMatchesAnalyticPosition) {
  RigidBodyState s = SpinningState();
  for (int i = 0; i < 100; ++i) {
    const PropagationResult r = Step(s);
    ASSERT_EQ(r.status, PropagationStatus::kSuccess);
    s = r.state;
  }
  EXPECT_LT((s.position_n - Eigen::Vector3d(10.0, 0.0, 4.905)).norm(), 1e-8);
}

TEST(Propagator, ConstantYawRateMatchesAnalyticAttitude) {
  RigidBodyState s = SpinningState();
  s.omega_b = {0.0, 0.0, 1.0};
  for (int i = 0; i < 100; ++i) {
    const PropagationResult r = Step(s);
    ASSERT_EQ(r.status, PropagationStatus::kSuccess);
    s = r.state;
  }
  const Quaternion expected{std::cos(0.5), 0.0, 0.0, std::sin(0.5)};
  EXPECT_LT((s.q_nb.coeffs() - expected.coeffs()).norm(), 1e-10);
}

TEST(Propagator, ReturnsUnitQuaternionAndSmallNormError) {
  RigidBodyState s = SpinningState();
  s.omega_b = {1.0, 2.0, 2.0};
  const PropagationResult r = Step(s);
  ASSERT_EQ(r.status, PropagationStatus::kSuccess);
  EXPECT_NEAR(r.state.q_nb.norm(), 1.0, 1e-15);
  EXPECT_LT(std::abs(r.diagnostics.quaternion_norm_error_before_normalization), 1e-10);
}

TEST(Propagator, DefaultResultHasNotRunStatus) {
  const PropagationResult r{};
  EXPECT_EQ(r.status, PropagationStatus::kNotRun);
}

TEST(Propagator, RejectsInvalidTimeStep) {
  for (const double dt : {0.0, -0.01, kInf, kNan}) {
    EXPECT_EQ(Step(SpinningState(), {}, kGravityN, dt).status, PropagationStatus::kInvalidTimeStep)
        << "dt = " << dt;
  }
}

TEST(Propagator, RejectsNonFiniteState) {
  for (const double value : {kNan, kInf, -kInf}) {
    for (const auto member :
         {&RigidBodyState::position_n, &RigidBodyState::velocity_b, &RigidBodyState::omega_b}) {
      RigidBodyState s = SpinningState();
      (s.*member).x() = value;
      EXPECT_EQ(Step(s).status, PropagationStatus::kInvalidInputState) << "value = " << value;
    }
  }
}

TEST(Propagator, RejectsNonFiniteWrenchAndGravity) {
  for (const double value : {kNan, kInf, -kInf}) {
    const Eigen::Vector3d bad(value, 0.0, 0.0);
    EXPECT_EQ(Step(SpinningState(), {bad, kZero}).status, PropagationStatus::kInvalidInput);
    EXPECT_EQ(Step(SpinningState(), {kZero, bad}).status, PropagationStatus::kInvalidInput);
    EXPECT_EQ(Step(SpinningState(), {}, bad).status, PropagationStatus::kInvalidInput);
  }
}

TEST(Propagator, AppliesInputQuaternionTolerance) {
  RigidBodyState s = SpinningState();
  s.q_nb.coeffs() *= 1.0 + 5e-7;
  EXPECT_EQ(Step(s).status, PropagationStatus::kSuccess);

  s = SpinningState();
  s.q_nb.coeffs() *= 1.0 - 5e-7;
  EXPECT_EQ(Step(s).status, PropagationStatus::kSuccess);

  s = SpinningState();
  s.q_nb.coeffs() *= 1.0 - 2e-6;
  EXPECT_EQ(Step(s).status, PropagationStatus::kInvalidQuaternion);

  s = SpinningState();
  s.q_nb.coeffs() *= 1.0 + 2e-6;
  EXPECT_EQ(Step(s).status, PropagationStatus::kInvalidQuaternion);
}

TEST(Propagator, RejectsZeroAndNonFiniteQuaternion) {
  for (const double w : {0.0, kNan, kInf}) {
    RigidBodyState s = SpinningState();
    s.q_nb = Quaternion{w, 0.0, 0.0, 0.0};
    EXPECT_EQ(Step(s).status, PropagationStatus::kInvalidQuaternion) << "w = " << w;
  }
}

TEST(Propagator, ReportsOverflowAsNonFiniteResult) {
  const BodyWrench huge{{1e308, 0.0, 0.0}, kZero};
  EXPECT_EQ(Step(SpinningState(), huge, kGravityN, 10.0).status,
            PropagationStatus::kNonFiniteResult);
}

// Repeats successful steps; stops at the first failure.
RigidBodyState PropagateSteps(RigidBodyState s, const MassProperties& mass,
                              const BodyWrench& wrench, const Eigen::Vector3d& g, int steps,
                              double* max_norm_error = nullptr) {
  for (int i = 0; i < steps; ++i) {
    const PropagationResult r = propagate_rigid_body(s, mass, wrench, g, 0.01);
    EXPECT_EQ(r.status, PropagationStatus::kSuccess) << "step " << i;
    if (r.status != PropagationStatus::kSuccess) break;
    if (max_norm_error != nullptr) {
      *max_norm_error = std::max(
          *max_norm_error, std::abs(r.diagnostics.quaternion_norm_error_before_normalization));
    }
    s = r.state;
  }
  return s;
}

TEST(Propagator, StationaryBodyStaysAtRest) {
  RigidBodyState s = SpinningState();
  s.velocity_b.setZero();
  s.omega_b.setZero();
  const BodyWrench hover{{0.0, 0.0, -2.0 * 9.81}, kZero};
  const RigidBodyState end = PropagateSteps(s, Mass(), hover, kGravityN, 100);
  EXPECT_LT(end.position_n.norm(), 1e-12);
  EXPECT_LT(end.velocity_b.norm(), 1e-12);
  EXPECT_LT(end.omega_b.norm(), 1e-12);
}

TEST(Propagator, ConstantForceGivesConstantAcceleration) {
  RigidBodyState s = SpinningState();
  s.velocity_b.setZero();
  s.omega_b.setZero();
  const BodyWrench push{{4.0, 0.0, 0.0}, kZero};
  const RigidBodyState end = PropagateSteps(s, Mass(), push, kZero, 100);
  EXPECT_LT((end.velocity_b - Eigen::Vector3d(2.0, 0.0, 0.0)).norm(), 1e-12);
  EXPECT_LT((end.position_n - Eigen::Vector3d(1.0, 0.0, 0.0)).norm(), 1e-12);
}

TEST(Propagator, TorqueFreeSymmetricTopMatchesAnalyticRates) {
  const MassProperties top{2.0, Eigen::Vector3d(2.0, 2.0, 3.0).asDiagonal()};
  const RigidBodyState end = PropagateSteps(SpinningState(), top, {}, kZero, 1000);
  const double angle = 0.25 * 10.0;  // (I3 - I1) / I1 * w3 * t
  const Eigen::Vector3d expected(0.3 * std::cos(angle) + 0.2 * std::sin(angle),
                                 0.3 * std::sin(angle) - 0.2 * std::cos(angle), 0.5);
  EXPECT_LT((end.omega_b - expected).norm(), 1e-9);
}

// Coarse step: one RK4 step visibly shrinks the quaternion.
TEST(Propagator, NormDiagnosticIsNegativeWhenNormShrinks) {
  RigidBodyState s = SpinningState();
  s.omega_b = {0.0, 0.0, 10.0};
  const PropagationResult r = Step(s, {}, kZero, 0.2);
  ASSERT_EQ(r.status, PropagationStatus::kSuccess);
  EXPECT_NEAR(r.diagnostics.quaternion_norm_error_before_normalization,
              std::hypot(13.0 / 24.0, 5.0 / 6.0) - 1.0, 1e-12);
}

// An extreme step (w*dt/2 = 3) makes RK4 itself grow the norm.
TEST(Propagator, NormDiagnosticIsPositiveWhenIntegrationGrowsNorm) {
  RigidBodyState s = SpinningState();
  s.omega_b = {0.0, 0.0, 30.0};
  const PropagationResult r = Step(s, {}, kZero, 0.2);
  ASSERT_EQ(r.status, PropagationStatus::kSuccess);
  EXPECT_NEAR(r.diagnostics.quaternion_norm_error_before_normalization,
              std::sqrt(145.0) / 8.0 - 1.0, 1e-12);
}

TEST(Propagator, ReportsPositiveNormErrorForAcceptedNonUnitInput) {
  RigidBodyState s = SpinningState();
  s.omega_b.setZero();
  s.q_nb.coeffs() *= 1.0 + 5e-7;
  const PropagationResult r = Step(s);
  ASSERT_EQ(r.status, PropagationStatus::kSuccess);
  EXPECT_NEAR(r.diagnostics.quaternion_norm_error_before_normalization, 5e-7, 1e-12);
}

TEST(Propagator, ConservesInvariantsOverTenThousandSteps) {
  const auto energy = [](const RigidBodyState& s) {
    return 0.5 * s.omega_b.dot(Mass().inertia_b() * s.omega_b);
  };
  const auto momentum_n = [](const RigidBodyState& s) {
    const Eigen::Vector3d h_b = Mass().inertia_b() * s.omega_b;
    return rotate_body_to_navigation(s.q_nb, h_b);
  };
  const RigidBodyState start = SpinningState();
  double max_norm_error = 0.0;
  const RigidBodyState end = PropagateSteps(start, Mass(), {}, kZero, 10000, &max_norm_error);
  EXPECT_NEAR(end.q_nb.norm(), 1.0, 1e-15);
  EXPECT_NEAR(energy(end), energy(start), 1e-8);
  EXPECT_LT((momentum_n(end) - momentum_n(start)).norm(), 1e-8);
  EXPECT_LT(max_norm_error, 1e-9);
  RecordProperty("energy_drift", Scientific(std::abs(energy(end) - energy(start))));
  RecordProperty("momentum_drift", Scientific((momentum_n(end) - momentum_n(start)).norm()));
  RecordProperty("max_norm_error", Scientific(max_norm_error));
}

}  // namespace
}  // namespace fdyn
