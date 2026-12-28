#include "fdyn/core/rigid_body.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"
#include "test_utils.hpp"

namespace fdyn {

using test_utils::kTol;

namespace {

// Assumes Quaternion{w, x, y, z} construction (scalar first).
constexpr double kG = 9.81;
constexpr double kMass = 2.0;
const double kHalfSqrt2 = std::sqrt(0.5);
const Eigen::Vector3d kGravityN(0.0, 0.0, kG);
const Eigen::Vector3d kZero = Eigen::Vector3d::Zero();

MassProperties Mass() { return {kMass, Eigen::Vector3d(2.0, 3.0, 4.0).asDiagonal()}; }

RigidBodyState RestState() {
  RigidBodyState s;
  s.velocity_b.setZero();
  s.omega_b.setZero();
  s.q_nb = Quaternion{1.0, 0.0, 0.0, 0.0};
  return s;
}

void ExpectVector(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected) {
  EXPECT_LT((actual - expected).norm(), kTol)
      << "actual: " << actual.transpose() << "\nexpected: " << expected.transpose();
}

StateDerivative Derivative(const RigidBodyState& s, const BodyWrench& w, const Eigen::Vector3d& g) {
  return compute_rigid_body_derivative(s, Mass(), w, g);
}

TEST(RigidBody, FreeFallProducesExpectedAcceleration) {
  const auto d = Derivative(RestState(), {}, kGravityN);
  ExpectVector(d.velocity_dot_b, {0.0, 0.0, kG});
  ExpectVector(d.omega_dot_b, kZero);
}

TEST(RigidBody, AppliedForceProducesExpectedAcceleration) {
  const auto d = Derivative(RestState(), {{4.0, -6.0, 8.0}, kZero}, kZero);
  ExpectVector(d.velocity_dot_b, {2.0, -3.0, 4.0});
}

TEST(RigidBody, AppliedMomentProducesExpectedAngularAcceleration) {
  const auto d = Derivative(RestState(), {kZero, {4.0, 9.0, 16.0}}, kZero);
  ExpectVector(d.omega_dot_b, {2.0, 3.0, 4.0});
}

TEST(RigidBody, PrincipalAxisRotationProducesZeroGyroscopicAcceleration) {
  auto s = RestState();
  s.omega_b = {0.0, 0.0, 3.0};
  ExpectVector(Derivative(s, {}, kZero).omega_dot_b, kZero);
}

TEST(RigidBody, GyroscopicCouplingProducesExpectedAcceleration) {
  auto s = RestState();
  s.omega_b = {1.0, 2.0, 3.0};
  // J*w = (2, 6, 12), w x (J*w) = (6, -6, 2)
  ExpectVector(Derivative(s, {}, kZero).omega_dot_b, {-3.0, 2.0, -0.5});
}

// Yaw +90 deg: body forward points east.
TEST(RigidBody, PositionDerivativeUsesNavigationFrame) {
  auto s = RestState();
  s.q_nb = Quaternion{kHalfSqrt2, 0.0, 0.0, kHalfSqrt2};
  s.velocity_b = {10.0, 0.0, 0.0};
  ExpectVector(Derivative(s, {}, kZero).position_dot_n, {0.0, 10.0, 0.0});
}

// Roll +90 deg: body right points down.
TEST(RigidBody, GravityIsTransformedIntoBodyFrame) {
  auto s = RestState();
  s.q_nb = Quaternion{kHalfSqrt2, kHalfSqrt2, 0.0, 0.0};
  ExpectVector(Derivative(s, {}, kGravityN).velocity_dot_b, {0.0, kG, 0.0});
}

TEST(RigidBody, HoverIsEquilibrium) {
  const auto d = Derivative(RestState(), {{0.0, 0.0, -kMass * kG}, kZero}, kGravityN);
  ExpectVector(d.position_dot_n, kZero);
  ExpectVector(d.velocity_dot_b, kZero);
  ExpectVector(d.omega_dot_b, kZero);
}

TEST(RigidBody, TransportTermProducesExpectedAcceleration) {
  auto s = RestState();
  s.velocity_b = {10.0, 0.0, 0.0};
  s.omega_b = {0.0, 0.0, 0.5};
  ExpectVector(Derivative(s, {}, kZero).velocity_dot_b, {0.0, -5.0, 0.0});
}

}  // namespace
}  // namespace fdyn
