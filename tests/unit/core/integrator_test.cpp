#include "fdyn/core/integrator.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "fdyn/core/state.hpp"

namespace fdyn {
namespace {

using Scalar = Eigen::Matrix<double, 1, 1>;

Scalar Growth(double /*time*/, const Scalar& y) { return y; }

std::string Scientific(double value) {
  std::ostringstream out;
  out << std::scientific << value;
  return out.str();
}

// One step of y' = y is the Taylor series of exp(h) through h^4.
TEST(Integrator, MatchesFourthOrderTaylorSeries) {
  const Scalar y = rk4_step(Scalar(1.0), Growth, 0.0, 0.1);
  const double expected = 1.0 + 0.1 + 0.01 / 2.0 + 0.001 / 6.0 + 0.0001 / 24.0;
  EXPECT_NEAR(y(0), expected, 1e-14);
}

TEST(Integrator, ConstantDerivativeProducesLinearEvolution) {
  const Eigen::Vector3d rate(0.5, 1.0, -4.0);
  const auto f = [&](double, const Eigen::Vector3d&) { return rate; };
  const Eigen::Vector3d start(1.0, -2.0, 3.0);
  Eigen::Vector3d y = start;
  for (int i = 0; i < 10; ++i) {
    y = rk4_step(y, f, i * 0.1, 0.1);
  }
  EXPECT_LT((y - (start + rate)).norm(), 1e-12);
}

TEST(Integrator, ZeroDerivativePreservesState) {
  const auto f = [](double, const Eigen::Vector3d&) {
    return Eigen::Vector3d(Eigen::Vector3d::Zero());
  };
  const Eigen::Vector3d start(1.0, -2.0, 3.0);
  EXPECT_EQ(rk4_step(start, f, 0.0, 0.1), start);
}

// x'' = -x with x(0) = 1, v(0) = 0, so x = cos(t) and v = -sin(t).
TEST(Integrator, HarmonicOscillatorMatchesAnalyticalSolution) {
  const auto f = [](double, const Eigen::Vector2d& y) { return Eigen::Vector2d(y(1), -y(0)); };
  Eigen::Vector2d y(1.0, 0.0);
  for (int i = 0; i < 100; ++i) {
    y = rk4_step(y, f, i * 0.01, 0.01);
  }
  EXPECT_NEAR(y(0), std::cos(1.0), 1e-9);
  EXPECT_NEAR(y(1), -std::sin(1.0), 1e-9);
}

// Records the stage times; y' = 4t^3 then gives 1.5^4 - 1^4 exactly.
TEST(Integrator, TimeDependentODEUsesCorrectStageTimes) {
  std::vector<double> times;
  const auto f = [&](double t, const Scalar&) {
    times.push_back(t);
    return Scalar(4.0 * t * t * t);
  };
  const Scalar y = rk4_step(Scalar(0.0), f, 1.0, 0.5);
  EXPECT_EQ(times, (std::vector<double>{1.0, 1.25, 1.25, 1.5}));
  EXPECT_NEAR(y(0), 4.0625, 1e-12);
}

double ErrorAtOneSecond(int steps) {
  const double dt = 1.0 / steps;
  Scalar y(1.0);
  for (int i = 0; i < steps; ++i) {
    y = rk4_step(y, Growth, i * dt, dt);
  }
  return std::abs(y(0) - std::exp(1.0));
}

// Halving dt reduces the error about 16 times.
TEST(Integrator, HalvingTimeStepReducesGlobalErrorByFourthOrder) {
  const double coarse_error = ErrorAtOneSecond(10);
  const double fine_error = ErrorAtOneSecond(20);
  ASSERT_TRUE(std::isfinite(coarse_error));
  ASSERT_TRUE(std::isfinite(fine_error));
  ASSERT_GT(fine_error, 0.0);
  ASSERT_GT(coarse_error, fine_error);
  const double order = std::log2(coarse_error / fine_error);
  RecordProperty("coarse_error", Scientific(coarse_error));
  RecordProperty("fine_error", Scientific(fine_error));
  RecordProperty("order", Scientific(order));
  EXPECT_NEAR(order, 4.0, 0.1);
}

TEST(Integrator, AdvancesEveryElementOfStateVector) {
  const StateVector start = StateVector::LinSpaced(1.0, 13.0);
  const StateVector rate = StateVector::LinSpaced(-6.0, 6.0);
  const auto f = [&](double, const StateVector&) { return rate; };
  const StateVector y = rk4_step(start, f, 0.0, 0.1);
  EXPECT_LT((y - (start + 0.1 * rate)).norm(), 1e-12);
}

}  // namespace
}  // namespace fdyn
