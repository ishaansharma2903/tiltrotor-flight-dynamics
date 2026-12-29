#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/propagator.hpp"
#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {
namespace {

// Torque-free axisymmetric body, released at identity attitude.
constexpr double kTransverseInertia = 2.0;
constexpr double kAxialInertia = 3.0;
constexpr double kDuration = 10.0;
const Eigen::Vector3d kOmega0(1.5, -1.0, 2.5);
const Eigen::Vector3d kInertia(kTransverseInertia, kTransverseInertia, kAxialInertia);

struct Errors {
  double rate = 0.0;      // [rad/s]
  double attitude = 0.0;  // quaternion difference norm
  double momentum = 0.0;  // inertial frame [kg m^2/s]
  double energy = 0.0;    // rotational [J]
};

Errors Simulate(int steps) {
  const MassProperties mass{1.0, kInertia.asDiagonal()};
  const double dt = kDuration / steps;

  RigidBodyState s;
  s.position_n.setZero();
  s.velocity_b.setZero();
  s.q_nb = Quaternion{1.0, 0.0, 0.0, 0.0};
  s.omega_b = kOmega0;

  for (int i = 0; i < steps; ++i) {
    const PropagationResult r =
        propagate_rigid_body(s, mass, BodyWrench{}, Eigen::Vector3d::Zero(), dt);
    EXPECT_EQ(r.status, PropagationStatus::kSuccess) << "step " << i;
    if (r.status != PropagationStatus::kSuccess) break;
    s = r.state;
  }

  // Body rates rotate about the symmetry axis at this rate.
  const double body_rate = (kAxialInertia - kTransverseInertia) / kTransverseInertia * kOmega0.z();
  const Eigen::Vector3d omega_exact =
      Eigen::AngleAxisd(body_rate * kDuration, Eigen::Vector3d::UnitZ()) * kOmega0;

  // Attitude: precession about the fixed momentum, then spin about body z.
  const Eigen::Vector3d h0 = kInertia.cwiseProduct(kOmega0);
  const Quaternion q_exact =
      Quaternion(Eigen::AngleAxisd(h0.norm() / kTransverseInertia * kDuration, h0.normalized())) *
      Quaternion(Eigen::AngleAxisd(-body_rate * kDuration, Eigen::Vector3d::UnitZ()));

  const Eigen::Vector3d h_b = kInertia.cwiseProduct(s.omega_b);
  const Eigen::Vector3d h_n = rotate_body_to_navigation(s.q_nb, h_b);

  Errors e;
  e.rate = (s.omega_b - omega_exact).norm();
  // q and -q are the same attitude.
  e.attitude = std::min((s.q_nb.coeffs() - q_exact.coeffs()).norm(),
                        (s.q_nb.coeffs() + q_exact.coeffs()).norm());
  e.momentum = (h_n - h0).norm();
  e.energy = 0.5 * std::abs(s.omega_b.dot(h_b) - kOmega0.dot(h0));
  return e;
}

std::string Scientific(double value) {
  std::ostringstream out;
  out << std::scientific << value;
  return out.str();
}

double Order(double coarse, double fine) { return std::log2(coarse / fine); }

TEST(RigidBodyRk4, TorqueFreeBodyConvergesAtFourthOrder) {
  const Errors coarse = Simulate(100);  // dt = 0.1 s
  const Errors fine = Simulate(200);    // dt = 0.05 s

  // Written to the XML report (--gtest_output=xml) for docs/validation.md.
  RecordProperty("rate_error_coarse", Scientific(coarse.rate));
  RecordProperty("rate_error_fine", Scientific(fine.rate));
  RecordProperty("attitude_error_coarse", Scientific(coarse.attitude));
  RecordProperty("attitude_error_fine", Scientific(fine.attitude));
  RecordProperty("momentum_drift_coarse", Scientific(coarse.momentum));
  RecordProperty("momentum_drift_fine", Scientific(fine.momentum));

  RecordProperty("energy_drift_coarse", Scientific(coarse.energy));
  RecordProperty("energy_drift_fine", Scientific(fine.energy));

  ASSERT_GT(fine.energy, 0.0);
  ASSERT_GT(fine.rate, 0.0);
  ASSERT_GT(fine.attitude, 0.0);
  ASSERT_GT(fine.momentum, 0.0);

  EXPECT_NEAR(Order(coarse.rate, fine.rate), 4.0, 0.2);
  EXPECT_NEAR(Order(coarse.attitude, fine.attitude), 4.0, 0.2);
  EXPECT_NEAR(Order(coarse.momentum, fine.momentum), 4.0, 0.2);

  // Energy drift converges one order faster than the state error here.
  EXPECT_NEAR(Order(coarse.energy, fine.energy), 5.0, 0.3);

  EXPECT_LT(fine.energy, 2e-6);
  EXPECT_LT(fine.rate, 1e-5);
  EXPECT_LT(fine.attitude, 2e-5);
  EXPECT_LT(fine.momentum, 2e-5);
}

}  // namespace
}  // namespace fdyn
