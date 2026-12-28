#include "fdyn/core/mass_properties.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <limits>
#include <stdexcept>

namespace {

using fdyn::MassProperties;

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

Eigen::Matrix3d DiagonalInertia(double x, double y, double z) {
  return Eigen::Vector3d(x, y, z).asDiagonal();
}

Eigen::Matrix3d CoupledInertia() {
  Eigen::Matrix3d J = DiagonalInertia(2.0, 3.0, 4.0);
  J(0, 2) = J(2, 0) = -0.3;
  return J;
}

Eigen::Matrix3d RotatedInertia(const Eigen::Matrix3d& J) {
  const Eigen::Matrix3d R =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
  return R * J * R.transpose();
}

void ExpectRejected(double mass, const Eigen::Matrix3d& J) {
  EXPECT_THROW(MassProperties(mass, J), std::invalid_argument) << "mass = " << mass << "\nJ =\n"
                                                               << J;
}

TEST(MassProperties, StoresValidInputAndInverse) {
  const MassProperties mp(10.0, CoupledInertia());
  EXPECT_DOUBLE_EQ(mp.mass(), 10.0);
  EXPECT_TRUE(mp.inertia_b().isApprox(CoupledInertia()));
  EXPECT_TRUE(
      (mp.inertia_b() * mp.inertia_inverse_b()).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(MassProperties, RejectsBadMass) {
  for (const double mass : {0.0, -1.0, kInf, kNan}) {
    ExpectRejected(mass, CoupledInertia());
  }
}

TEST(MassProperties, RejectsNonFiniteInertia) {
  for (const double bad : {kInf, kNan}) {
    Eigen::Matrix3d J = CoupledInertia();
    J(1, 1) = bad;
    ExpectRejected(1.0, J);
  }
}

TEST(MassProperties, SymmetryTolerance) {
  Eigen::Matrix3d J = CoupledInertia();
  J(0, 1) += 1e-12;
  const MassProperties mp(1.0, J);
  EXPECT_EQ(mp.inertia_b(), mp.inertia_b().transpose());

  J(0, 1) += 1e-6;
  ExpectRejected(1.0, J);
}

TEST(MassProperties, RejectsNonPositiveDefinite) {
  ExpectRejected(1.0, Eigen::Matrix3d::Zero());
  ExpectRejected(1.0, DiagonalInertia(-1.0, 1.0, 1.0));
  ExpectRejected(1.0, DiagonalInertia(0.0, 1.0, 1.0));

  Eigen::Matrix3d J = DiagonalInertia(1.0, 1.0, 1.0);
  J(0, 1) = J(1, 0) = 2.0;  // positive diagonal, one negative eigenvalue
  ExpectRejected(1.0, J);
}

TEST(MassProperties, RejectsNonDiagonalSingularInertia) {
  Eigen::Matrix3d J;
  J << 0.5, -0.5, 0.0, -0.5, 0.5, 0.0, 0.0, 0.0, 1.0;
  ExpectRejected(1.0, J);
}

// Thin rod along (1,1,1): one principal moment is zero up to rounding.
TEST(MassProperties, RejectsRotatedSingularInertia) {
  const Eigen::Vector3d u = Eigen::Vector3d::Ones().normalized();
  ExpectRejected(1.0, Eigen::Matrix3d::Identity() - u * u.transpose());
}

TEST(MassProperties, TriangleInequalityBoundary) {
  EXPECT_NO_THROW(MassProperties(1.0, DiagonalInertia(1.0, 1.0, 2.0)));
  EXPECT_NO_THROW(MassProperties(1.0, RotatedInertia(DiagonalInertia(1.0, 1.0, 2.0))));
  ExpectRejected(1.0, DiagonalInertia(1.0, 1.0, 2.001));
  ExpectRejected(1.0, RotatedInertia(DiagonalInertia(1.0, 1.0, 3.0)));
}

TEST(MassProperties, AcceptsExtremeScales) {
  for (const double scale : {1e-12, 1e12}) {
    const MassProperties mp(1.0, scale * CoupledInertia());
    EXPECT_TRUE(mp.inertia_inverse_b().allFinite());
    EXPECT_TRUE(
        (mp.inertia_b() * mp.inertia_inverse_b()).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
  }
}

}  // namespace
