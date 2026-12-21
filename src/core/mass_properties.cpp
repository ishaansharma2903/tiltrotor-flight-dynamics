#include "fdyn/core/mass_properties.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>

namespace fdyn {
namespace {

constexpr double kSymmetryRelativeTolerance = 1.0e-9;
constexpr double kTriangleRelativeTolerance = 1.0e-9;
constexpr double kDefinitenessRelativeTolerance = 1.0e-12;

}  // namespace

MassProperties::MassProperties(double mass_kg, const Eigen::Matrix3d& inertia_com_b)
    : mass_(mass_kg), inertia_b_(inertia_com_b), inertia_inverse_b_(Eigen::Matrix3d::Zero()) {
  // Validate mass.
  if (!std::isfinite(mass_)) {
    throw std::invalid_argument("Mass must be finite.");
  }

  if (mass_ <= 0.0) {
    throw std::invalid_argument("Mass must be strictly positive.");
  }

  // Validate inertia entries.
  if (!inertia_com_b.allFinite()) {
    throw std::invalid_argument("Inertia tensor entries must be finite.");
  }

  // Check input symmetry using a scale-independent relative tolerance.
  const double input_scale = inertia_com_b.cwiseAbs().maxCoeff();

  double relative_asymmetry = 0.0;

  if (input_scale > 0.0) {
    const Eigen::Matrix3d scaled_input = inertia_com_b / input_scale;

    relative_asymmetry = (scaled_input - scaled_input.transpose()).cwiseAbs().maxCoeff();
  }

  if (relative_asymmetry > kSymmetryRelativeTolerance) {
    throw std::invalid_argument("Inertia tensor asymmetry exceeds the relative tolerance.");
  }

  // Store the symmetric part of the accepted input.
  inertia_b_ = 0.5 * inertia_com_b + 0.5 * inertia_com_b.transpose();

  // Scale the tensor before eigenvalue and Cholesky calculations.
  // This avoids unnecessary numerical issues caused by very large or
  // very small physical inertia magnitudes.
  const double inertia_scale = inertia_b_.cwiseAbs().maxCoeff();

  if (!(inertia_scale > 0.0)) {
    throw std::invalid_argument("Inertia tensor must be positive definite.");
  }

  const Eigen::Matrix3d scaled_inertia = inertia_b_ / inertia_scale;

  // Calculate principal moments of inertia.
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(scaled_inertia,
                                                              Eigen::EigenvaluesOnly);

  if (eigen_solver.info() != Eigen::Success) {
    throw std::invalid_argument("Inertia tensor eigenvalue decomposition failed.");
  }

  const Eigen::Vector3d& principal_moments = eigen_solver.eigenvalues();

  if (!principal_moments.allFinite()) {
    throw std::invalid_argument("Inertia tensor principal moments must be finite.");
  }

  // Eigenvalues are sorted in ascending order.
  const double lambda_1 = principal_moments(0);
  const double lambda_2 = principal_moments(1);
  const double lambda_3 = principal_moments(2);

  // A symmetric inertia tensor must be positive definite.
  if (lambda_1 <= kDefinitenessRelativeTolerance * lambda_3) {
    throw std::invalid_argument("Inertia tensor must be positive definite.");
  }

  // Check the principal-moment triangle inequality.
  if (lambda_1 + lambda_2 < lambda_3 * (1.0 - kTriangleRelativeTolerance)) {
    throw std::invalid_argument(
        "Inertia tensor principal moments violate the triangle inequality.");
  }

  // Factorize the validated tensor and compute its inverse.
  Eigen::LLT<Eigen::Matrix3d> inertia_llt(scaled_inertia);

  if (inertia_llt.info() != Eigen::Success) {
    throw std::invalid_argument("Inertia tensor Cholesky factorization failed.");
  }

  // I = inertia_scale * scaled_inertia
  // Therefore I^-1 = scaled_inertia^-1 / inertia_scale.
  inertia_inverse_b_ = inertia_llt.solve(Eigen::Matrix3d::Identity()) / inertia_scale;

  if (!inertia_inverse_b_.allFinite()) {
    throw std::invalid_argument("Inverse inertia tensor is not representable in double precision.");
  }
}

double MassProperties::mass() const noexcept { return mass_; }

const Eigen::Matrix3d& MassProperties::inertia_b() const noexcept { return inertia_b_; }

const Eigen::Matrix3d& MassProperties::inertia_inverse_b() const noexcept {
  return inertia_inverse_b_;
}

}  // namespace fdyn
