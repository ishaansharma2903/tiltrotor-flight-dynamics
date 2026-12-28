#pragma once

#include <Eigen/Core>
#include <random>

#include "fdyn/core/quaternion.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn::test_utils {

inline constexpr double kTol = 1e-12;
inline constexpr double kPi = 3.14159265358979323846;

inline Quaternion RandomUnitQuat(std::mt19937& rng) {
  std::normal_distribution<double> dist(0.0, 1.0);
  Eigen::Vector4d vec;
  for (int i = 0; i < 4; i++) {
    vec(i) = dist(rng);
  }
  Quaternion q(vec(0), vec(1), vec(2),
               vec(3));  // (w, x, y, z); order is arbitrary for i.i.d. samples
  q.normalize();
  return q;
}

inline Eigen::Vector3d RandomVec3(std::mt19937& rng) {
  std::normal_distribution<double> dist(0.0, 1.0);
  Eigen::Vector3d vec;
  for (int i = 0; i < 3; i++) {
    vec(i) = dist(rng);
  }
  return vec;
}

// Cross-product matrix [w]x.
inline Eigen::Matrix3d Skew(const Eigen::Vector3d& w) {
  Eigen::Matrix3d m;
  m << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
  return m;
}

inline StateVector RandomStateVector(std::mt19937& rng) {
  StateVector state;
  std::normal_distribution<double> dist(0.0, 1.0);
  for (int i = 0; i < 13; i++) {
    state(i) = dist(rng);
  }
  return state;
}

// (w, x, y, z) of a quaternion as a vector. Eigen's coeffs() is (x, y, z, w).
inline Eigen::Vector4d Wxyz(const Quaternion& q) { return {q.w(), q.x(), q.y(), q.z()}; }

}  // namespace fdyn::test_utils
