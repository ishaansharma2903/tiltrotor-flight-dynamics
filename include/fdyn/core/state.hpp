#pragma once

#include <Eigen/Core>

#include "fdyn/core/quaternion.hpp"

/**
 * \file state.hpp
 * \brief Rigid-body state, its time derivative, and their packed vector form.
 *
 * Conventions (shared with fdyn/quaternion.hpp):
 *  - Navigation frame (n): treated as inertial and flat (no Earth rotation or
 *    curvature).
 *  - Body frame (b): fixed to the body, origin at the center of mass.
 *  - `q_nb` rotates body-frame vectors into the navigation frame.
 *  - Quaternions are Hamilton quaternions stored scalar-first (w, x, y, z).
 *    This is NOT the order of Eigen's `Quaternion::coeffs()`, which is
 *    (x, y, z, w).
 *  - SI units throughout: m, m/s, rad/s, rad/s^2.
 */

namespace fdyn {

/// Number of elements in the packed state vector and in the packed derivative.
inline constexpr Eigen::Index kStateSize = 13;

/// First index of `position_n` (3 elements).
inline constexpr Eigen::Index kPositionIndex = 0;

/// First index of `velocity_b` (3 elements).
inline constexpr Eigen::Index kVelocityIndex = 3;

/// First index of `q_nb` (4 elements, order w, x, y, z).
inline constexpr Eigen::Index kQuaternionIndex = 6;

/// First index of `omega_b` (3 elements).
inline constexpr Eigen::Index kOmegaIndex = 10;

static_assert(kPositionIndex + 3 == kVelocityIndex, "position block is 3 long");
static_assert(kVelocityIndex + 3 == kQuaternionIndex, "velocity block is 3 long");
static_assert(kQuaternionIndex + 4 == kOmegaIndex, "quaternion block is 4 long");
static_assert(kOmegaIndex + 3 == kStateSize, "omega block is 3 long");

/**
 * \brief Rigid-body state or state derivative as a flat 13x1 vector.
 *
 * This is the form the integrator works on. The layout is:
 *
 * | Indices | State                | Units | Derivative             | Units  |
 * |---------|----------------------|-------|------------------------|--------|
 * | 0-2     | position_n (x, y, z) | m     | position_dot_n         | m/s    |
 * | 3-5     | velocity_b (u, v, w) | m/s   | velocity_dot_b         | m/s^2  |
 * | 6-9     | q_nb (w, x, y, z)    | -     | q_dot_nb (w, x, y, z)  | 1/s    |
 * | 10-12   | omega_b (p, q, r)    | rad/s | omega_dot_b            | rad/s^2|
 *
 * Use the `k...Index` constants above instead of bare numbers.
 */
using StateVector = Eigen::Matrix<double, kStateSize, 1>;

/**
 * \brief State of a rigid body.
 *
 * Expected to hold a unit quaternion, except possibly during intermediate
 * integrator stages. Normalization is the integrator's job, once per step.
 */
struct RigidBodyState {
  /// Position of the center of mass in the navigation frame [m].
  Eigen::Vector3d position_n = Eigen::Vector3d::Zero();

  /// Velocity of the center of mass relative to the navigation frame,
  /// expressed in body axes (u, v, w) [m/s].
  Eigen::Vector3d velocity_b = Eigen::Vector3d::Zero();

  /// Attitude: rotates body-frame vectors into the navigation frame. Unit
  /// quaternion, stored (w, x, y, z) when packed.
  Quaternion q_nb = Quaternion::Identity();

  /// Angular velocity of the body relative to the navigation frame, expressed
  /// in body axes (p, q, r) [rad/s].
  Eigen::Vector3d omega_b = Eigen::Vector3d::Zero();
};

/**
 * \brief Time derivative of a RigidBodyState.
 *
 * Each member is the derivative of the corresponding RigidBodyState member.
 */
struct StateDerivative {
  /// Derivative of `position_n` [m/s].
  Eigen::Vector3d position_dot_n = Eigen::Vector3d::Zero();

  /// Derivative of the body-axes components of `velocity_b` [m/s^2]. This
  /// includes the transport term, so it is not the body-axes inertial
  /// acceleration.
  Eigen::Vector3d velocity_dot_b = Eigen::Vector3d::Zero();

  /// Derivative of `q_nb`, equal to 0.5 * q_nb (x) [0, omega_b], stored
  /// (w, x, y, z) [1/s]. This is four numbers, not a rotation-vector rate.
  QuaternionDerivative q_dot_nb = QuaternionDerivative::Zero();

  /// Derivative of `omega_b` [rad/s^2].
  Eigen::Vector3d omega_dot_b = Eigen::Vector3d::Zero();
};

/**
 * \brief Packs a RigidBodyState into a StateVector.
 *
 * The quaternion is written in (w, x, y, z) order. Nothing is normalized or
 * validated, so this and unpack_state() are exact inverses of each other.
 */
[[nodiscard]] StateVector pack_state(const RigidBodyState &state);

/**
 * \brief Unpacks a StateVector into a RigidBodyState.
 *
 * Reads the quaternion from (w, x, y, z) order. Does not normalize it, so the
 * result may hold a non-unit quaternion if the vector does.
 */
[[nodiscard]] RigidBodyState unpack_state(const StateVector &state_vec);

/**
 * \brief Packs a StateDerivative into a StateVector.
 *
 * Uses the same layout as pack_state(), with each slot holding the derivative
 * of the corresponding state element (see StateVector).
 */
[[nodiscard]] StateVector pack_derivative(const StateDerivative &state_dot);

/**
 * \brief Unpacks a StateVector holding a derivative into a StateDerivative.
 *
 * Exact inverse of pack_derivative().
 */
[[nodiscard]] StateDerivative unpack_derivative(const StateVector &state_vec_dot);

}  // namespace fdyn
