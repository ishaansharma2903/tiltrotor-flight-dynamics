#pragma once

#include <Eigen/Core>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {

/**
 * @brief Status of a rigid-body propagation step.
 */
enum class PropagationStatus {
  kNotRun,             ///< Propagation has not been executed.
  kSuccess,            ///< Propagation completed successfully.
  kInvalidTimeStep,    ///< Time step is non-finite or non-positive.
  kInvalidInputState,  ///< Non-quaternion state components are non-finite.
  kInvalidInput,       ///< Body wrench or gravity is non-finite.
  kInvalidQuaternion,  ///< Input quaternion is non-finite or its norm differs
                       ///< from 1 by more than 1e-6, or the integrated
                       ///< quaternion norm is near zero.
  kNonFiniteResult     ///< Integration produced non-finite state components.
};

/**
 * @brief Diagnostic quantities collected during propagation.
 */
struct PropagationDiagnostics {
  /**
   * @brief Quaternion norm error immediately after integration and before
   * normalization.
   *
   * Defined as ||q_raw|| - 1, where q_raw is the quaternion produced by
   * the numerical integrator.
   *
   * A positive value indicates a norm greater than unity, while a
   * negative value indicates a norm smaller than unity.
   *
   * This diagnostic is meaningful only when propagation succeeds.
   */
  double quaternion_norm_error_before_normalization = 0.0;
};

/**
 * @brief Result of a rigid-body propagation step.
 *
 * Contains the propagation status, resulting rigid-body state and
 * numerical diagnostics.
 *
 * The resulting state is valid only when status is kSuccess.
 */
struct PropagationResult {
  PropagationStatus status = PropagationStatus::kNotRun;
  RigidBodyState state;
  PropagationDiagnostics diagnostics;
};

/**
 * @brief Advances a rigid-body state by one time step.
 *
 * Integrates the six-degree-of-freedom rigid-body equations of motion
 * using classical fourth-order Runge-Kutta (RK4).
 *
 * The applied body-frame wrench and gravitational acceleration are
 * assumed constant over the integration interval.
 *
 * The quaternion is normalized after successful integration, and its
 * norm error before normalization is recorded in the diagnostics.
 *
 * @param[in] initial_state Initial rigid-body state.
 * @param[in] mass_properties Mass and inertia properties of the rigid body.
 * @param[in] body_wrench Applied force and moment expressed in the body frame.
 * @param[in] gravity_n Gravitational acceleration expressed in the navigation
 *                      frame, in m/s^2.
 * @param[in] time_step_s Integration time step in seconds. Must be finite
 *                         and strictly positive.
 *
 * @return A PropagationResult containing the propagation status,
 *         resulting state and diagnostics.
 *
 * @note The input state is not modified.
 * @note The returned quaternion has unit norm when propagation succeeds.
 * @note The resulting state and diagnostics are valid only when the
 *       returned status is kSuccess.
 * @note kSuccess does not imply accuracy. The caller must choose a time
 *       step small enough for the body rates involved.
 */
[[nodiscard]] PropagationResult propagate_rigid_body(const RigidBodyState& initial_state,
                                                     const MassProperties& mass_properties,
                                                     const BodyWrench& body_wrench,
                                                     const Eigen::Vector3d& gravity_n,
                                                     double time_step_s);

}  // namespace fdyn
