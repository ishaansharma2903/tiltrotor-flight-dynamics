#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace fdyn {

/// Hamilton quaternion representing the body-to-navigation attitude.
/// Component ordering: (w, x, y, z).
using Quaternion = Eigen::Quaterniond;

/// Time derivative of a quaternion, with scalar-first ordering:
/// (w_dot, x_dot, y_dot, z_dot).
using QuaternionDerivative = Eigen::Vector4d;

/**
 * @brief Computes the time derivative of a body-to-navigation attitude quaternion.
 *
 * Uses the Hamilton quaternion convention:
 * q_dot = 0.5 * q_nb ⊗ [0, omega_b].
 *
 * The quaternion q_nb represents the rotation from body-frame
 * coordinates to navigation-frame coordinates.
 *
 * @param q_nb Current body-to-navigation attitude quaternion.
 * @param omega_b Angular velocity of the body relative to the navigation
 *                 frame, expressed in body-frame coordinates [rad/s].
 * @return Time derivative of q_nb, represented as a four-element vector
 *         with scalar-first ordering (w, x, y, z).
 */
[[nodiscard]] QuaternionDerivative body_rates_to_quat_derivative(const Quaternion &q_nb,
                                                                 const Eigen::Vector3d &omega_b);

/**
 * @brief Transforms a vector from body-frame coordinates to navigation-frame coordinates.
 *
 * Applies the body-to-navigation rotation represented by q_nb:
 * v_n = C_nb * v_b.
 *
 * @param q_nb Current body-to-navigation attitude quaternion.
 * @param v_b Vector expressed in body-frame (FRD) coordinates.
 * @return The same vector expressed in navigation-frame (NED) coordinates.
 *
 * @pre q_nb must be normalized.
 */
[[nodiscard]] Eigen::Vector3d rotate_body_to_navigation(const Quaternion &q_nb,
                                                        const Eigen::Vector3d &v_b);

/**
 * @brief Transforms a vector from navigation-frame coordinates to body-frame coordinates.
 *
 * Applies the inverse body-to-navigation rotation represented by q_nb:
 * v_b = C_nb.transpose() * v_n.
 *
 * @param q_nb Current body-to-navigation attitude quaternion.
 * @param v_n Vector expressed in navigation-frame (NED) coordinates.
 * @return The same vector expressed in body-frame (FRD) coordinates.
 *
 * @pre q_nb must be normalized.
 */
[[nodiscard]] Eigen::Vector3d rotate_navigation_to_body(const Quaternion &q_nb,
                                                        const Eigen::Vector3d &v_n);

}  // namespace fdyn
