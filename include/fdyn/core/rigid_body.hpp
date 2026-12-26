#pragma once

#include <Eigen/Core>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {

/**
 * @brief Computes the time derivative of a rigid body's state.
 *
 * @details
 * Implements the six-degree-of-freedom equations of motion for a rigid
 * body with constant mass and inertia properties, expressed in body-fixed
 * coordinates.
 *
 * Coordinate conventions:
 * - Navigation frame: NED (North, East, Down).
 * - Body frame: FRD (Forward, Right, Down).
 * - Position is expressed in navigation coordinates.
 * - Velocity and angular velocity are expressed in body coordinates.
 * - Attitude is represented by a Hamilton quaternion q_nb mapping
 *   body-frame coordinates to navigation-frame coordinates.
 * - Applied force and moment are expressed in body coordinates.
 * - Gravity is expressed in navigation coordinates.
 *
 * Equations of motion:
 *
 * Translational kinematics:
 *   r_dot_n = C_nb * v_b
 *
 * Translational dynamics:
 *   v_dot_b = F_b / m + C_bn * g_n - omega_b x v_b
 *
 * Rotational kinematics:
 *   q_dot_nb = 0.5 * q_nb (x) [0, omega_b]
 *
 * Rotational dynamics (Euler's equations):
 *   omega_dot_b = I_b^-1 * (M_com_b - omega_b x (I_b * omega_b))
 *
 * Here, C_nb is the body-to-navigation rotation matrix, C_bn = C_nb^T,
 * and I_b is the inertia tensor about the center of mass, expressed
 * in body axes.
 *
 * The applied BodyWrench contains non-gravitational forces and moments
 * about the center of mass. Gravity is accounted for separately.
 *
 * Assumptions:
 * - Mass and inertia are constant.
 * - The inertia tensor is expressed about the center of mass.
 * - No relative motion of internal components is modelled.
 * - The attitude quaternion is normalized before evaluation.
 *
 * @param state Current rigid-body state.
 * @param mass_properties Validated mass and inertia properties.
 * @param body_wrench Applied non-gravitational force [N] and moment
 *                    about the center of mass [N*m], expressed in
 *                    body coordinates.
 * @param gravity_n Gravitational acceleration expressed in navigation
 *                  coordinates [m/s^2].
 *
 * @return Time derivative of the rigid-body state, containing:
 *         - Position derivative [m/s].
 *         - Body-frame acceleration [m/s^2].
 *         - Quaternion derivative [1/s].
 *         - Angular acceleration [rad/s^2].
 *
 * @pre The attitude quaternion must be finite and nonzero; it need not be
 *      normalized.
 * @pre All state, force, moment and gravity components must be finite.
 *
 * @note This function calculates instantaneous state derivatives.
 *       It performs no numerical integration or quaternion normalization.
 */
[[nodiscard]] StateDerivative compute_rigid_body_derivative(const RigidBodyState& state,
                                                            const MassProperties& mass_properties,
                                                            const BodyWrench& body_wrench,
                                                            const Eigen::Vector3d& gravity_n);

}  // namespace fdyn
