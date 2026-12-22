#pragma once

#include <Eigen/Core>

#include "fdyn/core/body_wrench.hpp"
#include "fdyn/core/mass_properties.hpp"
#include "fdyn/core/state.hpp"

namespace fdyn {

/**
 * @brief Computes the time derivative of a rigid body's state.
 *
 * Implements the six-degree-of-freedom equations of motion for a rigid
 * body with constant mass and inertia properties.
 *
 * Conventions:
 * - Navigation frame: NED (North, East, Down).
 * - Body frame: FRD (Forward, Right, Down).
 * - Velocity, angular velocity, force and moment are expressed in body axes.
 * - Attitude is represented by a Hamilton quaternion q_nb mapping
 *   body-frame coordinates to navigation-frame coordinates.
 * - Gravity is expressed in navigation coordinates.
 *
 * The applied BodyWrench represents non-gravitational forces and moments
 * about the center of mass.
 *
 * @param state Current rigid-body state.
 * @param mass_properties Mass and inertia properties of the rigid body.
 * @param body_wrench Applied non-gravitational force [N] and moment [N*m],
 *                     expressed in body axes.
 * @param gravity_n Gravitational acceleration expressed in navigation
 *                  coordinates [m/s^2].
 *
 * @return Time derivative of the rigid-body state.
 *
 * @pre The attitude quaternion is close to unit norm. Intermediate
 *      integrator stages may depart from it by the step's increment.
 * @pre All input state and force components must be finite.
 */
[[nodiscard]] StateDerivative compute_rigid_body_derivative(const RigidBodyState& state,
                                                            const MassProperties& mass_properties,
                                                            const BodyWrench& body_wrench,
                                                            const Eigen::Vector3d& gravity_n);

}  // namespace fdyn
