#pragma once

#include <Eigen/Core>

namespace fdyn {

/**
 * @brief Represents the applied non-gravitational wrench acting on a rigid body.
 *
 * Both force and moment components are expressed in body-fixed (FRD)
 * coordinates. The moment is taken about the body's center of mass.
 *
 * Units:
 * - Force: N
 * - Moment: N*m
 *
 * Gravity is supplied separately to the rigid-body equations and must
 * not be included in force_b.
 */
struct BodyWrench {
  /// Applied force in body coordinates [N].
  Eigen::Vector3d force_b = Eigen::Vector3d::Zero();

  /// Applied moment about the center of mass, in body coordinates [N*m].
  Eigen::Vector3d moment_com_b = Eigen::Vector3d::Zero();
};

}  // namespace fdyn
