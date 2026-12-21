#pragma once

#include <Eigen/Core>

namespace fdyn {

/**
 * @brief Mass and inertia properties of a rigid body.
 *
 * Conventions:
 * - Body axes are FRD: x forward, y right, z down. This matches the body
 *   frame used by RigidBodyState.
 * - The inertia tensor is about the body's center of mass, expressed in
 *   body axes. Units are SI: kg and kg*m^2.
 * - The off-diagonal entries are the NEGATIVES of the products of inertia:
 *
 *       | Ixx  -Ixy  -Ixz |         Ixx = integral of (y^2 + z^2) dm
 *   I = | -Ixy  Iyy  -Iyz |         Ixy = integral of x*y dm  (and so on)
 *       | -Ixz -Iyz   Izz |
 *
 *   Reports often tabulate the products of inertia with the opposite sign,
 *   so check the sign of source data before entering it.
 *
 * Validity. A MassProperties object always satisfies all of these:
 * - the mass and every inertia entry are finite;
 * - the mass is strictly positive;
 * - the input inertia is symmetric: its largest asymmetry |I_ij - I_ji| is
 *   at most 1e-9 times its largest absolute entry;
 * - the stored inertia is exactly symmetric. It is the symmetric part of
 *   the input, (I + I^T) / 2, so an input with a small asymmetry inside the
 *   tolerance is accepted and stored symmetrized. All the checks below apply
 *   to the stored tensor;
 * - the stored inertia is positive definite;
 * - the principal moments, which are the eigenvalues of the stored inertia
 *   sorted in ascending order l1 <= l2 <= l3, satisfy the triangle
 *   inequality l1 + l2 >= l3 * (1 - 1e-9). Every physical body obeys it, and
 *   equality (a planar body) is accepted within that relative tolerance.
 *
 * Immutability. The mass properties cannot be modified through the public
 * interface after construction, and every validity condition is enforced in
 * the constructor. Copying or assigning an object yields another valid
 * object. The inverse inertia is computed once, from the validated and
 * symmetrized tensor, and can never be set from outside.
 */
class MassProperties {
 public:
  /**
   * @brief Constructs a MassProperties object.
   *
   * The stored inertia is the symmetric part of the input (see the class
   * comment), so inertia_b() can differ from the argument by up to the
   * symmetry tolerance.
   *
   * @param mass_kg Mass of the rigid body [kg].
   * @param inertia_com_b Inertia tensor about the center of mass,
   *                      expressed in body axes [kg*m^2].
   *
   * @throws std::invalid_argument If any validity condition above is
   *                               violated. The message names the
   *                               condition.
   */
  MassProperties(double mass_kg, const Eigen::Matrix3d& inertia_com_b);

  /**
   * @brief Returns the mass of the rigid body.
   *
   * @return Mass [kg].
   */
  [[nodiscard]] double mass() const noexcept;

  /**
   * @brief Returns the stored inertia tensor about the center of mass.
   *
   * This is the symmetrized tensor, so it is exactly equal to its own
   * transpose.
   *
   * @return Constant reference to the tensor in body axes [kg*m^2].
   */
  [[nodiscard]] const Eigen::Matrix3d& inertia_b() const noexcept;

  /**
   * @brief Returns the inverse of the stored inertia tensor.
   *
   * Computed once at construction from the validated, symmetrized tensor.
   *
   * @return Constant reference to the inverse in body axes
   *         [1/(kg*m^2)].
   */
  [[nodiscard]] const Eigen::Matrix3d& inertia_inverse_b() const noexcept;

 private:
  double mass_;
  Eigen::Matrix3d inertia_b_;
  Eigen::Matrix3d inertia_inverse_b_;
};

}  // namespace fdyn
