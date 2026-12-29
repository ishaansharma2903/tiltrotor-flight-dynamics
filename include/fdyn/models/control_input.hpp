#pragma once

namespace fdyn {

/**
 * @brief Direct control commands for the V0 aircraft model.
 *
 * Thrust commands represent non-negative force magnitudes in newtons,
 * not throttle percentages.
 *
 * Nacelle tilt is measured in radians relative to body -z:
 * zero corresponds to the hover configuration, and positive tilt
 * inclines the thrust axis toward body +x (forward).
 *
 * Left and right refer to the corresponding sides of the aircraft
 * when facing forward.
 */
struct ControlInput {
  double left_thrust_newtons = 0.0;   ///< Left rotor thrust [N].
  double right_thrust_newtons = 0.0;  ///< Right rotor thrust [N].

  double left_nacelle_tilt_rad = 0.0;   ///< Left nacelle tilt [rad].
  double right_nacelle_tilt_rad = 0.0;  ///< Right nacelle tilt [rad].
};

}  // namespace fdyn
