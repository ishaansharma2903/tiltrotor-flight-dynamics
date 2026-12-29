# Conventions

## Frames

| Frame | Axes | Notes |
|-------|------|-------|
| Navigation, `n` | North, East, Down (NED) | Local frame, treated as inertial |
| Body, `b` | Forward, Right, Down (FRD) | Origin at the center of mass |

Earth curvature, Earth rotation and navigation-frame transport rate are
neglected.

## Units

SI throughout: m, kg, s, N, N·m, kg·m². Angles are in radians and angular
rates in rad/s. Variable names carry the unit where it is not obvious
(`time_step_s`, `mass_kg`).

## Naming

For vector and tensor quantities, suffixes identify the coordinate frame
in which the quantity is expressed: `position_n`, `velocity_b`, and
`force_b`.

For rotations, the two-letter suffix identifies the direction of the
mapping: `q_nb` maps body coordinates to navigation coordinates.

For scalar quantities, suffixes identify physical units. Standard SI
unit abbreviations are used where unambiguous, such as `_kg`, `_s`,
and `_rad`. When a unit abbreviation could be confused with a frame
suffix, the full unit name is used instead, such as `_newtons`.

## Attitude

- Hamilton quaternion, scalar first: `q_nb = (w, x, y, z)`.
- `⊗` denotes the Hamilton product and `*` quaternion conjugation.
- For a unit quaternion: `(0, v_n) = q_nb ⊗ (0, v_b) ⊗ q_nb*`.
- `C_nb` is the rotation matrix of `q_nb`. It maps body coordinates to
  navigation coordinates, and `C_bn = C_nb^T`.
- `q_dot_nb = 1/2 q_nb ⊗ (0, omega_b)`.
- `q` and `-q` represent the same attitude.
- Stored attitudes are normalized after each propagation step. Intermediate
  RK4 stages are not exactly unit length: rotations use a normalized copy,
  and the quaternion derivative uses the stage value.
- Eigen note: The quaternion constructor takes `(w, x, y, z)`, whereas
  `coeffs()` returns `(x, y, z, w)`.

## State

| Quantity | Symbol | Frame |
|----------|--------|-------|
| Position of the center of mass | `position_n` | NED |
| Velocity of the center of mass | `velocity_b` | Body |
| Attitude | `q_nb` | Body to NED |
| Angular rate | `omega_b` | Body |

The packed `StateVector` has 13 elements. Its layout is defined in
`include/fdyn/core/state.hpp`.

## Inertia

The tensor is taken about the center of mass, in body axes. Off-diagonal
entries are the matrix elements themselves, for example `J_xz = -∫_V x z dm`,
with coordinates measured from the center of mass.

## Forces, moments and gravity

`BodyWrench` contains:

| Field | Meaning | Unit |
|-------|---------|------|
| `force_b` | Non-gravitational force in body axes | N |
| `moment_com_b` | Moment about the center of mass, in body axes | N·m |

Gravity is passed separately, in NED: `(0, 0, +g)`.

A force `F_b` applied at a point whose position relative to the
center of mass is `r_b`, together with a free torque `Q_b`, produces
the moment:

    M_b = r_b × F_b + Q_b

All quantities are expressed in body axes.

## Vehicle inputs

`ControlInput` provides direct control commands to the vehicle components.
In V0, it contains:

| Field | Meaning | Unit |
|-------|---------|------|
| `left_thrust_newtons` | Left rotor thrust command | N |
| `right_thrust_newtons` | Right rotor thrust command | N |
| `left_tilt_rad` | Left nacelle tilt command | rad |
| `right_tilt_rad` | Right nacelle tilt command | rad |

Left and right refer to the aircraft's sides as seen by a pilot
facing forward. In the FRD body frame, the left side is along
negative y and the right side along positive y.

The nacelle tilt convention used by `fdyn` is:

- Zero tilt places the rotor thrust axis along body `-z` (hover).
- Positive tilt inclines the thrust axis towards body `+x` (forward).
- Angles are measured in radians.

For a nacelle tilt angle `delta`, the corresponding unit thrust-axis
direction in body coordinates is:

    d_T_b = (sin(delta), 0, -cos(delta))

This assumes tilt occurs in the body x-z plane.

The `fdyn` tilt angle differs from the conventional XV-15 nacelle angle.
The relationship is:

    delta = 90 degrees - i_XV15

Both angles must be expressed in the same units. Equivalently, in
radians:

    delta = pi/2 - i_XV15

The V0 inputs are direct commands. Engine, rotor-speed, and actuator
dynamics are not currently modeled.
