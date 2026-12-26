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

A suffix gives the frame a vector is expressed in: `position_n`, `velocity_b`,
`force_b`. A two-letter suffix on a rotation gives its direction: `q_nb` maps
body coordinates to navigation coordinates.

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
- Eigen note: `coeffs()` is ordered `(x, y, z, w)`, unlike construction.

## State

| Quantity | Symbol | Frame |
|----------|--------|-------|
| Position of the center of mass | `position_n` | NED |
| Velocity of the center of mass | `velocity_b` | Body |
| Attitude | `q_nb` | Body to NED |
| Angular rate | `omega_b` | Body |

The packed `StateVector` has 13 elements. Its layout is defined in
`include/fdyn/core/state.hpp`.

## Forces, moments and gravity

- `BodyWrench` holds non-gravitational force and moment, in body axes.
- Moments are taken about the center of mass.
- Gravity is passed separately, in NED: `(0, 0, +g)`.
- A force `F_b` applied at `r_b` from the center of mass, with a free torque
  `Q_b`, gives the moment `M_b = r_b × F_b + Q_b`, all in body axes.

## Inertia

The tensor is taken about the center of mass, in body axes. Off-diagonal
entries are the matrix elements themselves, for example `J_xz = -∫_V x z dm`,
with coordinates measured from the center of mass.

## Equations of motion

```
position_dot_n = C_nb velocity_b
velocity_dot_b = F_b / m + C_nb^T g_n - omega_b × velocity_b
omega_dot_b    = J^-1 (M_b - omega_b × (J omega_b))
```

where:

- `m` is the mass and `J` the inertia tensor about the center of mass, in body
  axes. Both are constant.
- `F_b` and `M_b` are the total non-gravitational force and moment from all
  sources, in body axes.
- `g_n` is the gravitational acceleration, in NED.
- `C_nb` maps body coordinates to NED coordinates.
