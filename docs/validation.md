# Validation

References are analytic solutions or hand calculations, never output from the
code under test. Run the Debug test suite with:

```bash
ctest --test-dir build/debug --output-on-failure
```

Results measured at commit `99f3503` with clang++ 14.0.0 (Ubuntu), Debug build.

## Requirements

| ID | Requirement | Tests | Status |
|----|-------------|-------|--------|
| FDM-001 | Free fall and constant spin match analytic solutions | `propagator_test`: `SpinningFreeFallMatchesAnalyticPosition`, `ConstantYawRateMatchesAnalyticAttitude` | Pass |
| FDM-002 | RK4 shows fourth-order convergence | `integrator_test`: `HalvingTimeStepReducesGlobalErrorByFourthOrder` | Pass |
| FDM-003 | Torque-free tumble conserves energy and inertial angular momentum, with drift shrinking at the expected order | `rigid_body_rk4_test`: `TorqueFreeBodyConvergesAtFourthOrder`; `propagator_test`: `ConservesInvariantsOverTenThousandSteps` | Pass |
| MDL-001 | Mass properties reject invalid input and accept boundary cases | `mass_properties_test` | Pass |
| VEH-001 | Aircraft sums component wrenches and rejects null components | `aircraft_test` | Pass |
| VEH-002 | An empty aircraft in free fall matches the analytic solution | `aircraft_free_fall_test`: `EmptyAircraftMatchesAnalyticalSolution` | Pass |

## FDM-001: analytic propagation

`dt` = 0.01 s, 100 steps.

| Case | Reference | Tolerance |
|------|-----------|-----------|
| Free fall while tumbling: origin, identity attitude, velocity (10, 0, 0) m/s, rate (0.3, -0.2, 0.5) rad/s, inertia `diag(2, 3, 4)` kg·m², zero wrench, gravity (0, 0, 9.81) m/s² in NED | Position (10, 0, 4.905) m | 1e-8 m |
| Yaw at 1 rad/s | `q = (cos 0.5, 0, 0, sin 0.5)` | 1e-10 |

## FDM-002: integrator convergence

`y' = y`, `y(0) = 1`, integrated to 1 s with 10 and 20 steps (`dt` = 0.1 s and
0.05 s). The observed order
`log2(E_coarse / E_fine)` must be 4.0 ± 0.1, where `E = |y_num - e|`.

| Quantity | Measured |
|----------|----------|
| Error, 10 steps | 2.084324e-06 |
| Error, 20 steps | 1.358027e-07 |
| Observed order | 3.94 |

## FDM-003: torque-free symmetric body

### Convergence

Inertia `diag(2, 2, 3)` kg·m², initial rate (1.5, -1.0, 2.5) rad/s, 10 s.
The transverse body rates rotate at `Ω = (I3 - I1) / I1 · ω3`, and `ω3` is
constant. The exact attitude is

```
q_nb(t) = q_H(t) ⊗ q_nb(0) ⊗ q_z(-Ω t)
```

where `q_H` rotates by `|H| t / I1` about the fixed momentum direction in NED,
`q_z` rotates about body z, and `H` is the initial inertial angular momentum. The initial attitude is the
identity, so `H = J ω_b(0)`.

Errors are evaluated at `T` = 10 s:

| Error | Definition |
|-------|------------|
| Angular rate | `‖ω_num - ω_exact‖` |
| Attitude (quaternion chordal error) | `min(‖q_num - q_exact‖, ‖q_num + q_exact‖)`, on the four coefficients (dimensionless) |
| Inertial momentum | `‖C_nb(T) J ω_b(T) - C_nb(0) J ω_b(0)‖` |
| Rotational energy | `\|E(T) - E(0)\|`, with `E = 1/2 ω_bᵀ J ω_b` |

| Quantity | Error, dt = 0.1 s | Error, dt = 0.05 s | Observed order | Required order | Limit at dt = 0.05 s |
|----------|-------------------|--------------------|----------------|----------------|----------------------|
| Angular rate [rad/s] | 4.583979e-05 | 2.865324e-06 | 4.00 | 4.0 ± 0.2 | 1e-5 |
| Attitude (quaternion chordal error) | 7.619222e-05 | 4.642134e-06 | 4.04 | 4.0 ± 0.2 | 2e-5 |
| Inertial momentum [kg·m²/s] | 1.097726e-04 | 6.840031e-06 | 4.00 | 4.0 ± 0.2 | 2e-5 |
| Rotational energy [J] | 1.718544e-05 | 5.378347e-07 | 5.00 | 5.0 ± 0.3 | 2e-6 |

For this symmetric-top case, energy drift converges at fifth order, one higher
than the state errors. This follows from the test dynamics and is not a general
property of RK4.

### Long run

Inertia `diag(2, 3, 4)` kg·m², initial rate (0.3, -0.2, 0.5) rad/s, 10,000
steps of 0.01 s.

| Quantity | Measured | Limit |
|----------|----------|-------|
| Energy drift | 7.160939e-14 J | 1e-8 J |
| Inertial momentum drift | 6.940659e-12 kg·m²/s | 1e-8 kg·m²/s |
| Largest norm error per step, before normalization | 6.661338e-16 | 1e-9 |

This asymmetric body complements the symmetric one used for convergence.

## MDL-001: mass properties

Rejected: non-positive or non-finite mass; non-finite, asymmetric,
non-positive-definite inertia; principal moments that violate the triangle
inequality. Relative tolerances: symmetry 1e-9, triangle inequality 1e-9,
positive definiteness 1e-12.

Accepted boundary cases include equality in the principal-moment
triangle inequality. For example, principal moments satisfying
`I1 + I2 = I3` are accepted (subject to the configured numerical
tolerance).

## VEH: aircraft assembly

VEH-001 uses fake components with fixed wrenches, compared against hand
sums. An aircraft with no components returns a zero wrench.

VEH-002: empty aircraft, mass 2 kg, identity inertia, at rest with identity
attitude, 100 steps of 0.01 s, gravity (0, 0, 9.81) m/s².

| Quantity | Reference | Tolerance |
|----------|-----------|-----------|
| Position | (0, 0, 4.905) m | 1e-9 m |
| Velocity | (0, 0, 9.81) m/s | 1e-9 m/s |

## Limitations

- `kSuccess` from the propagator does not imply accuracy. The caller must
  choose a time step suited to the body rates.
- The applied wrench is held constant over each step, which generally limits
  accuracy to first order for state- or time-dependent loads.
- No comparison against flight data or an external simulator.
