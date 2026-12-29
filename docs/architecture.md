# Architecture

## 1. Purpose and scope

`fdyn` is a C++ flight-dynamics library built around an XV-15-inspired tiltrotor application. It separates two responsibilities:

1. **Vehicle modelling:** determine the non-gravitational force and moment on the aircraft.
2. **Rigid-body propagation:** use mass properties, that wrench and gravity to advance the 6-DoF state.

The core is usable without knowing what kind of vehicle is simulated. The vehicle layer assembles models that produce loads; the core owns the equations of motion and numerical integration.

This document describes what is implemented. `Aircraft`, the component interface and direct control inputs are in place; concrete rotor, propulsion and aerodynamic models are not.

## 2. Overview

In each simulation step:

1. The caller supplies the current `RigidBodyState` and `ControlInput` to `Aircraft`.
2. `Aircraft` asks each installed `WrenchComponent` for its contribution and sums them into one `BodyWrench`.
3. The caller passes the state, wrench, `MassProperties`, gravity and time step to the propagator.
4. The propagator returns the new state with a status and diagnostics.

```mermaid
flowchart TD
    Caller[Simulation caller]
    Aircraft[Aircraft]
    Components[WrenchComponent instances]
    Propagator[Rigid-body propagator]
    Integrator[Classical RK4]

    Caller -->|state, input| Aircraft
    Aircraft -->|state, input| Components
    Components -->|wrench contributions| Aircraft
    Aircraft -->|total wrench| Caller
    Aircraft -->|mass properties via const accessor| Caller
    Caller -->|state, wrench, mass properties, gravity, dt| Propagator
    Propagator -->|derivative function, state, dt| Integrator
    Integrator -->|integrated state| Propagator
    Propagator -->|status, normalized state, diagnostics| Caller
```

The caller owns the simulation loop. There is no simulation executive or scheduler, and the core never calls back into `Aircraft`.

## 3. Layers and responsibilities

### 3.1 Core: `fdyn/core`

General rigid-body mechanics and numerical tools, independent of any aircraft.

| Module | Responsibility |
|---|---|
| `quaternion.hpp` | Quaternion type and operations. |
| `state.hpp` | `RigidBodyState` and its 13-element `StateVector`. |
| `body_wrench.hpp` | Body-axis force and moment. |
| `mass_properties.hpp` | Validated mass, inertia and inverse inertia. |
| `rigid_body.hpp` | 6-DoF state derivative. |
| `integrator.hpp` | Numerical integration, independent of the vehicle. |
| `propagator.hpp` | One propagation step, with input checks and quaternion handling. |

The core uses Eigen and exposes no aircraft-specific concepts such as rotors or nacelle angles. This lets the mechanics be validated separately from any vehicle model.

### 3.2 Models: `fdyn/models`

| Module | Responsibility |
|---|---|
| `control_input.hpp` | Direct control commands for V0 components. |
| `wrench_component.hpp` | Abstract `WrenchComponent` interface. |

A component only reports the non-gravitational wrench it contributes. It does not integrate, advance the state or apply gravity. Each physical effect can then be developed and tested on its own.

### 3.3 Vehicle: `fdyn/vehicle`

| Module | Responsibility |
|---|---|
| `aircraft.hpp` / `aircraft.cpp` | `Aircraft` owns mass properties and components and sums their wrenches. |

Adding a component means implementing `WrenchComponent` and registering an instance; `Aircraft` itself does not change. The propagator receives a plain `BodyWrench` and `MassProperties`, so it does not depend on `Aircraft`.

## 4. State and conventions

`RigidBodyState` holds `position_n`, `velocity_b`, `q_nb` and `omega_b`: 13 scalars in all. The navigation frame is local NED, treated as inertial. The body frame is FRD with its origin at the center of mass (COM).

`BodyWrench` holds `force_b` and `moment_com_b`. Moments are always about the COM, and gravity is supplied separately as `gravity_n`. `MassProperties` are constant during propagation.

Frames, quaternion ordering, units and tilt sign are defined in [`conventions.md`](conventions.md), which is the single source for them.

## 5. Equations of motion

With COM position $p_n$, velocity $v_b$, angular velocity $\omega_b$, mass $m$, inertia $J_b$, load $(F_b, M_b)$, gravity $g_n$ and body-to-navigation rotation $C_{nb}$:

```math
\dot{p}_n = C_{nb} v_b
```

```math
\dot{v}_b = \frac{F_b}{m} + C_{nb}^{T} g_n - \omega_b \times v_b
```

```math
\dot{\omega}_b = J_b^{-1} \left( M_b - \omega_b \times (J_b \omega_b) \right)
```

```math
\dot{q}_{nb} = \frac{1}{2} q_{nb} \otimes (0, \omega_b)
```

The cross-product terms arise because velocity and angular momentum are expressed in the rotating body frame.

## 6. Control input

`ControlInput` is a direct-command interface.

| Field | Meaning | Unit |
|---|---|---|
| `left_thrust_newtons` | Left rotor thrust command | N |
| `right_thrust_newtons` | Right rotor thrust command | N |
| `left_tilt_rad` | Left nacelle tilt command | rad |
| `right_tilt_rad` | Right nacelle tilt command | rad |

Zero tilt is hover and positive tilt is forward. This is **not** the XV-15 nacelle angle; see [`conventions.md`](conventions.md).

These are commands, not actuator states. Actuator lag, rotor acceleration, engine dynamics and control allocation are not modelled.

## 7. Components and ownership

### 7.1 Component contract

```cpp
class WrenchComponent {
 public:
  virtual ~WrenchComponent() = default;

  [[nodiscard]] virtual BodyWrench compute_wrench(
      const RigidBodyState& state,
      const ControlInput& input) const = 0;
};
```

A component reads the state and input, and returns its force and moment in body axes, with the moment about the COM. If it computes a force at an offset point, it must shift the moment to the COM. Evaluation does not modify the state.

### 7.2 Ownership

`Aircraft` owns components through `std::unique_ptr<WrenchComponent>` and rejects null with `std::invalid_argument`. Each component belongs to one aircraft, so shared ownership is not needed.

`Aircraft` stores `MassProperties` by value and exposes them through a const accessor. This makes it easy to propagate with the same properties the vehicle was assembled with, although the propagator does not enforce it.

### 7.3 Wrench aggregation

```math
F_b = \sum_{i=1}^{N} F_{b,i}, \qquad M_{b} = \sum_{i=1}^{N} M_{b,i}
```

An aircraft with no components returns a zero wrench.

## 8. Numerical propagation

The integrator implements classical fourth-order Runge-Kutta (RK4) with no knowledge of frames or forces. The propagator handles the rigid-body concerns: state derivative, input validation, and quaternion validity and normalization.

Before integrating, the propagator checks that the time step is finite and positive, that the state, wrench and gravity are finite, and that the input quaternion is valid. Detected failures are reported through the propagation status. The integrated quaternion is normalized once per step, and the norm error before normalization is kept as a diagnostic.

`kSuccess` means the propagator completed the step without detecting a failure. It does **not** guarantee accuracy, which is established separately through convergence studies and reference solutions.

### 8.1 Wrench evaluation timing

The caller evaluates `total_wrench` once at the start of a step, and the propagator holds it constant through all RK4 stages.

For smooth state- or time-dependent loads, this hold generally limits the global convergence order of the coupled simulation to first order, despite the RK4 integrator. This is a deliberate V0 simplification. Re-evaluating loads at each stage would need a stage-wise wrench-evaluation interface or a coupled derivative callback, to be added when a concrete model needs it.

## 9. Dependency direction

```mermaid
flowchart BT
    Models[fdyn/models] --> Core[fdyn/core]
    Vehicle[fdyn/vehicle] --> Core
    Vehicle --> Models
```

`core` depends on neither `models` nor `vehicle`. The caller coordinates the vehicle and core APIs.

## 10. Verification

- **Core tests:** analytic spinning free fall and constant-yaw-rate attitude, fourth-order RK4 convergence, torque-free tumble (conservation and convergence of energy and inertial angular momentum), and mass-property validation. Setups and results are in [`validation.md`](validation.md).
- **Vehicle unit tests:** fake components check zero, one and several wrenches, null rejection, forwarding of state and input, and retention of mass properties.
- **Vehicle/core integration test:** an empty aircraft in free fall matches the analytic solution.

The vehicle tests check assembly, not the physics of any component model.

## 11. Current limitations

Not yet implemented:

- rotor thrust or aerodynamic models, including inflow and blade-element methods;
- fuselage, wing or control-surface aerodynamics;
- engine, rotor-speed or nacelle-actuator dynamics;
- control allocation and flight-control laws;
- time-varying mass properties;
- wrench re-evaluation at RK4 stages;
- configuration loading, visualization, FlightGear or SITL.

New force and moment models plug in through `WrenchComponent`, each documented with its assumptions, valid flight regime, validation evidence and limitations.
