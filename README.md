# moonfly

Pure MoonBit flight dynamics, ISA aerodynamics, control allocation, and guidance library built on `moonmcl`.

## Packages

- `aero` — ISA troposphere/stratosphere atmosphere, lift/drag polar, and rotor thrust/torque.
- `mixer` — `QuadXMixer` (with saturation clamping) and `FixedWingMixer`.
- `vehicle` — `Quadrotor6DoF` and `Rocket6DoF` implementing `@contract.Dynamics` / `@contract.Model` (RK4).
- `guidance` — `QuatAttitudeController` (implementing `@contract.Controller`), `TecsController`, and `L1LateralGuidance`.

## Quick Start

```moonbit
test "readme quick start" {
  let atm = @moonfly.isa(0.0)
  assert_true(atm.density_kg_m3 > 1.2)
  let thrust = @moonfly.hover_thrust(1.5)
  assert_true(thrust > 14.0)
}
```

## Conformance

- 6-DOF rigid-body kinematics, PID/attitude control, and waypoint guidance invariants proved in `src/laws` (`moon prove src/laws`) and cross-checked with `scripts/verify_fly_ref.py`.
