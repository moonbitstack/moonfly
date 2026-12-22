---
name: moonfly
description: Use when simulating aerospace or marine 6-DoF vehicles, 1976 ISA atmosphere, wind turbulence, QP control allocation, strapdown INS ES-EKF, or geometric guidance laws in MoonBit with moonfly.
---

# moonfly

## Core Workflow

1. Query 7-layer 1976 atmosphere via `@moonfly.isa(alt_m)`, gravity via `@aero.gravity_wgs84(lat, alt)`, winds via `@aero.wind_shear` / `@aero.gust_1cos` / `@aero.DrydenFilter`, and hydrodynamics via `@aero.HydroModel`.
2. Build `@vehicle.Quadrotor6DoF`, `@vehicle.Rocket6DoF`, `@vehicle.FixedWing6DoF`, `@vehicle.Vtol6DoF`, `@vehicle.Flapping6DoF`, or `@vehicle.Marine6DoF` (all implement `@spec.Model`) and pass `@spec.vof(...)` state/control vectors.
3. Fuse IMU + position/velocity with `@nav.InsEkf` (`@spec.Estimator` using `@lie.So3::exp`).
4. Drive attitude with `@guidance.QuatAttitudeController` or `@guidance.So3AttitudeController` (`@spec.Controller`), energy with `@guidance.TecsController`, lateral track with `@guidance.L1LateralGuidance`, intercept with `@guidance.ProportionalNav`, or autonomy with `@guidance.MissionRunner`.
5. Allocate actuators via `@mixer.QuadXMixer`, `@mixer.FixedWingMixer`, or `@mixer.ControlAllocator` backed by `@moonopt/qp.solve_qp_prox`.
