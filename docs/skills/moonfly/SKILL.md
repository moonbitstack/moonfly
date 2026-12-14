---
name: moonfly
description: Use when simulating aerospace vehicles, ISA atmosphere, quadrotor/fixed-wing mixers, or guidance laws in MoonBit with moonfly.
---

# moonfly

## Core Workflow

1. Query atmosphere via `@moonfly.isa(alt_m)`.
2. Build `@vehicle.Quadrotor6DoF::new()` or `@vehicle.Rocket6DoF::new()` and obtain `@contract.Dynamics` (`@contract.Model`) via `.dynamics()`.
3. Drive attitude with `@guidance.QuatAttitudeController::new()` (`@contract.Controller`), longitudinal energy via `@guidance.TecsController`, or lateral track via `@guidance.L1LateralGuidance`.
4. Allocate motor throttles or elevon deflections with `@mixer.QuadXMixer` / `@mixer.FixedWingMixer`.
