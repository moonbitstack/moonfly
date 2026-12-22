<p align="center">
  <img src="docs/assets/logo.svg" width="96" height="96" alt="moonfly mark: an open ring escaping into an ascending trajectory">
</p>

<h1 align="center">moonfly</h1>

<p align="center"><em>Six-degree-of-freedom flight dynamics, atmosphere, control allocation and guidance in pure MoonBit.</em></p>

<p align="center">
  <a href="https://moonbitstack.github.io/moonfly/"><b>Home</b></a> &nbsp;·&nbsp;
  <a href="https://moonbitstack.github.io/moonfly/guide.html"><b>Guide</b></a> &nbsp;·&nbsp;
  <a href="https://moonbitstack.github.io/moonfly/api.html"><b>API reference</b></a> &nbsp;·&nbsp;
  <a href="https://mooncakes.io/docs/moonbitstack/moonfly"><b>mooncakes</b></a> &nbsp;·&nbsp;
  <a href="https://moonbitstack.github.io/moonfly/lab.html"><b>Flight lab</b></a>
</p>

<p align="center">
  <a href="#packages">Packages</a> &nbsp;·&nbsp;
  <a href="#quick-start">Quick start</a> &nbsp;·&nbsp;
  <a href="#a-closed-loop">A closed loop</a> &nbsp;·&nbsp;
  <a href="#proved-laws">Proved laws</a>
</p>

---

**moonfly** carries a vehicle from the first metre above the ground to the edge of the stratosphere. A standard column of air, lift and drag, rotor thrust and torque, four-motor control allocation, rigid-body plants and the control laws that tie them together — small packages that share one contract, so a quadrotor and a sounding rocket look the same to the flight loop.

The same code answers in the browser: the [Flight lab](https://moonbitstack.github.io/moonfly/lab.html) scrubs a 200-step quadrotor hop and an 1801-step rocket flight computed by the compiled library, and the [homepage](https://moonbitstack.github.io/moonfly/) turns the allocation console and atmosphere column live.

## Packages

| Package | Role | Defaults worth knowing |
|:--|:--|:--|
| **`moonfly`** | Root facade: `isa`, `hover_thrust`, `step_model`, `update_controller`, `run_sil` | gravity 9.80665 m/s² |
| **`aero`** | 7-layer 1976 ISA (0–86 km), WGS-84 gravity, Viterna polar, `AeroTable`, Dryden wind, Fossen hydro | `rho` 1.225 kg/m³ · `cl0` 0.2 · `cl_alpha` 5.5 |
| **`mixer`** | `QuadXMixer`, `FixedWingMixer`, `EffectivenessMatrix`, QP `ControlAllocator` | arm 0.25 m · 32 N · roll/pitch priority |
| **`nav`** | Strapdown attitude step and 15-state manifold `InsEkf` (`@spec.Estimator`) | `SO(3)` exponential updates |
| **`vehicle`** | `Quadrotor6DoF`, multi-stage `Rocket6DoF`, `FixedWing6DoF`, `Vtol6DoF`, `Flapping6DoF`, `Marine6DoF` | all implement `@spec.Model` |
| **`guidance`** | `QuatAttitudeController`, Lee `So3AttitudeController`, `TecsController`, `L1LateralGuidance`, 3D `ProportionalNav`, `MissionRunner` | kp 6.0 · kd 1.8 · L1 period 18 s |
| **`laws`** | Five proved invariants over lapse, clamping, allocation and energy | `moon prove src/laws` |

Every vehicle implements `@spec.Model`; every attitude controller implements `@spec.Controller`; `InsEkf` implements `@spec.Estimator`. The modules build and pass on **wasm, wasm-gc, js and native**.

## Quick start

```bash
moon add moonbitstack/moonfly
```

```mbt
test "quick start" {
  let atm = @moonfly.isa(0.0)
  assert_true(atm.density_kg_m3 > 1.2)
  assert_true(atm.speed_of_sound_m_s > 340.0)
  let thrust = @moonfly.hover_thrust(1.5)
  assert_true(thrust > 14.0)
}
```

A 1.5 kg quadrotor hovers at 14.71 N. Read the air at altitude, step a plant, or call any subpackage directly through its documented alias.

## A closed loop

The controller returns body torques, the mixer turns thrust and torques into four motor throttles, and the plant integrates one RK4 step. Nothing else in the loop knows which vehicle it is flying.

```mbt
test "allocation and guidance pieces" {
  let mixer = @mixer.QuadXMixer::new()
  let throttles = mixer.mix(16.0, 0.3, -0.25, 0.08)
  let (thrust, roll, pitch, yaw) = mixer.forward_wrench(throttles)
  assert_true(thrust > 15.9 && thrust < 16.1)
  assert_true(roll > 0.29 && roll < 0.31)
  assert_true(pitch < -0.24 && pitch > -0.26)
  assert_true(yaw > 0.07 && yaw < 0.09)

  let tecs = @guidance.TecsController::new()
  let (throttle, pitch_cmd) = tecs.compute(100.0, 120.0, 18.0, 22.0, 9.80665)
  assert_true(throttle >= 0.0 && throttle <= 1.0)
  assert_true(pitch_cmd >= -0.45 && pitch_cmd <= 0.45)
}
```

Step a quadrotor for two seconds at 1.2× hover thrust:

```mbt
test "two seconds of hover" {
  let quad = @vehicle.Quadrotor6DoF::new()
  let mut state = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let control = @spec.vof([@moonfly.hover_thrust(1.5) * 1.2, 0.0, 0.0, 0.0])
  for _i = 0; _i < 200; _i = _i + 1 {
    state = quad.step(state, control, 0.01)
  }
  assert_true(@spec.vget(state, 2) > 3.92 && @spec.vget(state, 2) < 3.93)
  assert_true(@spec.vget(state, 5) > 3.92 && @spec.vget(state, 5) < 3.93)
}
```

The [guide](https://moonbitstack.github.io/moonfly/guide.html) walks through all seven steps with real output for every listing.

## Proved laws

The `laws` package states five invariants as proof goals for `moon prove`, with pure functions that tests can also call directly:

| Law | Statement |
|:--|:--|
| `law_isa_lapse_monotone` | a higher altitude is never warmer in the troposphere |
| `law_throttle_clamped` | a throttle already inside `[lo, hi]` passes the clamp unchanged |
| `law_quat_sign_canonical` | a quaternion with non-negative scalar part is already canonical |
| `law_mixer_thrust_sum` | non-negative motor thrusts sum to a non-negative total |
| `law_glide_energy_nonneg` | kinetic plus potential energy of a glide never goes negative |

```bash
moon prove src/laws
```

## Documentation

- **Homepage** — [moonbitstack.github.io/moonfly](https://moonbitstack.github.io/moonfly/): the idea, the live atmosphere column, the drawing plate, the allocation console and a studio render annotated against the library.
- **Guide** — [guide.html](https://moonbitstack.github.io/moonfly/guide.html): seven progressive steps from installation to a closed loop, every listing compiled and every output real.
- **API reference** — [api.html](https://moonbitstack.github.io/moonfly/api.html): every public value, type, field, method and trait implementation for all six packages.
- **Flight lab** — [lab.html](https://moonbitstack.github.io/moonfly/lab.html): interactive traces, allocation, ISA column, TECS, L1 and attitude controller.

## Conformance

CI verifies all targets on `ubuntu-26.04`, `macos-26`, and `windows-2025`, and runs a parallel `conformance` job covering `moon prove src/laws` formal invariants, `scripts/verify_fly_ref.py`, `moon test` conformance suite. An `e2e` job also exercises the rendered user-facing interface.

## License

Apache-2.0. See [LICENSE](LICENSE).
