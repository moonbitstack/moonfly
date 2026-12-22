// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Root facade and deterministic SIL runner for `moonfly`.

///|
/// Atmosphere state at `alt_m` metres from the 7-layer 1976 ISA model.
pub fn isa(alt_m : Double) -> @aero.IsaState {
  @aero.isa(alt_m)
}

///|
/// Collective thrust in newtons needed to hover a `mass_kg` vehicle at
/// `gravity` (default 9.80665 m/s^2).
pub fn hover_thrust(mass_kg : Double, gravity~ : Double = 9.80665) -> Double {
  mass_kg * gravity
}

///|
/// Advance any `@spec.Model` by one step with the given state, control and time step.
pub fn step_model(
  model : &@spec.Model,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  model.step(state, control, dt)
}

///|
/// Ask any `@spec.Controller` for a command from the current state, target and time step.
pub fn update_controller(
  ctrl : &@spec.Controller,
  state : @moonvec.NDArray,
  target : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  ctrl.update(state, target, dt)
}

///|
/// Deterministic Software-in-the-Loop (SIL) closed-loop runner stepping any
/// `@spec.Model` for `steps` fixed-timestep ticks with a pure control closure.
pub fn run_sil(
  model : &@spec.Model,
  initial : @moonvec.NDArray,
  control_fn : (@moonvec.NDArray, Int32) -> @moonvec.NDArray,
  dt : Double,
  steps : Int32,
) -> @moonvec.NDArray {
  let mut state = initial
  for i in 0..<steps.to_int() {
    let u = control_fn(state, i)
    state = model.step(state, u, dt)
  }
  state
}
