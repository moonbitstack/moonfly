// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Root facade, high-frequency `pub using` re-exports, cascaded `FlightLoop`,
// and deterministic SIL runner for `moonfly`.

///|
pub using @aero {type IsaState, type AeroPolar, type AeroTable, type HydroModel}

///|
pub using @frame {
  type Geodetic,
  type Ecef,
  type Ned,
  type Enu,
  type Eci,
  type Tle,
  type Sgp4Propagator,
  type IgrfModel,
}

///|
pub using @vehicle {
  type Quadrotor6DoF,
  type Multirotor6DoF,
  type FixedWing6DoF,
  type Vtol6DoF,
  type Rocket6DoF,
  type Marine6DoF,
}

///|
pub using @mixer {type EffectivenessMatrix, type ControlAllocator}

///|
pub using @nav {type InsEkf, type SensorFaultFlags, trait NavMeasurement}

///|
pub using @guidance {
  type So3AttitudeController,
  type IndiAttitudeController,
  type DubinsAirplane,
  type MissionRunner,
}

///|
pub using @mavlink {
  type MavFrame,
  type MavDecoder,
  type MavPeerState,
  trait MavSigner,
}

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

///|
/// Ready-to-fly cascaded outer-position / inner-attitude / control-allocation loop.
pub struct FlightLoop {
  attitude : &@spec.Controller
  allocator : @mixer.ControlAllocator
  mass_kg : Double
  gravity : Double
}

///|
/// Assembles a cascaded `FlightLoop` from any `@spec.Controller` and `ControlAllocator`.
pub fn FlightLoop::new(
  attitude : &@spec.Controller,
  allocator : @mixer.ControlAllocator,
  mass_kg~ : Double = 1.5,
  gravity~ : Double = 9.80665,
) -> FlightLoop {
  { attitude, allocator, mass_kg, gravity, }
}

///|
/// Executes one cascaded control tick returning actuator outputs.
/// `att_state`: `[qw, qx, qy, qz, wx, wy, wz]`,
/// `att_target`: `[qw_ref, qx_ref, qy_ref, qz_ref]`.
pub fn FlightLoop::step(
  self : FlightLoop,
  att_state : @moonvec.NDArray,
  att_target : @moonvec.NDArray,
  thrust_n : Double,
  dt : Double,
  sequential~ : Bool = true,
) -> Array[Double] {
  let tau = self.attitude.update(att_state, att_target, dt)
  let wrench = [
    thrust_n,
    @spec.vget(tau, 0),
    @spec.vget(tau, 1),
    @spec.vget(tau, 2),
  ]
  if sequential {
    self.allocator.allocate_sequential(wrench[:])
  } else {
    self.allocator.allocate(wrench[:])
  }
}
