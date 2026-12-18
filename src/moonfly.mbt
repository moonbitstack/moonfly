///|
/// Atmosphere state at `alt_m` metres from the ISA model, re-exported from
/// `moonfly/aero`.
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
/// Advance any `@contract.Model` by one step with the given state, control and
/// time step, through the model's own integrator.
pub fn step_model(
  model : &@contract.Model,
  state : @linear.Vec,
  control : @linear.Vec,
  dt : Double,
) -> @linear.Vec {
  model.step(state, control, dt)
}

///|
/// Ask any `@contract.Controller` for a command from the current state, target
/// and time step.
pub fn update_controller(
  ctrl : &@contract.Controller,
  state : @linear.Vec,
  target : @linear.Vec,
  dt : Double,
) -> @linear.Vec {
  ctrl.update(state, target, dt)
}
