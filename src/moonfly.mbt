///|
pub fn isa(alt_m : Double) -> @aero.IsaState {
  @aero.isa(alt_m)
}

///|
pub fn hover_thrust(mass_kg : Double, gravity~ : Double = 9.80665) -> Double {
  mass_kg * gravity
}

///|
pub fn step_model(
  model : &@contract.Model,
  state : @linear.Vec,
  control : @linear.Vec,
  dt : Double,
) -> @linear.Vec {
  model.step(state, control, dt)
}

///|
pub fn update_controller(
  ctrl : &@contract.Controller,
  state : @linear.Vec,
  target : @linear.Vec,
  dt : Double,
) -> @linear.Vec {
  ctrl.update(state, target, dt)
}
