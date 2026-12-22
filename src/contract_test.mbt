///|
test "root facade steps models and controllers through the contract" {
  let quad = @vehicle.Quadrotor6DoF::new()
  let model = quad.dynamics()
  let state = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let u = @spec.vof([@moonfly.hover_thrust(1.5), 0.0, 0.0, 0.0])
  let after = @moonfly.step_model(model, state, u, 0.01)
  assert_true(@spec.vget(after, 2).abs() < 1.0e-9)
  assert_true(@spec.vget(after, 6) > 0.99)

  let ctrl = @guidance.QuatAttitudeController::new()
  let att = @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let tx = @spec.vof([0.9961946980917455, 0.0, 0.08715574274765817, 0.0])
  let tau = @moonfly.update_controller(ctrl, att, tx, 0.01)
  assert_true(@spec.vget(tau, 1) > 0.0)
  assert_true(@spec.vget(tau, 0) == 0.0 && @spec.vget(tau, 2) == 0.0)
}

///|
test "root isa agrees with aero and hover thrust scales with gravity" {
  let a = @moonfly.isa(11000.0)
  let b = @aero.isa(11000.0)
  assert_true(a == b)
  let earth = @moonfly.hover_thrust(2.0)
  let moon = @moonfly.hover_thrust(2.0, gravity=1.62)
  assert_true((earth - 2.0 * 9.80665).abs() < 1.0e-12)
  assert_true((moon - 2.0 * 1.62).abs() < 1.0e-12)
}
