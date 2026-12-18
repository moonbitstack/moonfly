///|
fn close(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "attitude controller is silent at the target and flips a negated target" {
  let ctrl = @guidance.QuatAttitudeController::new()
  let state = @linear.Vec::of([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let target = @linear.Vec::of([1.0, 0.0, 0.0, 0.0])
  let tau = @contract.Controller::update(ctrl, state, target, 0.01)
  for i = 0; i < 3; i = i + 1 {
    assert_true(close(tau.get(i), 0.0, 1.0e-12))
  }
  // q and -q are the same attitude, so the controller output must not jump.
  let neg = @linear.Vec::of([-1.0, 0.0, 0.0, 0.0])
  let tau_neg = @contract.Controller::update(ctrl, state, neg, 0.01)
  for i = 0; i < 3; i = i + 1 {
    assert_true(close(tau_neg.get(i), 0.0, 1.0e-12))
  }
}

///|
test "attitude controller clamps torque at max_torque and reacts with the right sign" {
  let ctrl = @guidance.QuatAttitudeController::new(
    kp=100.0,
    kd=0.0,
    max_torque=1.5,
  )
  let state = @linear.Vec::of([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let target = @linear.Vec::of([
    0.9800665778412416, 0.0, 0.19866933079506122, 0.0,
  ])
  let tau = @contract.Controller::update(ctrl, state, target, 0.01)
  assert_true(close(tau.get(1), 1.5, 1.0e-12))
  assert_true(close(tau.get(0), 0.0, 1.0e-12))
  assert_true(close(tau.get(2), 0.0, 1.0e-12))
  // Each axis clamps at the same limit: roll about x and yaw about z.
  let qx = @linear.Vec::of([0.9800665778412416, 0.19866933079506122, 0.0, 0.0])
  let tx = @contract.Controller::update(ctrl, state, qx, 0.01)
  assert_true(close(tx.get(0), 1.5, 1.0e-12))
  assert_true(close(tx.get(1), 0.0, 1.0e-12))
  assert_true(close(tx.get(2), 0.0, 1.0e-12))
  let qz = @linear.Vec::of([0.9800665778412416, 0.0, 0.0, 0.19866933079506122])
  let tz = @contract.Controller::update(ctrl, state, qz, 0.01)
  assert_true(close(tz.get(2), 1.5, 1.0e-12))
  assert_true(close(tz.get(0), 0.0, 1.0e-12))
  assert_true(close(tz.get(1), 0.0, 1.0e-12))
  // Rate damping opposes the current body rate.
  let ctrl2 = @guidance.QuatAttitudeController::new(
    kp=0.0,
    kd=0.5,
    max_torque=10.0,
  )
  let moving = @linear.Vec::of([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0])
  let damped = @contract.Controller::update(
    ctrl2,
    moving,
    @linear.Vec::of([1.0, 0.0, 0.0, 0.0]),
    0.01,
  )
  assert_true(close(damped.get(2), -1.0, 1.0e-12))
}

///|
test "tecs splits energy error between throttle and pitch with clamps" {
  let tecs = @guidance.TecsController::new()
  let (thr0, pitch0) = tecs.compute(100.0, 100.0, 20.0, 20.0, 9.80665)
  assert_true(close(thr0, 0.5, 1.0e-12))
  assert_true(close(pitch0, 0.0, 1.0e-12))
  // Too low and too slow: both throttle and pitch increase.
  let (thr1, pitch1) = tecs.compute(100.0, 120.0, 18.0, 22.0, 9.80665)
  assert_true(thr1 > 0.5)
  assert_true(pitch1 > 0.0)
  // Big positive error saturates throttle at 1 and pitch at 0.45 rad.
  let (thr2, pitch2) = tecs.compute(0.0, 500.0, 5.0, 60.0, 9.80665)
  assert_true(close(thr2, 1.0, 1.0e-12))
  assert_true(close(pitch2, 0.45, 1.0e-12))
  // Big negative error hits the lower bound.
  let (thr3, pitch3) = tecs.compute(500.0, 0.0, 60.0, 5.0, 9.80665)
  assert_true(close(thr3, 0.0, 1.0e-12))
  assert_true(close(pitch3, -0.45, 1.0e-12))
}

///|
test "l1 guidance is zero on track, signed with eta and smooth in ground speed" {
  let l1 = @guidance.L1LateralGuidance::new()
  assert_true(close(l1.lateral_accel(20.0, 0.0), 0.0, 1.0e-12))
  let pos = l1.lateral_accel(20.0, 0.2)
  let neg = l1.lateral_accel(20.0, -0.2)
  assert_true(pos > 0.0)
  assert_true(close(pos, -neg, 1.0e-12))
  // The L1 distance grows with ground speed, so acceleration scales linearly.
  let fast = l1.lateral_accel(40.0, 0.2)
  assert_true(close(fast, 2.0 * pos, 1.0e-9))
  // A shorter period asks for a sharper turn.
  let tight = @guidance.L1LateralGuidance::new(l1_period=9.0, l1_damping=0.707)
  assert_true(tight.lateral_accel(20.0, 0.2) > pos)
  // Zero ground speed cannot produce lateral acceleration.
  assert_true(close(l1.lateral_accel(0.0, 0.2), 0.0, 1.0e-12))
}
