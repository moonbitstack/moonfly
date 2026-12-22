///|
fn close(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "attitude controller is silent at the target and flips a negated target" {
  let ctrl = @guidance.QuatAttitudeController::new()
  let state = @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let target = @spec.vof([1.0, 0.0, 0.0, 0.0])
  let tau = @spec.Controller::update(ctrl, state, target, 0.01)
  for i = 0; i < 3; i = i + 1 {
    assert_true(close(@spec.vget(tau, i), 0.0, 1.0e-12))
  }
  let neg = @spec.vof([-1.0, 0.0, 0.0, 0.0])
  let tau_neg = @spec.Controller::update(ctrl, state, neg, 0.01)
  for i = 0; i < 3; i = i + 1 {
    assert_true(close(@spec.vget(tau_neg, i), 0.0, 1.0e-12))
  }
  // Shortest-hemisphere sign check: rotated q near -target takes the short arc.
  let near_neg = @spec.vof([-0.9800665778412416, -0.19866933079506122, 0.0, 0.0])
  let tau_short = @spec.Controller::update(ctrl, state, near_neg, 0.01)
  assert_true(@spec.vget(tau_short, 0) > 0.0)
}

///|
test "attitude controller clamps torque at max_torque and reacts with the right sign" {
  let ctrl = @guidance.QuatAttitudeController::new(
    kp=100.0,
    kd=0.0,
    max_torque=1.5,
  )
  let state = @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let target = @spec.vof([0.9800665778412416, 0.0, 0.19866933079506122, 0.0])
  let tau = @spec.Controller::update(ctrl, state, target, 0.01)
  assert_true(close(@spec.vget(tau, 1), 1.5, 1.0e-12))
  assert_true(close(@spec.vget(tau, 0), 0.0, 1.0e-12))
  assert_true(close(@spec.vget(tau, 2), 0.0, 1.0e-12))
  let qx = @spec.vof([0.9800665778412416, 0.19866933079506122, 0.0, 0.0])
  let tx = @spec.Controller::update(ctrl, state, qx, 0.01)
  assert_true(close(@spec.vget(tx, 0), 1.5, 1.0e-12))
  assert_true(close(@spec.vget(tx, 1), 0.0, 1.0e-12))
  assert_true(close(@spec.vget(tx, 2), 0.0, 1.0e-12))
  let qz = @spec.vof([0.9800665778412416, 0.0, 0.0, 0.19866933079506122])
  let tz = @spec.Controller::update(ctrl, state, qz, 0.01)
  assert_true(close(@spec.vget(tz, 2), 1.5, 1.0e-12))
  assert_true(close(@spec.vget(tz, 0), 0.0, 1.0e-12))
  assert_true(close(@spec.vget(tz, 1), 0.0, 1.0e-12))
  let ctrl2 = @guidance.QuatAttitudeController::new(
    kp=0.0,
    kd=0.5,
    max_torque=10.0,
  )
  let moving = @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0])
  let damped = @spec.Controller::update(
    ctrl2,
    moving,
    @spec.vof([1.0, 0.0, 0.0, 0.0]),
    0.01,
  )
  assert_true(close(@spec.vget(damped, 2), -1.0, 1.0e-12))
}

///|
test "tecs splits energy error between throttle and pitch with clamps" {
  let tecs = @guidance.TecsController::new()
  let (thr0, pitch0) = tecs.compute(100.0, 100.0, 20.0, 20.0, 9.80665)
  assert_true(close(thr0, 0.5, 1.0e-12))
  assert_true(close(pitch0, 0.0, 1.0e-12))
  let (thr1, pitch1) = tecs.compute(100.0, 120.0, 18.0, 22.0, 9.80665)
  assert_true(thr1 > 0.5)
  assert_true(pitch1 > 0.0)
  let (thr2, pitch2) = tecs.compute(0.0, 500.0, 5.0, 60.0, 9.80665)
  assert_true(close(thr2, 1.0, 1.0e-12))
  assert_true(close(pitch2, 0.45, 1.0e-12))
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
  let fast = l1.lateral_accel(40.0, 0.2)
  assert_true(close(fast, 2.0 * pos, 1.0e-9))
  let tight = @guidance.L1LateralGuidance::new(l1_period=9.0, l1_damping=0.707)
  assert_true(tight.lateral_accel(20.0, 0.2) > pos)
  assert_true(close(l1.lateral_accel(0.0, 0.2), 0.0, 1.0e-12))
}
