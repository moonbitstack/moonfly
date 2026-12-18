///|
fn close(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "quad-x mix and forward wrench round-trip inside the envelope" {
  let mix = @mixer.QuadXMixer::new()
  let u = mix.mix(16.0, 0.3, -0.25, 0.08)
  for x in u {
    assert_true(x > 0.0 && x < 1.0)
  }
  let (t, r, p, y) = mix.forward_wrench(u)
  assert_true(close(t, 16.0, 1.0e-9))
  assert_true(close(r, 0.3, 1.0e-9))
  assert_true(close(p, -0.25, 1.0e-9))
  assert_true(close(y, 0.08, 1.0e-9))
}

///|
test "quad-x forward wrench clamps out-of-range throttles" {
  let mix = @mixer.QuadXMixer::new()
  let (t, r, p, y) = mix.forward_wrench([2.0, -1.0, 0.5, 0.5])
  // Motor 0 clamps to 1, motor 1 clamps to 0, motors 2 and 3 stay at 0.5.
  let f = 8.0
  let l_eff = 0.25 * 0.7071067811865476
  assert_true(close(t, 2.0 * f, 1.0e-9))
  assert_true(close(r, l_eff * -f, 1.0e-9))
  assert_true(close(p, l_eff * f, 1.0e-9))
  assert_true(close(y, 0.0, 1.0e-9))
}

///|
test "quad-x saturates roll demand and reports the clipped wrench" {
  let mix = @mixer.QuadXMixer::new(
    arm_m=0.25,
    max_thrust_n=32.0,
    yaw_coeff=0.05,
  )
  let u = mix.mix(32.0, 4.0, 0.0, 0.0)
  assert_true(close(u[0], 0.2928932188134524, 1.0e-9))
  assert_true(close(u[1], 1.0, 1.0e-12))
  assert_true(close(u[2], 1.0, 1.0e-12))
  assert_true(close(u[3], 0.2928932188134524, 1.0e-9))
  let (_t, r, _p, _y) = mix.forward_wrench(u)
  // Both left motors reach the ceiling, so roll output is bounded by geometry.
  assert_true(close(r, 2.0, 1.0e-9))
  assert_true(r < 4.0)
}

///|
test "quad-x motor order follows the documented geometry" {
  let mix = @mixer.QuadXMixer::new()
  let roll = mix.mix(16.0, 0.4, 0.0, 0.0)
  // Positive roll raises the left motors (M1 rear-left, M2 front-left).
  assert_true(roll[1] > roll[0] && roll[2] > roll[3])
  let pitch = mix.mix(16.0, 0.0, 0.4, 0.0)
  // Positive pitch raises the front motors (M0 front-right, M2 front-left).
  assert_true(pitch[0] > pitch[1] && pitch[2] > pitch[3])
  let yaw = mix.mix(16.0, 0.0, 0.0, 0.36)
  // Positive yaw raises the counter-clockwise pair (M0, M1).
  assert_true(yaw[0] > yaw[2] && yaw[1] > yaw[3])
}

///|
test "fixed-wing mixer combines surfaces and clamps deflection and throttle" {
  let mix = @mixer.FixedWingMixer::new()
  let (la, ra, rud, thr) = mix.mix(0.5, 0.25, 0.4, 0.5)
  assert_true(close(la, 0.3375, 1.0e-12))
  assert_true(close(ra, -0.1125, 1.0e-12))
  assert_true(close(rud, 0.18, 1.0e-12))
  assert_true(close(thr, 0.5, 1.0e-12))
  let (la2, ra2, rud2, thr2) = mix.mix(0.1, 0.1, -0.2, -1.0)
  assert_true(close(la2, 0.09, 1.0e-12))
  assert_true(close(ra2, 0.0, 1.0e-12))
  assert_true(close(rud2, -0.09, 1.0e-12))
  assert_true(close(thr2, 0.0, 1.0e-12))
  let (_, _, _, thr3) = mix.mix(0.0, 0.0, 0.0, 2.0)
  assert_true(close(thr3, 1.0, 1.0e-12))
}

///|
test "custom fixed-wing deflection limit shrinks every surface" {
  let mix = @mixer.FixedWingMixer::new(max_deflection_rad=0.2)
  let (la, ra, rud, _) = mix.mix(1.0, 1.0, 1.0, 0.5)
  assert_true(close(la, 0.2, 1.0e-12))
  assert_true(close(ra, 0.0, 1.0e-12))
  assert_true(close(rud, 0.2, 1.0e-12))
}
