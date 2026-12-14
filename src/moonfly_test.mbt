///|
fn approx_eq(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "isa atmosphere matches reference at sea level and 5km" {
  let s0 = @moonfly.isa(0.0)
  assert_true(approx_eq(s0.temperature_k, 288.15, 1.0e-6))
  assert_true(approx_eq(s0.pressure_pa, 101325.0, 1.0e-3))
  assert_true(approx_eq(s0.density_kg_m3, 1.225000, 1.0e-5))
  assert_true(approx_eq(s0.speed_of_sound_m_s, 340.2940, 1.0e-3))

  let s5 = @moonfly.isa(5000.0)
  assert_true(approx_eq(s5.temperature_k, 255.65, 1.0e-6))
  assert_true(approx_eq(s5.density_kg_m3, 0.736116, 1.0e-4))
}

///|
test "quadx mixer allocates hover, roll/pitch/yaw and clamps saturation" {
  let mix = @mixer.QuadXMixer::new()
  let hover = mix.mix(16.0, 0.0, 0.0, 0.0)
  for u in hover {
    assert_true(approx_eq(u, 0.5, 1.0e-9))
  }
  let (t, r, p, y) = mix.forward_wrench(hover)
  assert_true(approx_eq(t, 16.0, 1.0e-9))
  assert_true(approx_eq(r, 0.0, 1.0e-9))
  assert_true(approx_eq(p, 0.0, 1.0e-9))
  assert_true(approx_eq(y, 0.0, 1.0e-9))

  // Saturation clamping check
  let over = mix.mix(100.0, 10.0, 0.0, 0.0)
  for u in over {
    assert_true(u >= 0.0 && u <= 1.0)
  }
  assert_true(approx_eq(over[1], 1.0, 1.0e-12))
  let under = mix.mix(-5.0, 0.0, 0.0, 0.0)
  for u in under {
    assert_true(approx_eq(u, 0.0, 1.0e-12))
  }
}

///|
test "quadrotor 6dof rk4 hover, 1.2mg ascent and free-fall match python ref" {
  let quad = @vehicle.Quadrotor6DoF::new()
  let model = quad.dynamics()
  let s0 = @linear.Vec::of([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])

  // Hover
  let u_hover = @linear.Vec::of([@moonfly.hover_thrust(1.5), 0.0, 0.0, 0.0])
  let mut s = s0
  for _i = 0; _i < 100; _i = _i + 1 {
    s = @moonfly.step_model(model, s, u_hover, 0.01)
  }
  assert_true(approx_eq(s.get(2), 0.0, 1.0e-9))
  assert_true(approx_eq(s.get(5), 0.0, 1.0e-9))

  // 2s ascent at 1.2 * m * g -> Python ref z=3.922660, vz=3.922660
  let u_asc = @linear.Vec::of([@moonfly.hover_thrust(1.5) * 1.2, 0.0, 0.0, 0.0])
  let mut sa = s0
  for _i = 0; _i < 200; _i = _i + 1 {
    sa = quad.step(sa, u_asc, 0.01)
  }
  assert_true(approx_eq(sa.get(2), 3.922660, 1.0e-4))
  assert_true(approx_eq(sa.get(5), 3.922660, 1.0e-4))

  // Free-fall (thrust = 0) drops z < 0
  let u_zero = @linear.Vec::of([0.0, 0.0, 0.0, 0.0])
  let sf = quad.step(s0, u_zero, 0.1)
  assert_true(sf.get(2) < 0.0 && sf.get(5) < 0.0)
}

///|
test "rocket 6dof burns propellant and climbs" {
  let rocket = @vehicle.Rocket6DoF::new()
  let model = rocket.dynamics()
  let mut s = @linear.Vec::of([0.0, 0.0, 15.0])
  let u = @linear.Vec::of([400.0])
  for _i = 0; _i < 50; _i = _i + 1 {
    s = @moonfly.step_model(model, s, u, 0.02)
  }
  assert_true(s.get(0) > 0.0)
  assert_true(s.get(1) > 0.0)
  assert_true(s.get(2) < 15.0)
}

///|
test "guidance controllers implement contract and compute commands" {
  let ctrl = @guidance.QuatAttitudeController::new()
  let quad = @vehicle.Quadrotor6DoF::new()
  // Tilted initial attitude (~0.2 rad around x)
  let mut s = @linear.Vec::of([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.995004165, 0.099833417, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let target = @linear.Vec::of([1.0, 0.0, 0.0, 0.0])
  let init_err = s.get(7).abs()
  for _i = 0; _i < 120; _i = _i + 1 {
    let att_state = @linear.Vec::of([
      s.get(6),
      s.get(7),
      s.get(8),
      s.get(9),
      s.get(10),
      s.get(11),
      s.get(12),
    ])
    let tau = @moonfly.update_controller(ctrl, att_state, target, 0.01)
    let u = @linear.Vec::of([
      @moonfly.hover_thrust(1.5),
      tau.get(0),
      tau.get(1),
      tau.get(2),
    ])
    s = quad.step(s, u, 0.01)
  }
  assert_true(s.get(7).abs() < init_err * 0.5)

  let tecs = @guidance.TecsController::new()
  let (thr, pitch) = tecs.compute(100.0, 120.0, 20.0, 22.0, 9.80665)
  assert_true(thr > 0.5 && pitch > 0.0)

  let l1 = @guidance.L1LateralGuidance::new()
  let alat = l1.lateral_accel(20.0, 0.2)
  assert_true(alat > 0.0)
}
