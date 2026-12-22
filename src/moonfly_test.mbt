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
  let s0 = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])

  let u_hover = @spec.vof([@moonfly.hover_thrust(1.5), 0.0, 0.0, 0.0])
  let mut s = s0
  for _i = 0; _i < 100; _i = _i + 1 {
    s = @moonfly.step_model(model, s, u_hover, 0.01)
  }
  assert_true(approx_eq(@spec.vget(s, 2), 0.0, 1.0e-9))
  assert_true(approx_eq(@spec.vget(s, 5), 0.0, 1.0e-9))

  let u_asc = @spec.vof([@moonfly.hover_thrust(1.5) * 1.2, 0.0, 0.0, 0.0])
  let mut sa = s0
  for _i = 0; _i < 200; _i = _i + 1 {
    sa = quad.step(sa, u_asc, 0.01)
  }
  assert_true(approx_eq(@spec.vget(sa, 2), 3.922660, 1.0e-4))
  assert_true(approx_eq(@spec.vget(sa, 5), 3.922660, 1.0e-4))

  let u_zero = @spec.vof([0.0, 0.0, 0.0, 0.0])
  let sf = quad.step(s0, u_zero, 0.1)
  assert_true(@spec.vget(sf, 2) < 0.0 && @spec.vget(sf, 5) < 0.0)
}

///|
test "rocket 6dof burns propellant and climbs" {
  let rocket = @vehicle.Rocket6DoF::new()
  let model = rocket.dynamics()
  let mut s = @spec.vof([0.0, 0.0, 15.0])
  let u = @spec.vof([400.0])
  for _i = 0; _i < 50; _i = _i + 1 {
    s = @moonfly.step_model(model, s, u, 0.02)
  }
  assert_true(@spec.vget(s, 0) > 0.0)
  assert_true(@spec.vget(s, 1) > 0.0)
  assert_true(@spec.vget(s, 2) < 15.0)
}

///|
test "guidance controllers implement contract and compute commands" {
  let ctrl = @guidance.QuatAttitudeController::new()
  let quad = @vehicle.Quadrotor6DoF::new()
  let mut s = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.995004165, 0.099833417, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let target = @spec.vof([1.0, 0.0, 0.0, 0.0])
  let init_err = @spec.vget(s, 7).abs()
  for _i = 0; _i < 120; _i = _i + 1 {
    let att_state = @spec.vof([
      @spec.vget(s, 6),
      @spec.vget(s, 7),
      @spec.vget(s, 8),
      @spec.vget(s, 9),
      @spec.vget(s, 10),
      @spec.vget(s, 11),
      @spec.vget(s, 12),
    ])
    let tau = @moonfly.update_controller(ctrl, att_state, target, 0.01)
    let u = @spec.vof([
      @moonfly.hover_thrust(1.5),
      @spec.vget(tau, 0),
      @spec.vget(tau, 1),
      @spec.vget(tau, 2),
    ])
    s = quad.step(s, u, 0.01)
  }
  assert_true(@spec.vget(s, 7).abs() < init_err * 0.5)

  let tecs = @guidance.TecsController::new()
  let (thr, pitch) = tecs.compute(100.0, 120.0, 20.0, 22.0, 9.80665)
  assert_true(thr > 0.5 && pitch > 0.0)

  let l1 = @guidance.L1LateralGuidance::new()
  let alat = l1.lateral_accel(20.0, 0.2)
  assert_true(alat > 0.0)
}
