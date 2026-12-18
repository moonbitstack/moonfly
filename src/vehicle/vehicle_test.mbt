///|
fn close(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "quadrotor step keeps a unit quaternion with non-negative scalar part" {
  let quad = @vehicle.Quadrotor6DoF::new()
  let mut s = @linear.Vec::of([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0,
  ])
  // A non-canonical starting quaternion is flipped before integrating.
  let flipped = quad.step(s, @linear.Vec::of([14.71, 0.0, 0.0, 0.0]), 0.01)
  assert_true(flipped.get(6) >= 0.0)
  let mut i = 0
  while i < 60 {
    s = quad.step(s, @linear.Vec::of([14.71, 0.2, -0.1, 0.05]), 0.01)
    i = i + 1
  }
  let mut norm = 0.0
  let mut j = 6
  while j < 10 {
    norm = norm + s.get(j) * s.get(j)
    j = j + 1
  }
  assert_true(close(norm, 1.0, 1.0e-9))
  assert_true(s.get(6) >= 0.0)
  assert_true(s.get(10) > 0.0)
  assert_true(s.get(11) < 0.0)
}

///|
test "quadrotor thrust tilt accelerates the vehicle laterally" {
  let quad = @vehicle.Quadrotor6DoF::new()
  // 30 degree roll: body thrust leans along +Y in the ENU world frame.
  let mut state = @linear.Vec::of([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.8660254037844387, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  for _i = 0; _i < 10; _i = _i + 1 {
    state = quad.step(
      state,
      @linear.Vec::of([1.5 * 9.80665, 0.0, 0.0, 0.0]),
      0.01,
    )
  }
  assert_true(state.get(4) > 0.0)
  assert_true(state.get(1) > 0.0)
}

///|
test "rocket burns propellant down to dry mass and cuts thrust" {
  let rocket = @vehicle.Rocket6DoF::new(
    dry_mass_kg=10.0,
    prop_mass_kg=5.0,
    isp_s=220.0,
  )
  let plant = rocket.dynamics()
  let mut s = @linear.Vec::of([0.0, 0.0, 15.0])
  let u = @linear.Vec::of([400.0])
  for _i = 0; _i < 1200; _i = _i + 1 {
    s = plant.step(s, u, 0.05)
  }
  // 400 N for 60 s burns about 11 kg of propellant; the 5 kg tank empties and
  // the last burning step may cross dry mass by at most one step of mass flow.
  assert_true(s.get(2) <= 10.0 && s.get(2) > 9.98)
  assert_true(s.get(0) > 0.0)
}

///|
test "rocket coasts to apogee when thrust is zero" {
  let rocket = @vehicle.Rocket6DoF::new()
  let plant = rocket.dynamics()
  let mut s = @linear.Vec::of([0.0, 50.0, 15.0])
  let zero = @linear.Vec::of([0.0])
  let mut peak = 0.0
  for _i = 0; _i < 400; _i = _i + 1 {
    s = plant.step(s, zero, 0.05)
    if s.get(0) > peak {
      peak = s.get(0)
    }
  }
  // Drag slows the ascent and gravity turns it around; mass stays unchanged.
  assert_true(peak < 127.5)
  assert_true(peak > 0.0)
  assert_true(s.get(0) < peak)
  assert_true(close(s.get(2), 15.0, 1.0e-9))
}
