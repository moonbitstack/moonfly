///|
test "isa reaches the 11 km tropopause and cools above it" {
  let at11 = @aero.isa(11000.0)
  assert_true((at11.temperature_k - 216.65).abs() < 1.0e-9)
  assert_true((at11.density_kg_m3 - 0.363918).abs() < 1.0e-4)
  let above = @aero.isa(15000.0)
  assert_true((above.temperature_k - 216.65).abs() < 1.0e-9)
  assert_true(above.pressure_pa < at11.pressure_pa)
  assert_true(above.density_kg_m3 < at11.density_kg_m3)
  let ceiling = @aero.isa(20000.0)
  assert_true(ceiling.pressure_pa > 0.0)
  assert_true(ceiling.speed_of_sound_m_s < at11.speed_of_sound_m_s + 1.0e-9)
}

///|
test "isa clamps sub-sea-level altitude and thins monotonically to 20 km" {
  let sea = @aero.isa(0.0)
  let below = @aero.isa(-250.0)
  assert_true((below.density_kg_m3 - sea.density_kg_m3).abs() < 1.0e-12)
  let mut prev = sea.density_kg_m3
  let mut h = 500.0
  while h <= 20000.0 {
    let now = @aero.isa(h).density_kg_m3
    assert_true(now < prev)
    prev = now
    h = h + 500.0
  }
}

///|
test "aero polar gives lift from cl0 and drag from induced term" {
  let polar = @aero.AeroPolar::new()
  let rho = 1.225
  let area = 2.0
  let v = 10.0
  let q = 0.5 * rho * v * v * area
  let (l0, d0) = polar.forces(0.0, v, rho, area)
  assert_true((l0 - q * 0.2).abs() < 1.0e-9)
  assert_true((d0 - q * (0.025 + 0.045 * 0.2 * 0.2)).abs() < 1.0e-9)
  let (l1, d1) = polar.forces(0.1, v, rho, area)
  assert_true(l1 > l0)
  assert_true(d1 > d0)
  let (ln, _d_n) = polar.forces(-0.2 / 5.5, v, rho, area)
  assert_true(ln.abs() < 1.0e-9)
  let (l_half, _d_half) = polar.forces(0.0, v, rho, area / 2.0)
  assert_true((l_half - l0 / 2.0).abs() < 1.0e-9)
}

///|
test "rotor thrust and torque scale with omega squared and density ratio" {
  let rotor = @aero.RotorModel::new()
  let (t1, q1) = rotor.thrust_torque(1000.0, 1.225)
  assert_true((t1 - 12.0).abs() < 1.0e-9)
  assert_true((q1 - 0.2).abs() < 1.0e-9)
  let (t2, q2) = rotor.thrust_torque(2000.0, 1.225)
  assert_true((t2 - 4.0 * t1).abs() < 1.0e-9)
  assert_true((q2 - 4.0 * q1).abs() < 1.0e-9)
  let (t_high, q_high) = rotor.thrust_torque(1000.0, 0.6125)
  assert_true((t_high - t1 / 2.0).abs() < 1.0e-9)
  assert_true((q_high - q1 / 2.0).abs() < 1.0e-9)
}

///|
test "custom polar coefficients are honoured" {
  let polar = @aero.AeroPolar::new(
    cl0=0.5,
    cl_alpha=4.0,
    cd0=0.04,
    k_induced=0.1,
  )
  let (l, d) = polar.forces(0.05, 20.0, 1.0, 1.0)
  let q = 0.5 * 1.0 * 400.0 * 1.0
  let cl = 0.5 + 4.0 * 0.05
  assert_true((l - q * cl).abs() < 1.0e-9)
  assert_true((d - q * (0.04 + 0.1 * cl * cl)).abs() < 1.0e-9)
}
