// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "moonfly v0.2.0: 7-layer ISA, wind/hydro, vehicles, QP allocator, INS ES-EKF, SO(3), PN, mission" {
  // FL01: 7-layer 1976 US Standard Atmosphere (0-86 km) + WGS-84 + Viterna + AeroTable
  let at32 = @aero.isa(32000.0)
  assert_true((at32.temperature_k - 228.65).abs() < 0.05)
  let at47 = @aero.isa(47000.0)
  assert_true((at47.temperature_k - 270.65).abs() < 0.05)
  let at80 = @aero.isa(80000.0)
  assert_true(at80.pressure_pa > 0.0 && at80.density_kg_m3 < at47.density_kg_m3)
  let g_eq = @aero.gravity_wgs84(0.0, 0.0)
  let g_pole = @aero.gravity_wgs84(1.5707963267948966, 0.0)
  assert_true(g_pole > g_eq)
  let polar = @aero.AeroPolar::new()
  let (lv, dv) = polar.forces_viterna(0.8, 20.0, 1.225, 1.0)
  assert_true(lv > 0.0 && dv > 0.0)
  let tbl = @aero.AeroTable::new([0.0, 0.2], [0.0, 0.1], [0.0, 0.5], [
    0.0, 0.1, 0.2, 0.3, 1.0, 1.1, 1.2, 1.3,
  ])
  assert_true((tbl.eval(0.1, 0.0, 0.0) - 0.5).abs() < 1.0e-9)

  // FL02: Wind shear, 1-cosine gust, Dryden deterministic turbulence, Fossen hydro
  let (wx, _, _) = @aero.wind_shear(40.0, ref_alt_m=10.0, ref_speed_m_s=5.0)
  assert_true(wx > 5.0)
  assert_true(@aero.gust_1cos(25.0, length_m=25.0, peak_m_s=4.0) == 4.0)
  assert_true(@aero.gust_1cos(60.0, length_m=25.0, peak_m_s=4.0) == 0.0)
  let rng1 = @xoshiro.Xoshiro256ss::from_seed(
    b"moonfly-dryden-00000000000000001"[:],
  )
  let rng2 = @xoshiro.Xoshiro256ss::from_seed(
    b"moonfly-dryden-00000000000000001"[:],
  )
  let d1 = @aero.DrydenFilter::new()
  let d2 = @aero.DrydenFilter::new()
  let g1 = d1.step(20.0, 0.05, rng1)
  let g2 = d2.step(20.0, 0.05, rng2)
  assert_eq(g1, g2)
  let hydro = @aero.HydroModel::new()
  let (_, tau_r, _) = hydro.restoring_wrench(51.25, 0.2, 0.0)
  assert_true(tau_r < 0.0) // metacentric righting torque opposes roll

  // FL03-FL05: Tsiolkovsky check, FixedWing, VTOL, Flapping, Marine6DoF
  let rkt = @vehicle.Rocket6DoF::new(
    dry_mass_kg=10.0,
    prop_mass_kg=5.0,
    isp_s=220.0,
    cd=0.0,
    gravity=0.0,
  )
  let dv_ideal = rkt.tsiolkovsky_dv()
  let plant_rkt = rkt.dynamics()
  let mut sr = @spec.vof([0.0, 0.0, 15.0])
  let ur = @spec.vof([500.0])
  let dt_r = 0.005
  let mut t_r = 0.0
  while @spec.vget(sr, 2) > 10.0 && t_r < 30.0 {
    let dm = 500.0 / (220.0 * 9.80665)
    let rem = @spec.vget(sr, 2) - 10.0
    let step_dt = if rem < dm * dt_r { rem / dm } else { dt_r }
    sr = plant_rkt.step(sr, ur, step_dt)
    t_r = t_r + step_dt
  }
  assert_true((@spec.vget(sr, 1) - dv_ideal).abs() < 1.0e-3)

  let fw = @vehicle.FixedWing6DoF::new()
  let fws = @spec.Model::step(
    fw,
    @spec.vof([0.0, 100.0, 20.0, 0.0]),
    @spec.vof([0.3, 0.05]),
    0.05,
  )
  assert_true(@spec.vget(fws, 0) > 0.0)

  let vtol = @vehicle.Vtol6DoF::new()
  assert_eq(vtol.blend(5.0), 0.0)
  assert_eq(vtol.blend(25.0), 1.0)
  assert_true((vtol.blend(13.0) - 0.5).abs() < 1.0e-9)
  let vs = @spec.Model::step(
    vtol,
    @spec.vof([0.0, 10.0, 12.0, 0.0]),
    @spec.vof([0.5, 0.5, 0.05]),
    0.05,
  )
  assert_true(@spec.vget(vs, 0) > 0.0)

  let flap = @vehicle.Flapping6DoF::new()
  let fls = @spec.Model::step(
    flap,
    @spec.vof([0.0, 5.0, 0.0, 0.0, 0.0]),
    @spec.vof([1.0]),
    0.01,
  )
  assert_true(@spec.vget(fls, 4) > 0.0)

  let auv = @vehicle.Marine6DoF::new()
  let mut ms = @spec.vof([
    0.0, 0.0, -5.0, 0.2, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let mu = @spec.vof([20.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  for _ in 0..<20 {
    ms = @spec.Model::step(auv, ms, mu, 0.05)
  }
  assert_true(@spec.vget(ms, 0) > 0.0)
  assert_true(@spec.vget(ms, 3).abs() < 0.2) // righting moment reduces roll

  // FL07: Hexacopter QP control allocator handles single-motor failure
  let hex = @mixer.EffectivenessMatrix::hexacopter()
  let alloc = @mixer.ControlAllocator::new(hex)
  alloc.set_healthy(2, false)
  let u_fail = alloc.allocate([30.0, 0.0, 0.0, 0.0][:])
  assert_eq(u_fail[2], 0.0)
  let achieved = hex.wrench(u_fail[:])
  assert_true(achieved[1].abs() < 0.5 && achieved[2].abs() < 0.5)
  assert_true(achieved[0] > 20.0)

  // FL08: 15-state manifold INS ES-EKF
  let ekf = @nav.InsEkf::new()
  let imu = @spec.vof([0.0, 0.0, 9.80665, 0.0, 0.0, 0.1])
  for _ in 0..<10 {
    @spec.Estimator::predict(ekf, imu, 0.05)
  }
  @spec.Estimator::correct(ekf, @spec.vof([0.0, 0.0, 0.0]))
  let q_att = ekf.attitude()
  let qn = q_att.w * q_att.w +
    q_att.x * q_att.x +
    q_att.y * q_att.y +
    q_att.z * q_att.z
  assert_true((qn - 1.0).abs() < 1.0e-10)
  assert_true(@spec.vlen(@spec.Estimator::state(ekf)) == 16)

  // FL09: Lee SO(3) geometric attitude controller
  let so3_ctrl = @guidance.So3AttitudeController::new()
  let q_tilt = @lie.So3::exp(0.3, 0.0, 0.0)
  let so3_tau = @spec.Controller::update(
    so3_ctrl,
    @spec.vof([q_tilt.w, q_tilt.x, q_tilt.y, q_tilt.z, 0.0, 0.0, 0.0]),
    @spec.vof([1.0, 0.0, 0.0, 0.0]),
    0.01,
  )
  assert_true(@spec.vget(so3_tau, 0) < 0.0)

  // FL11: 3D Proportional Navigation
  let pn = @guidance.ProportionalNav::new()
  let (ax, ay, az) = pn.accel((100.0, 0.0, 0.0), (-50.0, 5.0, 0.0))
  assert_true(ax.abs() < 1.0e-6 && ay.abs() > 0.1 && az.abs() < 1.0e-6)

  // FL12: MissionRunner lifecycle & crosswind crab angle
  let mission = @guidance.MissionRunner::new([
    @guidance.Waypoint::new(50.0, 0.0, 20.0),
  ])
  mission.arm_and_launch()
  let (ph1, _) = mission.update((0.0, 0.0, 5.0))
  assert_eq(ph1, @guidance.Takeoff)
  let (ph2, _) = mission.update((0.0, 0.0, 20.0))
  assert_eq(ph2, @guidance.Waypoint)
  let (ph3, _) = mission.update((50.0, 0.0, 20.0))
  assert_eq(ph3, @guidance.Rtl)
  let (ph4, _) = mission.update((0.0, 0.0, 20.0))
  assert_eq(ph4, @guidance.Land)
  let (ph5, _) = mission.update((0.0, 0.0, 0.0))
  assert_eq(ph5, @guidance.Complete)
  let crab = @guidance.wind_corrected_heading(
    (0.0, 0.0),
    (100.0, 0.0),
    (0.0, 8.0),
    20.0,
  )
  assert_true(crab < 0.0) // crabs into +Y crosswind

  // FL14: Deterministic SIL runner
  let quad = @vehicle.Quadrotor6DoF::new()
  let s0 = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let u_hov = @spec.vof([@moonfly.hover_thrust(1.5), 0.0, 0.0, 0.0])
  let final_s = @moonfly.run_sil(quad, s0, fn(_x, _i) { u_hov }, 0.01, 100)
  assert_true(@spec.vget(final_s, 2).abs() < 1.0e-9)
}
