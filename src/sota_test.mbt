// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Verification suite for Wave A1 SOTA upgrades across frame, aero, vehicle,
// mixer, nav, guidance, mavlink, and params.

///|
test "WGS-84 Geodetic/ECEF/NED/ECI roundtrip and IGRF field" {
  let pts : Array[@frame.Geodetic] = [
    @frame.Geodetic::new(0.0, 0.0, 0.0),
    @frame.Geodetic::new(0.697, 2.03, 50.0),
    @frame.Geodetic::new(-0.59, 2.64, 8848.0),
    @frame.Geodetic::new(1.5707963267948966, 0.0, 400000.0),
    @frame.Geodetic::new(-1.5707963267948966, 0.0, 100.0),
  ]
  for g in pts {
    let e = @frame.geodetic_to_ecef(g)
    let back = @frame.ecef_to_geodetic(e)
    let err = (back.alt_m - g.alt_m).abs()
    assert_true(err < 1.0e-7)
  }
  let origin = @frame.Geodetic::new(0.697, 2.03, 100.0)
  let ecef_o = @frame.geodetic_to_ecef(origin)
  let ned = @frame.ecef_to_ned(ecef_o, origin)
  assert_true(
    ned.n_m.abs() < 1.0e-9 && ned.e_m.abs() < 1.0e-9 && ned.d_m.abs() < 1.0e-9,
  )
  let enu = @frame.ned_to_enu({ n_m: 10.0, e_m: 20.0, d_m: -5.0, })
  assert_eq(@frame.enu_to_ned(enu), { n_m: 10.0, e_m: 20.0, d_m: -5.0, })
  let theta = @frame.gmst_rad(2451545.0)
  let eci = @frame.ecef_to_eci(ecef_o, theta)
  let ecef_back = @frame.eci_to_ecef(eci, theta)
  assert_true((ecef_back.x_m - ecef_o.x_m).abs() < 1.0e-6)
  let (gx, gy, gz) = @frame.egm_j2_j4_gravity(ecef_o)
  let gmag = (gx * gx + gy * gy + gz * gz).sqrt()
  assert_true(gmag > 9.7 && gmag < 9.9)
  let igrf = @frame.IgrfModel::new()
  let mf = igrf.field(@frame.Geodetic::new(0.0, 0.0, 0.0), 2025.0)
  assert_true(mf.total_nt > 20000.0 && mf.total_nt < 70000.0)
}

///|
test "SGP4 propagator and Lambert solver" {
  let l1 = "1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927"
  let l2 = "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537"
  let tle = match @frame.Tle::parse(l1, l2) {
    Some(t) => t
    None => fail("valid ISS TLE failed checksum parse")
  }
  assert_eq(tle.norad_id, 25544)
  let prop = @frame.Sgp4Propagator::new(tle)
  let (r0, v0) = prop.propagate(0.0)
  let r0n = (r0.0 * r0.0 + r0.1 * r0.1 + r0.2 * r0.2).sqrt()
  let v0n = (v0.0 * v0.0 + v0.1 * v0.1 + v0.2 * v0.2).sqrt()
  assert_true(r0n > 6600.0 && r0n < 6900.0)
  assert_true(v0n > 7.5 && v0n < 7.9)
  let (r1, _v1) = prop.propagate(45.0)
  let r1n = (r1.0 * r1.0 + r1.1 * r1.1 + r1.2 * r1.2).sqrt()
  assert_true(r1n > 6600.0 && r1n < 6900.0)
  let lam = @frame.lambert_solve((7000.0, 0.0, 0.0), (0.0, 7200.0, 0.0), 1200.0)
  assert_true(lam is Some(_))
}

///|
test "VonKarman turbulence and Fossen skew-symmetric added-mass Coriolis" {
  let rng = @xoshiro.Xoshiro256ss::from_seed(
    b"moonfly-vk-seed-0000000000000001"[:],
  )
  let vk = @aero.VonKarmanFilter::new(alt_m=150.0, level=@aero.Moderate)
  let (lin, rates) = vk.step_rates(25.0, 0.02, 2.4, rng)
  assert_true(lin.0 != 0.0 || lin.1 != 0.0 || lin.2 != 0.0)
  assert_true(rates.0.abs() >= 0.0 && rates.1.abs() >= 0.0)
  let hydro = @aero.HydroModel::new()
  let c = hydro.added_mass_coriolis([1.2, -0.3, 0.4, 0.1, -0.2, 0.3][:])
  // Skew-symmetry: C_A + C_A^T = 0
  for i in 0..<6 {
    for j in 0..<6 {
      assert_true((c[i][j] + c[j][i]).abs() < 1.0e-12)
    }
  }
}

///|
test "true 6-DoF FixedWing trim, VTOL tilt, Multirotor, and Rocket TVC" {
  let fw = @vehicle.FixedWing6DoF::new()
  let trim = fw.solve_trim(20.0, alt_m=100.0)
  assert_true(trim.residual < 1.0e-8)
  let s_fw = @spec.vof([
    0.0, 0.0, 100.0, 20.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let next_fw = fw.step_6dof(
    s_fw,
    @spec.vof([trim.throttle, 0.0, trim.elevator_rad, 0.0]),
    0.02,
  )
  let qn_fw = @spec.vget(next_fw, 6) * @spec.vget(next_fw, 6) +
    @spec.vget(next_fw, 7) * @spec.vget(next_fw, 7) +
    @spec.vget(next_fw, 8) * @spec.vget(next_fw, 8) +
    @spec.vget(next_fw, 9) * @spec.vget(next_fw, 9)
  assert_true((qn_fw - 1.0).abs() < 1.0e-9)

  let vtol = @vehicle.Vtol6DoF::new()
  let s_vtol = @spec.vof([
    0.0, 0.0, 20.0, 10.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2,
  ])
  let next_vtol = vtol.step_6dof(
    s_vtol,
    @spec.vof([0.5, 0.4, 0.8, 0.0, 0.0, 0.0]),
    0.05,
  )
  assert_true(@spec.vget(next_vtol, 13) > 0.2)

  let mr = @vehicle.Multirotor6DoF::new(n_rotors=6)
  assert_eq(mr.rotor_count(), 6)
  let s_mr = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 500.0, 500.0,
    500.0, 500.0, 500.0, 500.0,
  ])
  let next_mr = mr.step(
    s_mr,
    @spec.vof([600.0, 600.0, 600.0, 600.0, 600.0, 600.0]),
    0.01,
  )
  assert_true(@spec.vget(next_mr, 13) > 500.0)

  let rkt = @vehicle.Rocket6DoF::new()
  let s_rkt = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 15.0,
  ])
  let next_rkt = rkt.step_6dof(
    s_rkt,
    @spec.vof([400.0, 0.05, 0.0]),
    0.02,
    wind=(5.0, 0.0, 0.0),
    lat_rad=0.5,
  )
  assert_true(@spec.vget(next_rkt, 13) < 15.0)
  assert_true(@spec.vget(next_rkt, 10).abs() > 0.0)
}

///|
test "sequential desaturation allocator and tilt decomposition" {
  let hex = @mixer.EffectivenessMatrix::hexacopter()
  let alloc = @mixer.ControlAllocator::new(hex, du_max=0.4)
  let u1 = alloc.allocate_sequential([30.0, 0.5, 0.0, 2.0][:])
  for v in u1 {
    assert_true(v >= 0.0 && v <= 0.4 + 1.0e-9)
  }
  let (thrust, tilt) = @mixer.tilt_decompose(10.0, 10.0)
  assert_true((thrust - 14.142135623730951).abs() < 1.0e-9)
  assert_true((tilt - 0.7853981633974483).abs() < 1.0e-9)
}

///|
test "INS ES-EKF dual-sample coning and chi-squared GPS spoofing rejection" {
  let q0 = @lie.So3::identity()
  let (q1, dv) = @nav.strapdown_dual_step(
    q0,
    (0.01, 0.0, 0.0),
    (0.0, 0.01, 0.0),
    (0.0, 0.0, 0.1),
    (0.0, 0.0, 0.1),
  )
  let qn = q1.w * q1.w + q1.x * q1.x + q1.y * q1.y + q1.z * q1.z
  assert_true((qn - 1.0).abs() < 1.0e-12)
  assert_true(dv.2 > 0.19)

  let ekf = @nav.InsEkf::new()
  let imu = @spec.vof([0.0, 0.0, 9.80665, 0.0, 0.0, 0.0])
  for _ in 0..<10 {
    @spec.Estimator::predict(ekf, imu, 0.05)
  }
  // Normal baro reading accepted
  assert_true(ekf.fuse(@nav.BaroMeasurement::new(0.05)))
  // 50 m spoofed GNSS jump must be rejected immediately by chi2 gate
  let accepted = ekf.fuse(@nav.GnssMeasurement::new((50.0, 0.0, 0.0)))
  assert_false(accepted)
  assert_true(ekf.fault_flags().gnss_rejected)
  assert_true(@spec.vget(@spec.Estimator::state(ekf), 0).abs() < 1.0)
}

///|
test "INDI controller, DubinsAirplane, GeoFence, and flare" {
  let indi = @guidance.IndiAttitudeController::new()
  let st = @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  let tgt = @spec.vof([0.9800665778412416, 0.19866933079506122, 0.0, 0.0])
  let tau = @spec.Controller::update(indi, st, tgt, 0.01)
  assert_true(@spec.vget(tau, 0) > 0.0)

  let p0 = @guidance.Pose3D::new(0.0, 0.0, 0.0, 0.0)
  let p1 = @guidance.Pose3D::new(200.0, 100.0, 120.0, 1.57)
  let path = @guidance.DubinsAirplane::plan(
    p0,
    p1,
    r_min_m=40.0,
    gamma_max_rad=0.2,
  )
  assert_true(path.helix_turns >= 1)
  assert_true(path.gamma_rad.abs() <= 0.2 + 1.0e-9)

  let cl = @guidance.Clothoid3D::generate(p0, 50.0, 100.0, 0.0, 0.02)
  assert_true(cl.points.length() > 10)

  let fence = @guidance.GeoFence::new(
    [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)],
    is_inclusion=true,
  )
  assert_false(fence.is_violated(50.0, 50.0))
  assert_true(fence.is_violated(150.0, 50.0))
  let (_, a_lat) = @guidance.loiter_guidance(
    (30.0, 0.0),
    (0.0, 0.0),
    30.0,
    (0.0, 0.0),
    15.0,
  )
  assert_true(a_lat.abs() > 1.0)
  assert_true(@guidance.flare_sink_rate(0.0) > @guidance.flare_sink_rate(5.0))
}

///|
test "MAVLink v2 frame roundtrip, zero-trimming, and mission handshake" {
  let payload = Bytes::from_array([b'\x01', b'\x02', b'\x03', b'\x00', b'\x00'])
  let frame : @mavlink.MavFrame = {
    version: 2,
    incompat_flags: 0,
    compat_flags: 0,
    seq: 7,
    sys_id: 1,
    comp_id: 1,
    msg_id: 0,
    payload,
    crc_extra: @mavlink.common_crc_extra(0),
  }
  let wire = frame.encode()
  let (decoded, used) = @mavlink.MavFrame::decode(
    wire[:],
    @mavlink.common_crc_extra,
  )
  assert_eq(used, wire.length())
  assert_eq(decoded.msg_id, 0)
  assert_eq(decoded.payload.length(), 3) // trailing zeros trimmed
  let restored = @mavlink.pad_payload_zeros(decoded.payload[:], 5)
  assert_eq(restored, payload)

  // Streaming decoder skips leading garbage
  let dec = @mavlink.MavDecoder::new(@mavlink.common_crc_extra)
  let noisy = Bytes::from_array([b'\xAA', b'\xBB']) + wire
  let frames = dec.push(noisy[:])
  assert_eq(frames.length(), 1)

  // Pure Sans-I/O mission upload & heartbeat timeout RTL failsafe
  let st0 = @mavlink.MavPeerState::new()
  let (st1, _) = @mavlink.mav_step(st0, @mavlink.RxHeartbeat, 1_000_000L)
  let (st2, f2) = @mavlink.mav_step(st1, @mavlink.RxMissionCount(2), 1_100_000L)
  assert_eq(f2[0].msg_id, @mavlink.msg_mission_request_int)
  let (st3, _) = @mavlink.mav_step(
    st2,
    @mavlink.RxMissionItem({ seq: 0, lat_e7: 100, lon_e7: 200, alt_m: 20.0, }),
    1_200_000L,
  )
  let (st4, f4) = @mavlink.mav_step(
    st3,
    @mavlink.RxMissionItem({ seq: 1, lat_e7: 300, lon_e7: 400, alt_m: 25.0, }),
    1_300_000L,
  )
  assert_eq(f4[0].msg_id, @mavlink.msg_mission_ack)
  assert_eq(st4.mission_items.length(), 2)
  let (st5, _) = @mavlink.mav_step(st4, @mavlink.Tick, 5_000_000L)
  assert_true(st5.failsafe_rtl)
}

///|
test "FlightParams registry bounds, armed lock, JSON roundtrip, and FlightLoop" {
  let params = @moonfly.FlightParams::default_flight()
  params.set("MC_ROLL_P", @moonfly.RealVal(8.5))
  assert_eq(params["MC_ROLL_P"], @moonfly.RealVal(8.5))
  params.set_armed(true)
  let mut locked = false
  try params.set("VEH_MASS_KG", @moonfly.RealVal(2.0)) catch {
    @moonfly.Refused(_) => locked = true
  } noraise {
    _ => ()
  }
  assert_true(locked)
  params.set_armed(false)
  let snap = params.to_json_string()
  let params2 = @moonfly.FlightParams::default_flight()
  params2.load_json_string(snap)
  assert_eq(params2["MC_ROLL_P"], @moonfly.RealVal(8.5))

  let cfg = @moonfly.FlightConfig::resolve(gravity=9.81)
  assert_eq(cfg.gravity, 9.81)
  let hex = @mixer.EffectivenessMatrix::hexacopter()
  let loop_ctl = @moonfly.FlightLoop::new(
    @guidance.So3AttitudeController::new(),
    @mixer.ControlAllocator::new(hex),
  )
  let out = loop_ctl.step(
    @spec.vof([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    @spec.vof([1.0, 0.0, 0.0, 0.0]),
    20.0,
    0.01,
  )
  assert_eq(out.length(), 6)
}
