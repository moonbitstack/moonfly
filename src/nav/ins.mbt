// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Strapdown IMU mechanization with dual-sample Bortz coning/sculling
// compensation and 15-state manifold error-state Kalman filter (`InsEkf`)
// using Joseph symmetric positive-definite covariance updates and chi-squared
// innovation gating.

///|
/// Single-sample quaternion integration step using `@lie.So3::exp`.
pub fn strapdown_attitude_step(
  q : @lie.So3,
  gyro_rad_s : (Double, Double, Double),
  dt : Double,
) -> @lie.So3 {
  let d_rot = @lie.So3::exp(
    gyro_rad_s.0 * dt,
    gyro_rad_s.1 * dt,
    gyro_rad_s.2 * dt,
  )
  q.compose(d_rot).normalize()
}

///|
/// Dual-sample Bortz coning & sculling compensated strapdown step over two
/// consecutive IMU angle/velocity increments `(dtheta1, dtheta2)` and `(dv1, dv2)`.
/// Returns `(coning_corrected_rotation, sculling_corrected_dv_body)`.
pub fn strapdown_dual_step(
  q : @lie.So3,
  dtheta1 : (Double, Double, Double),
  dtheta2 : (Double, Double, Double),
  dv1 : (Double, Double, Double),
  dv2 : (Double, Double, Double),
) -> (@lie.So3, (Double, Double, Double)) {
  // Bortz two-sample coning correction: (2/3) * (dtheta1 x dtheta2)
  let c_x = 2.0 / 3.0 * (dtheta1.1 * dtheta2.2 - dtheta1.2 * dtheta2.1)
  let c_y = 2.0 / 3.0 * (dtheta1.2 * dtheta2.0 - dtheta1.0 * dtheta2.2)
  let c_z = 2.0 / 3.0 * (dtheta1.0 * dtheta2.1 - dtheta1.1 * dtheta2.0)
  let phi_x = dtheta1.0 + dtheta2.0 + c_x
  let phi_y = dtheta1.1 + dtheta2.1 + c_y
  let phi_z = dtheta1.2 + dtheta2.2 + c_z
  let next_q = q.compose(@lie.So3::exp(phi_x, phi_y, phi_z)).normalize()
  // Velocity increment with rotational & sculling compensation
  let dt_sum = (
    dtheta1.0 + dtheta2.0,
    dtheta1.1 + dtheta2.1,
    dtheta1.2 + dtheta2.2,
  )
  let dv_sum = (dv1.0 + dv2.0, dv1.1 + dv2.1, dv1.2 + dv2.2)
  let rot_x = 0.5 * (dt_sum.1 * dv_sum.2 - dt_sum.2 * dv_sum.1)
  let rot_y = 0.5 * (dt_sum.2 * dv_sum.0 - dt_sum.0 * dv_sum.2)
  let rot_z = 0.5 * (dt_sum.0 * dv_sum.1 - dt_sum.1 * dv_sum.0)
  let sc1_x = 2.0 /
    3.0 *
    (
      dtheta1.1 * dv2.2 -
      dtheta1.2 * dv2.1 +
      dv1.1 * dtheta2.2 -
      dv1.2 * dtheta2.1
    )
  let sc1_y = 2.0 /
    3.0 *
    (
      dtheta1.2 * dv2.0 -
      dtheta1.0 * dv2.2 +
      dv1.2 * dtheta2.0 -
      dv1.0 * dtheta2.2
    )
  let sc1_z = 2.0 /
    3.0 *
    (
      dtheta1.0 * dv2.1 -
      dtheta1.1 * dv2.0 +
      dv1.0 * dtheta2.1 -
      dv1.1 * dtheta2.0
    )
  (
    next_q,
    (
      dv_sum.0 + rot_x + sc1_x,
      dv_sum.1 + rot_y + sc1_y,
      dv_sum.2 + rot_z + sc1_z,
    ),
  )
}

///|
/// Snapshot stored in the `InsEkf` delayed-measurement ring buffer.
pub struct InsSnapshot {
  pos : (Double, Double, Double)
  vel : (Double, Double, Double)
  rot : @lie.So3
}

///|
/// 15-state manifold Error-State Extended Kalman Filter for INS navigation.
/// Nominal state vector (length 16):
/// `[px, py, pz, vx, vy, vz, qw, qx, qy, qz, bgx, bgy, bgz, bax, bay, baz]`.
/// Error state covariance is `15 x 15` (position, velocity, `so(3)` attitude
/// error, gyro bias, accel bias).
pub struct InsEkf {
  mut pos : (Double, Double, Double)
  mut vel : (Double, Double, Double)
  mut rot : @lie.So3
  mut bg : (Double, Double, Double)
  mut ba : (Double, Double, Double)
  mut cov : @moonvec.NDArray
  gravity : Double
  q_proc : Double
  r_pos : Double
  faults : SensorFaultFlags
  history : Array[InsSnapshot]
  max_history : Int32
}

///|
/// Creates an `InsEkf` initialized at the origin with identity attitude.
pub fn InsEkf::new(
  gravity~ : Double = 9.80665,
  q_proc~ : Double = 1.0e-3,
  r_pos~ : Double = 0.05,
  max_history~ : Int32 = 32,
) -> InsEkf {
  {
    pos: (0.0, 0.0, 0.0),
    vel: (0.0, 0.0, 0.0),
    rot: @lie.So3::identity(),
    bg: (0.0, 0.0, 0.0),
    ba: (0.0, 0.0, 0.0),
    cov: @spec.mscale(@spec.meye(15), 0.1),
    gravity,
    q_proc,
    r_pos,
    faults: SensorFaultFlags::clean(),
    history: [],
    max_history,
  }
}

///|
/// Current nominal attitude as a normalized `@lie.So3` element.
pub fn InsEkf::attitude(self : InsEkf) -> @lie.So3 {
  self.rot
}

///|
/// Current sensor fault flags populated by `InsEkf::fuse`.
pub fn InsEkf::fault_flags(self : InsEkf) -> SensorFaultFlags {
  self.faults
}

///|
/// Number of saved snapshots in the delayed-measurement ring buffer.
pub fn InsEkf::history_len(self : InsEkf) -> Int32 {
  self.history.length()
}

///|
fn joseph_update(
  cov : @moonvec.NDArray,
  k : @moonvec.NDArray,
  h : @moonvec.NDArray,
  r : @moonvec.NDArray,
) -> @moonvec.NDArray {
  let i_kh = @spec.msub(@spec.meye(15), @spec.mmul(k, h))
  let p_new = @spec.madd(
    @spec.mmul(@spec.mmul(i_kh, cov), @spec.mtrans(i_kh)),
    @spec.mmul(@spec.mmul(k, r), @spec.mtrans(k)),
  )
  // Symmetrize to eliminate floating-point asymmetry
  let sym = @spec.mzeros(15, 15)
  for r_idx in 0..<15 {
    for c_idx in 0..<15 {
      let avg = 0.5 *
        (@spec.mget(p_new, r_idx, c_idx) + @spec.mget(p_new, c_idx, r_idx))
      @spec.mset(sym, r_idx, c_idx, avg)
    }
  }
  sym
}

///|
fn InsEkf::apply_error(self : InsEkf, dx : @moonvec.NDArray) -> Unit {
  self.pos = (
    self.pos.0 + @spec.vget(dx, 0),
    self.pos.1 + @spec.vget(dx, 1),
    self.pos.2 + @spec.vget(dx, 2),
  )
  self.vel = (
    self.vel.0 + @spec.vget(dx, 3),
    self.vel.1 + @spec.vget(dx, 4),
    self.vel.2 + @spec.vget(dx, 5),
  )
  self.rot = self.rot
    .compose(
      @lie.So3::exp(@spec.vget(dx, 6), @spec.vget(dx, 7), @spec.vget(dx, 8)),
    )
    .normalize()
  self.bg = (
    self.bg.0 + @spec.vget(dx, 9),
    self.bg.1 + @spec.vget(dx, 10),
    self.bg.2 + @spec.vget(dx, 11),
  )
  self.ba = (
    self.ba.0 + @spec.vget(dx, 12),
    self.ba.1 + @spec.vget(dx, 13),
    self.ba.2 + @spec.vget(dx, 14),
  )
}

///|
fn InsEkf::mark_fault(self : InsEkf, channel : String, rejected : Bool) -> Unit {
  if rejected {
    self.faults.reject_count = self.faults.reject_count + 1
  }
  match channel {
    "gnss" => self.faults.gnss_rejected = rejected
    "baro" => self.faults.baro_rejected = rejected
    "mag" => self.faults.mag_rejected = rejected
    "airspeed" => self.faults.airspeed_rejected = rejected
    "flow" => self.faults.flow_rejected = rejected
    _ => self.faults.custom_rejected = rejected
  }
}

///|
/// Fuses any open `&NavMeasurement` with Mahalanobis chi-squared innovation
/// gating and Joseph positive-definite covariance update.
/// Returns `true` if accepted, `false` if rejected as an outlier/fault.
pub fn InsEkf::fuse(
  self : InsEkf,
  meas : &NavMeasurement,
) -> Bool raise @spec.Refused {
  let (innov, h, r) = meas.innovation_and_jacobian(self)
  let ht = @spec.mtrans(h)
  let pht = @spec.mmul(self.cov, ht)
  let s = @spec.madd(@spec.mmul(h, pht), r)
  let s_inv = @spec.minv(s)
  let (ok, _d2) = chi2_gate_pass(innov, s_inv, meas.gate_threshold())
  let ch = meas.channel_name()
  if !ok {
    self.mark_fault(ch, true)
    return false
  }
  self.mark_fault(ch, false)
  let k = @spec.mmul(pht, s_inv)
  let dx = @spec.mapply(k, innov)
  self.apply_error(dx)
  self.cov = joseph_update(self.cov, k, h, r)
  true
}

///|
/// Predicts nominal state and error covariance from IMU `[ax, ay, az, wx, wy, wz]`.
pub impl @spec.Estimator for InsEkf with fn predict(self, u, dt) {
  let ax = @spec.vget(u, 0) - self.ba.0
  let ay = @spec.vget(u, 1) - self.ba.1
  let az = @spec.vget(u, 2) - self.ba.2
  let wx = @spec.vget(u, 3) - self.bg.0
  let wy = @spec.vget(u, 4) - self.bg.1
  let wz = @spec.vget(u, 5) - self.bg.2
  let (awx, awy, awz) = self.rot.act(ax, ay, az)
  let az_w = awz - self.gravity
  self.pos = (
    self.pos.0 + self.vel.0 * dt + 0.5 * awx * dt * dt,
    self.pos.1 + self.vel.1 * dt + 0.5 * awy * dt * dt,
    self.pos.2 + self.vel.2 * dt + 0.5 * az_w * dt * dt,
  )
  self.vel = (
    self.vel.0 + awx * dt,
    self.vel.1 + awy * dt,
    self.vel.2 + az_w * dt,
  )
  self.rot = strapdown_attitude_step(self.rot, (wx, wy, wz), dt)
  if self.max_history > 0 {
    self.history.push({ pos: self.pos, vel: self.vel, rot: self.rot, })
    if self.history.length() > self.max_history.to_int() {
      let _ = self.history.remove(0)
    }
  }
  let f = @spec.meye(15)
  @spec.mset(f, 0, 3, dt)
  @spec.mset(f, 1, 4, dt)
  @spec.mset(f, 2, 5, dt)
  @spec.mset(f, 6, 9, -dt)
  @spec.mset(f, 7, 10, -dt)
  @spec.mset(f, 8, 11, -dt)
  @spec.mset(f, 3, 12, -dt)
  @spec.mset(f, 4, 13, -dt)
  @spec.mset(f, 5, 14, -dt)
  let fp = @spec.mmul(f, self.cov)
  let fpf = @spec.mmul(fp, @spec.mtrans(f))
  for i in 0..<15 {
    @spec.madd_to(fpf, i, i, self.q_proc * dt)
  }
  self.cov = fpf
}

///|
/// Updates nominal state from a 3D position measurement `[px, py, pz]`, or
/// 6D position + velocity measurement `[px, py, pz, vx, vy, vz]` using Joseph form.
pub impl @spec.Estimator for InsEkf with fn correct(self, z) {
  let m = @spec.vlen(z)
  if m != 3 && m != 6 {
    raise @spec.Dimension(got=m, want=3)
  }
  let h = @spec.mzeros(m, 15)
  let r = @spec.mscale(@spec.meye(m), self.r_pos)
  let innov = @spec.vzeros(m)
  @spec.mset(h, 0, 0, 1.0)
  @spec.mset(h, 1, 1, 1.0)
  @spec.mset(h, 2, 2, 1.0)
  @spec.vset(innov, 0, @spec.vget(z, 0) - self.pos.0)
  @spec.vset(innov, 1, @spec.vget(z, 1) - self.pos.1)
  @spec.vset(innov, 2, @spec.vget(z, 2) - self.pos.2)
  if m == 6 {
    @spec.mset(h, 3, 3, 1.0)
    @spec.mset(h, 4, 4, 1.0)
    @spec.mset(h, 5, 5, 1.0)
    @spec.vset(innov, 3, @spec.vget(z, 3) - self.vel.0)
    @spec.vset(innov, 4, @spec.vget(z, 4) - self.vel.1)
    @spec.vset(innov, 5, @spec.vget(z, 5) - self.vel.2)
  }
  let ht = @spec.mtrans(h)
  let pht = @spec.mmul(self.cov, ht)
  let s = @spec.madd(@spec.mmul(h, pht), r)
  let s_inv = @spec.minv(s)
  let k = @spec.mmul(pht, s_inv)
  let dx = @spec.mapply(k, innov)
  self.apply_error(dx)
  self.cov = joseph_update(self.cov, k, h, r)
}

///|
/// Returns the 16-element nominal state vector.
pub impl @spec.Estimator for InsEkf with fn state(self) {
  @spec.vof([
    self.pos.0,
    self.pos.1,
    self.pos.2,
    self.vel.0,
    self.vel.1,
    self.vel.2,
    self.rot.w,
    self.rot.x,
    self.rot.y,
    self.rot.z,
    self.bg.0,
    self.bg.1,
    self.bg.2,
    self.ba.0,
    self.ba.1,
    self.ba.2,
  ])
}

///|
/// Returns the `15 x 15` error-state covariance matrix.
pub impl @spec.Estimator for InsEkf with fn covariance(self) {
  self.cov
}
