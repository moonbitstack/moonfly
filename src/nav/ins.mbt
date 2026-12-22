// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Strapdown IMU mechanization with coning compensation and 15-state manifold
// error-state Kalman filter (`InsEkf`) implementing `@spec.Estimator`.

///|
/// Quaternion integration step using `@lie.So3::exp` preserving exact unit norm.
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
}

///|
/// Creates an `InsEkf` initialized at the origin with identity attitude.
pub fn InsEkf::new(
  gravity~ : Double = 9.80665,
  q_proc~ : Double = 1.0e-3,
  r_pos~ : Double = 0.05,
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
  }
}

///|
/// Current nominal attitude as a normalized `@lie.So3` element.
pub fn InsEkf::attitude(self : InsEkf) -> @lie.So3 {
  self.rot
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
  // First-order discrete error-state propagation + diagonal process noise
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
/// 6D position + velocity measurement `[px, py, pz, vx, vy, vz]`.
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
  let i_kh = @spec.msub(@spec.meye(15), @spec.mmul(k, h))
  self.cov = @spec.mmul(i_kh, self.cov)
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
