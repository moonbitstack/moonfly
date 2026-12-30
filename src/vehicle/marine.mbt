// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 6-DoF marine craft (AUV/USV) dynamics using Fossen added-mass Coriolis,
// linear/quadratic damping, Archimedes metacentric restoring wrench, and
// optional 3D ocean current relative velocity coupling.

///|
/// Marine AUV/USV dynamics parameters.
#derive(Eq, @debug.Debug)
pub(all) struct Marine6DoF {
  mass_kg : Double
  ixx : Double
  iyy : Double
  izz : Double
  hydro : @aero.HydroModel
  current_world : (Double, Double, Double)
}

///|
/// Builds a neutrally buoyant `Marine6DoF` underwater vehicle.
pub fn Marine6DoF::new(
  mass_kg~ : Double = 51.25,
  ixx~ : Double = 2.0,
  iyy~ : Double = 8.0,
  izz~ : Double = 8.0,
  hydro? : @aero.HydroModel,
  current_world~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
) -> Marine6DoF {
  let h = match hydro {
    Some(v) => v
    None => @aero.HydroModel::new()
  }
  { mass_kg, ixx, iyy, izz, hydro: h, current_world, }
}

///|
/// Steps the 13-state quaternion `Marine6DoF` model:
/// `[x, y, z, qw, qx, qy, qz, u, v, w, p, q, r]` with Fossen added-mass
/// Coriolis and ocean current coupling.
pub fn Marine6DoF::step_quat(
  self : Marine6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let qw = @spec.vget(x, 3)
    let qx = @spec.vget(x, 4)
    let qy = @spec.vget(x, 5)
    let qz = @spec.vget(x, 6)
    let bu = @spec.vget(x, 7)
    let bv = @spec.vget(x, 8)
    let bw = @spec.vget(x, 9)
    let bp = @spec.vget(x, 10)
    let bq = @spec.vget(x, 11)
    let br = @spec.vget(x, 12)
    let (cw_u, cw_v, cw_w) = rot_world_to_body(
      qw,
      qx,
      qy,
      qz,
      self.current_world.0,
      self.current_world.1,
      self.current_world.2,
    )
    let rel = [bu - cw_u, bv - cw_v, bw - cw_w, bp, bq, br]
    let damp = self.hydro.damping_wrench(rel[:])
    let cor = self.hydro.coriolis_wrench(rel[:])
    let sinp = 2.0 * (qw * qy - qz * qx)
    let theta = @math.asin(
      if sinp > 1.0 {
        1.0
      } else if sinp < -1.0 {
        -1.0
      } else {
        sinp
      },
    )
    let phi = @math.atan2(
      2.0 * (qw * qx + qy * qz),
      1.0 - 2.0 * (qx * qx + qy * qy),
    )
    let (fz_b, tau_r, tau_p) = self.hydro.restoring_wrench(
      self.mass_kg,
      phi,
      theta,
    )
    let (dx, dy, dz) = rot_body_to_world(qw, qx, qy, qz, bu, bv, bw)
    let dqw = 0.5 * (-qx * bp - qy * bq - qz * br)
    let dqx = 0.5 * (qw * bp + qy * br - qz * bq)
    let dqy = 0.5 * (qw * bq - qx * br + qz * bp)
    let dqz = 0.5 * (qw * br + qx * bq - qy * bp)
    let du = (@spec.vget(u, 0) + damp[0] + cor[0]) /
      (self.mass_kg + self.hydro.added_mass[0])
    let dv = (@spec.vget(u, 1) + damp[1] + cor[1]) /
      (self.mass_kg + self.hydro.added_mass[1])
    let dw = (@spec.vget(u, 2) + damp[2] + cor[2] + fz_b) /
      (self.mass_kg + self.hydro.added_mass[2])
    let dp = (@spec.vget(u, 3) + damp[3] + cor[3] + tau_r) /
      (self.ixx + self.hydro.added_mass[3])
    let dq = (@spec.vget(u, 4) + damp[4] + cor[4] + tau_p) /
      (self.iyy + self.hydro.added_mass[4])
    let dr = (@spec.vget(u, 5) + damp[5] + cor[5]) /
      (self.izz + self.hydro.added_mass[5])
    @spec.vof([dx, dy, dz, dqw, dqx, dqy, dqz, du, dv, dw, dp, dq, dr])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  let next = @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
  let arr = @spec.vto_array(next)
  norm_canon_quat(arr, 3)
  @spec.vof(arr)
}

///|
/// State: `[x, y, z, phi, theta, psi, u, v, w, p, q, r]` (12) or
/// quaternion 13-state `[x, y, z, qw, qx, qy, qz, u, v, w, p, q, r]`;
/// control: `[fx, fy, fz, tx, ty, tz]` (6).
pub impl @spec.Model for Marine6DoF with fn step(self, state, control, dt) {
  if @spec.vlen(state) >= 13 {
    return self.step_quat(state, control, dt)
  }
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let phi = @spec.vget(x, 3)
    let theta = @spec.vget(x, 4)
    let psi = @spec.vget(x, 5)
    let bu = @spec.vget(x, 6)
    let bv = @spec.vget(x, 7)
    let bw = @spec.vget(x, 8)
    let bp = @spec.vget(x, 9)
    let bq = @spec.vget(x, 10)
    let br = @spec.vget(x, 11)
    let nu = [bu, bv, bw, bp, bq, br]
    let damp = self.hydro.damping_wrench(nu[:])
    let cor = self.hydro.coriolis_wrench(nu[:])
    let (fz_b, tau_r, tau_p) = self.hydro.restoring_wrench(
      self.mass_kg,
      phi,
      theta,
    )
    let cpsi = @math.cos(psi)
    let spsi = @math.sin(psi)
    let dx = bu * cpsi - bv * spsi
    let dy = bu * spsi + bv * cpsi
    let dz = bw
    let du = (@spec.vget(u, 0) + damp[0] + cor[0]) /
      (self.mass_kg + self.hydro.added_mass[0])
    let dv = (@spec.vget(u, 1) + damp[1] + cor[1]) /
      (self.mass_kg + self.hydro.added_mass[1])
    let dw = (@spec.vget(u, 2) + damp[2] + cor[2] + fz_b) /
      (self.mass_kg + self.hydro.added_mass[2])
    let dp = (@spec.vget(u, 3) + damp[3] + cor[3] + tau_r) /
      (self.ixx + self.hydro.added_mass[3])
    let dq = (@spec.vget(u, 4) + damp[4] + cor[4] + tau_p) /
      (self.iyy + self.hydro.added_mass[4])
    let dr = (@spec.vget(u, 5) + damp[5] + cor[5]) /
      (self.izz + self.hydro.added_mass[5])
    @spec.vof([dx, dy, dz, bp, bq, br, du, dv, dw, dp, dq, dr])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
}

///|
pub impl @spec.Model for Marine6DoF with fn observe(_self, state) {
  state
}
