// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 6-DoF rigid-body quadrotor dynamics implementing `@spec.Model`.

///|
/// Rigid-body quadrotor parameters: mass, gravity, principal inertias and a
/// linear drag coefficient.
#derive(Eq, @debug.Debug)
pub(all) struct Quadrotor6DoF {
  mass_kg : Double
  gravity : Double
  ixx : Double
  iyy : Double
  izz : Double
  drag_lin : Double
}

///|
/// Build a quadrotor. Defaults are a 1.5 kg airframe, gravity 9.80665 m/s^2,
/// inertias 0.029 / 0.029 / 0.055 kg m^2 and no linear drag.
pub fn Quadrotor6DoF::new(
  mass_kg~ : Double = 1.5,
  gravity~ : Double = 9.80665,
  ixx~ : Double = 0.029,
  iyy~ : Double = 0.029,
  izz~ : Double = 0.055,
  drag_lin~ : Double = 0.0,
) -> Quadrotor6DoF {
  { mass_kg, gravity, ixx, iyy, izz, drag_lin, }
}

///|
/// 6-DoF rigid-body quadrotor dynamics in an ENU (Z-up) frame, integrated with
/// RK4. State: `[px, py, pz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz]`; control:
/// `[thrust_n, tau_x, tau_y, tau_z]`.
pub fn Quadrotor6DoF::dynamics(self : Quadrotor6DoF) -> @spec.Dynamics {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
    let vx = @spec.vget(x, 3)
    let vy = @spec.vget(x, 4)
    let vz = @spec.vget(x, 5)
    let qw = @spec.vget(x, 6)
    let qx = @spec.vget(x, 7)
    let qy = @spec.vget(x, 8)
    let qz = @spec.vget(x, 9)
    let wx = @spec.vget(x, 10)
    let wy = @spec.vget(x, 11)
    let wz = @spec.vget(x, 12)
    let thrust = @spec.vget(u, 0)
    let tx = @spec.vget(u, 1)
    let ty = @spec.vget(u, 2)
    let tz = @spec.vget(u, 3)
    let fx_w = 2.0 * (qx * qz + qw * qy) * thrust - self.drag_lin * vx
    let fy_w = 2.0 * (qy * qz - qw * qx) * thrust - self.drag_lin * vy
    let fz_w = (qw * qw - qx * qx - qy * qy + qz * qz) * thrust -
      self.drag_lin * vz
    let ax = fx_w / self.mass_kg
    let ay = fy_w / self.mass_kg
    let az = fz_w / self.mass_kg - self.gravity
    let dqw = 0.5 * (-qx * wx - qy * wy - qz * wz)
    let dqx = 0.5 * (qw * wx + qy * wz - qz * wy)
    let dqy = 0.5 * (qw * wy - qx * wz + qz * wx)
    let dqz = 0.5 * (qw * wz + qx * wy - qy * wx)
    let dwx = (tx - (self.izz - self.iyy) * wy * wz) / self.ixx
    let dwy = (ty - (self.ixx - self.izz) * wz * wx) / self.iyy
    let dwz = (tz - (self.iyy - self.ixx) * wx * wy) / self.izz
    @spec.vof([vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, dwx, dwy, dwz])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray {
    @spec.vof([
      @spec.vget(x, 0),
      @spec.vget(x, 1),
      @spec.vget(x, 2),
      @spec.vget(x, 6),
      @spec.vget(x, 7),
      @spec.vget(x, 8),
      @spec.vget(x, 9),
    ])
  }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4)
}

///|
/// Advances one RK4 step and re-normalizes the quaternion with canonical non-negative scalar part.
pub fn Quadrotor6DoF::step(
  self : Quadrotor6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  let next = self.dynamics().step(state, control, dt)
  let arr = @spec.vto_array(next)
  let qnorm = (arr[6] * arr[6] +
  arr[7] * arr[7] +
  arr[8] * arr[8] +
  arr[9] * arr[9]).sqrt()
  if qnorm > 1.0e-12 {
    let sign = if arr[6] < 0.0 { -1.0 } else { 1.0 }
    arr[6] = sign * arr[6] / qnorm
    arr[7] = sign * arr[7] / qnorm
    arr[8] = sign * arr[8] / qnorm
    arr[9] = sign * arr[9] / qnorm
  }
  @spec.vof(arr)
}

///|
pub impl @spec.Model for Quadrotor6DoF with fn step(self, state, control, dt) {
  self.step(state, control, dt)
}

///|
pub impl @spec.Model for Quadrotor6DoF with fn observe(self, state) {
  self.dynamics().observe(state)
}
