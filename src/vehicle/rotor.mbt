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

///|
/// General N-rotor rigid-body vehicle with first-order motor lag and rotor
/// gyroscopic precession torque.
/// State length `13 + n_rotors`:
/// `[px, py, pz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz, omega_0..omega_{n-1}]`.
/// Control length `n_rotors`: commanded rotor speeds `rad/s`.
pub struct Multirotor6DoF {
  mass_kg : Double
  gravity : Double
  ixx : Double
  iyy : Double
  izz : Double
  drag_lin : Double
  rotor_pos_x : Array[Double]
  rotor_pos_y : Array[Double]
  rotor_spin : Array[Double]
  k_thrust : Double
  k_torque : Double
  j_rotor : Double
  motor_tau_s : Double
}

///|
/// Builds a symmetric `n_rotors` multirotor with arm radius `arm_m`.
pub fn Multirotor6DoF::new(
  n_rotors~ : Int32 = 6,
  arm_m~ : Double = 0.3,
  mass_kg~ : Double = 2.0,
  gravity~ : Double = 9.80665,
  ixx~ : Double = 0.04,
  iyy~ : Double = 0.04,
  izz~ : Double = 0.075,
  drag_lin~ : Double = 0.1,
  k_thrust~ : Double = 1.2e-5,
  k_torque~ : Double = 2.0e-7,
  j_rotor~ : Double = 6.0e-5,
  motor_tau_s~ : Double = 0.03,
) -> Multirotor6DoF {
  let n = if n_rotors < 3 { 3 } else { n_rotors.to_int() }
  let rx : Array[Double] = []
  let ry : Array[Double] = []
  let spin : Array[Double] = []
  for i in 0..<n {
    let ang = i.to_double() * 6.283185307179586 / n.to_double()
    rx.push(arm_m * @math.cos(ang))
    ry.push(arm_m * @math.sin(ang))
    spin.push(if i % 2 == 0 { 1.0 } else { -1.0 })
  }
  {
    mass_kg,
    gravity,
    ixx,
    iyy,
    izz,
    drag_lin,
    rotor_pos_x: rx,
    rotor_pos_y: ry,
    rotor_spin: spin,
    k_thrust,
    k_torque,
    j_rotor,
    motor_tau_s,
  }
}

///|
/// Number of rotors in this multirotor configuration.
pub fn Multirotor6DoF::rotor_count(self : Multirotor6DoF) -> Int32 {
  self.rotor_pos_x.length()
}

///|
/// Advances the `Multirotor6DoF` state by one RK4 step with canonical quaternion.
pub fn Multirotor6DoF::step(
  self : Multirotor6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  let n = self.rotor_pos_x.length()
  let tau = if self.motor_tau_s > 1.0e-4 { self.motor_tau_s } else { 1.0e-4 }
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
    let pz = @spec.vget(x, 2)
    let vx = @spec.vget(x, 3)
    let vy = @spec.vget(x, 4)
    let vz = @spec.vget(x, 5)
    let qw = @spec.vget(x, 6)
    let qx = @spec.vget(x, 7)
    let qy = @spec.vget(x, 8)
    let wz_b = @spec.vget(x, 12)
    let qz = @spec.vget(x, 9)
    let wx = @spec.vget(x, 10)
    let wy = @spec.vget(x, 11)
    let rho_ratio = @aero.isa(pz).density_kg_m3 / 1.225
    let mut thrust = 0.0
    let mut tx = 0.0
    let mut ty = 0.0
    let mut tz = 0.0
    let mut omega_net = 0.0
    let d_omega : Array[Double] = []
    for i in 0..<n {
      let w_i = if 13 + i < @spec.vlen(x) { @spec.vget(x, 13 + i) } else { 0.0 }
      let w_cmd = if i < @spec.vlen(u) { @spec.vget(u, i) } else { 0.0 }
      let w_pos = if w_i > 0.0 { w_i } else { 0.0 }
      let f_i = self.k_thrust * rho_ratio * w_pos * w_pos
      let q_i = self.k_torque * rho_ratio * w_pos * w_pos
      thrust = thrust + f_i
      tx = tx + self.rotor_pos_y[i] * f_i
      ty = ty - self.rotor_pos_x[i] * f_i
      tz = tz + self.rotor_spin[i] * q_i
      omega_net = omega_net + self.rotor_spin[i] * w_pos
      d_omega.push((w_cmd - w_i) / tau)
    }
    // Rotor gyroscopic precession torque: omega_b x [0, 0, J_r * omega_net]
    let gy_x = -self.j_rotor * wy * omega_net
    let gy_y = self.j_rotor * wx * omega_net
    let fx_w = 2.0 * (qx * qz + qw * qy) * thrust - self.drag_lin * vx
    let fy_w = 2.0 * (qy * qz - qw * qx) * thrust - self.drag_lin * vy
    let fz_w = (qw * qw - qx * qx - qy * qy + qz * qz) * thrust -
      self.drag_lin * vz
    let ax = fx_w / self.mass_kg
    let ay = fy_w / self.mass_kg
    let az = fz_w / self.mass_kg - self.gravity
    let dqw = 0.5 * (-qx * wx - qy * wy - qz * wz_b)
    let dqx = 0.5 * (qw * wx + qy * wz_b - qz * wy)
    let dqy = 0.5 * (qw * wy - qx * wz_b + qz * wx)
    let dqz = 0.5 * (qw * wz_b + qx * wy - qy * wx)
    let dwx = (tx + gy_x - (self.izz - self.iyy) * wy * wz_b) / self.ixx
    let dwy = (ty + gy_y - (self.ixx - self.izz) * wz_b * wx) / self.iyy
    let dwz = (tz - (self.iyy - self.ixx) * wx * wy) / self.izz
    let out = [vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, dwx, dwy, dwz]
    for dw in d_omega {
      out.push(dw)
    }
    @spec.vof(out)
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  let next = @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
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
pub impl @spec.Model for Multirotor6DoF with fn step(self, state, control, dt) {
  self.step(state, control, dt)
}

///|
pub impl @spec.Model for Multirotor6DoF with fn observe(_self, state) {
  state
}
