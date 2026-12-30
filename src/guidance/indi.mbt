// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Incremental Nonlinear Dynamic Inversion (`INDI`) fault-tolerant attitude and
// linear-acceleration controllers (Smeur et al., JGCD 2016), implementing
// `@spec.Controller` with synchronized 2nd-order Butterworth low-pass filters.

///|
/// Direct-Form-II transposed 2nd-order Butterworth low-pass filter used to
/// synchronize measured angular/linear acceleration and actuator feedback.
pub struct Butter2 {
  mut y1 : Double
  mut y2 : Double
  mut x1 : Double
  mut x2 : Double
  mut b0 : Double
  mut b1 : Double
  mut b2 : Double
  mut a1 : Double
  mut a2 : Double
  cutoff_hz : Double
  mut last_dt : Double
}

///|
/// Constructs a zero-initialized `Butter2` low-pass filter at `cutoff_hz`.
pub fn Butter2::new(cutoff_hz~ : Double = 15.0) -> Butter2 {
  {
    y1: 0.0,
    y2: 0.0,
    x1: 0.0,
    x2: 0.0,
    b0: 1.0,
    b1: 0.0,
    b2: 0.0,
    a1: 0.0,
    a2: 0.0,
    cutoff_hz,
    last_dt: 0.0,
  }
}

///|
fn Butter2::configure(self : Butter2, dt : Double) -> Unit {
  if (dt - self.last_dt).abs() < 1.0e-9 {
    return
  }
  self.last_dt = dt
  let fs = if dt > 1.0e-6 { 1.0 / dt } else { 100.0 }
  let fc = if self.cutoff_hz < 0.45 * fs { self.cutoff_hz } else { 0.45 * fs }
  let k = @math.tan(3.141592653589793 * fc / fs)
  let norm = 1.0 / (1.0 + 1.4142135623730951 * k + k * k)
  self.b0 = k * k * norm
  self.b1 = 2.0 * self.b0
  self.b2 = self.b0
  self.a1 = 2.0 * (k * k - 1.0) * norm
  self.a2 = (1.0 - 1.4142135623730951 * k + k * k) * norm
}

///|
/// Filters one scalar sample `x` at sample period `dt`.
pub fn Butter2::step(self : Butter2, x : Double, dt : Double) -> Double {
  self.configure(dt)
  let y = self.b0 * x +
    self.b1 * self.x1 +
    self.b2 * self.x2 -
    self.a1 * self.y1 -
    self.a2 * self.y2
  self.x2 = self.x1
  self.x1 = x
  self.y2 = self.y1
  self.y1 = y
  y
}

///|
/// Resets filter history to zero.
pub fn Butter2::reset(self : Butter2) -> Unit {
  self.y1 = 0.0
  self.y2 = 0.0
  self.x1 = 0.0
  self.x2 = 0.0
}

///|
/// Incremental Nonlinear Dynamic Inversion (`INDI`) attitude controller.
/// Cancels aerodynamic model mismatch and slow external torque disturbances
/// using only control effectiveness `g_inv` and filtered angular acceleration:
/// `tau = tau_f + g_inv * (nu - omega_dot_f)`.
pub struct IndiAttitudeController {
  kp : Double
  kd : Double
  g_inv : (Double, Double, Double)
  max_torque : Double
  w_prev : Array[Double]
  wdot_flt : Array[Butter2]
  u_flt : Array[Butter2]
  u_prev : Array[Double]
}

///|
/// Builds an `IndiAttitudeController` with per-axis inertia effectiveness
/// `g_inv = (ixx, iyy, izz)` and Butterworth cutoff `cutoff_hz`.
pub fn IndiAttitudeController::new(
  kp~ : Double = 12.0,
  kd~ : Double = 4.0,
  g_inv~ : (Double, Double, Double) = (0.029, 0.029, 0.055),
  max_torque~ : Double = 4.0,
  cutoff_hz~ : Double = 18.0,
) -> IndiAttitudeController {
  {
    kp,
    kd,
    g_inv,
    max_torque,
    w_prev: [0.0, 0.0, 0.0],
    wdot_flt: [
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
    ],
    u_flt: [
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
    ],
    u_prev: [0.0, 0.0, 0.0],
  }
}

///|
/// Implements `@spec.Controller`: state `[qw, qx, qy, qz, wx, wy, wz]`,
/// target `[qw_ref, qx_ref, qy_ref, qz_ref]`, returns `[tx, ty, tz]`.
pub impl @spec.Controller for IndiAttitudeController with fn update(
  self,
  state,
  target,
  dt,
) {
  let safe_dt = if dt > 1.0e-5 { dt } else { 1.0e-5 }
  let qw = @spec.vget(state, 0)
  let qx = @spec.vget(state, 1)
  let qy = @spec.vget(state, 2)
  let qz = @spec.vget(state, 3)
  let wx = @spec.vget(state, 4)
  let wy = @spec.vget(state, 5)
  let wz = @spec.vget(state, 6)
  let rw = @spec.vget(target, 0)
  let rx = @spec.vget(target, 1)
  let ry = @spec.vget(target, 2)
  let rz = @spec.vget(target, 3)
  // Shortest-hemisphere canonical quaternion error
  let ew = qw * rw + qx * rx + qy * ry + qz * rz
  let sign = if ew < 0.0 { -1.0 } else { 1.0 }
  let e_att = [
    sign * (qw * rx - qx * rw - qy * rz + qz * ry),
    sign * (qw * ry + qx * rz - qy * rw - qz * rx),
    sign * (qw * rz - qx * ry + qy * rx - qz * rw),
  ]
  let w_cur = [wx, wy, wz]
  let g_arr = [self.g_inv.0, self.g_inv.1, self.g_inv.2]
  let out = Array::make(3, 0.0)
  for i in 0..<3 {
    let wdot_raw = (w_cur[i] - self.w_prev[i]) / safe_dt
    self.w_prev[i] = w_cur[i]
    let wdot_f = self.wdot_flt[i].step(wdot_raw, safe_dt)
    let u_f = self.u_flt[i].step(self.u_prev[i], safe_dt)
    let nu = self.kp * e_att[i] - self.kd * w_cur[i]
    let u_cmd = clamp_att(
      u_f + g_arr[i] * (nu - wdot_f),
      -self.max_torque,
      self.max_torque,
    )
    self.u_prev[i] = u_cmd
    out[i] = u_cmd
  }
  @spec.vof(out)
}

///|
pub impl @spec.Controller for IndiAttitudeController with fn reset(self) {
  for i in 0..<3 {
    self.w_prev[i] = 0.0
    self.u_prev[i] = 0.0
    self.wdot_flt[i].reset()
    self.u_flt[i].reset()
  }
}

///|
/// Outer-loop `INDI` linear acceleration controller tracking `[px, py, pz]`
/// by incrementally compensating unmodeled drag and wind force disturbances.
pub struct IndiAccelController {
  kp_pos : Double
  kd_vel : Double
  mass_kg : Double
  max_accel : Double
  v_prev : Array[Double]
  a_flt : Array[Butter2]
  f_flt : Array[Butter2]
  f_prev : Array[Double]
}

///|
/// Builds an `IndiAccelController`.
pub fn IndiAccelController::new(
  kp_pos~ : Double = 2.0,
  kd_vel~ : Double = 2.5,
  mass_kg~ : Double = 1.5,
  max_accel~ : Double = 12.0,
  cutoff_hz~ : Double = 10.0,
) -> IndiAccelController {
  {
    kp_pos,
    kd_vel,
    mass_kg,
    max_accel,
    v_prev: [0.0, 0.0, 0.0],
    a_flt: [
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
    ],
    f_flt: [
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
      Butter2::new(cutoff_hz~),
    ],
    f_prev: [0.0, 0.0, 0.0],
  }
}

///|
/// Implements `@spec.Controller`: state `[px, py, pz, vx, vy, vz]`,
/// target `[px_ref, py_ref, pz_ref]`, returns world force `[fx, fy, fz]`.
pub impl @spec.Controller for IndiAccelController with fn update(
  self,
  state,
  target,
  dt,
) {
  let safe_dt = if dt > 1.0e-5 { dt } else { 1.0e-5 }
  let max_f = self.mass_kg * self.max_accel
  let out = Array::make(3, 0.0)
  for i in 0..<3 {
    let p = @spec.vget(state, i)
    let v = @spec.vget(state, 3 + i)
    let pref = @spec.vget(target, i)
    let a_raw = (v - self.v_prev[i]) / safe_dt
    self.v_prev[i] = v
    let a_f = self.a_flt[i].step(a_raw, safe_dt)
    let f_f = self.f_flt[i].step(self.f_prev[i], safe_dt)
    let nu = self.kp_pos * (pref - p) - self.kd_vel * v
    let f_cmd = clamp_att(f_f + self.mass_kg * (nu - a_f), -max_f, max_f)
    self.f_prev[i] = f_cmd
    out[i] = f_cmd
  }
  @spec.vof(out)
}

///|
pub impl @spec.Controller for IndiAccelController with fn reset(self) {
  for i in 0..<3 {
    self.v_prev[i] = 0.0
    self.f_prev[i] = 0.0
    self.a_flt[i].reset()
    self.f_flt[i].reset()
  }
}
