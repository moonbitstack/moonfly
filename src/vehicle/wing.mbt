// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Full 13-state quaternion 6-DoF fixed-wing (with aerodynamic stability /
// control derivatives and Newton trim solver), tilt/hybrid VTOL transition
// corridor dynamics, and pitch-coupled flapping-wing model.

///|
fn norm_canon_quat(arr : Array[Double], idx : Int32) -> Unit {
  let w = arr[idx]
  let x = arr[idx + 1]
  let y = arr[idx + 2]
  let z = arr[idx + 3]
  let n = (w * w + x * x + y * y + z * z).sqrt()
  if n > 1.0e-12 {
    let s = if w < 0.0 { -1.0 } else { 1.0 }
    arr[idx] = s * w / n
    arr[idx + 1] = s * x / n
    arr[idx + 2] = s * y / n
    arr[idx + 3] = s * z / n
  }
}

///|
fn rot_body_to_world(
  qw : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  bx : Double,
  by : Double,
  bz : Double,
) -> (Double, Double, Double) {
  let r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
  let r01 = 2.0 * (qx * qy - qw * qz)
  let r02 = 2.0 * (qx * qz + qw * qy)
  let r10 = 2.0 * (qx * qy + qw * qz)
  let r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
  let r12 = 2.0 * (qy * qz - qw * qx)
  let r20 = 2.0 * (qx * qz - qw * qy)
  let r21 = 2.0 * (qy * qz + qw * qx)
  let r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
  (
    r00 * bx + r01 * by + r02 * bz,
    r10 * bx + r11 * by + r12 * bz,
    r20 * bx + r21 * by + r22 * bz,
  )
}

///|
fn rot_world_to_body(
  qw : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  wx : Double,
  wy : Double,
  wz : Double,
) -> (Double, Double, Double) {
  rot_body_to_world(qw, -qx, -qy, -qz, wx, wy, wz)
}

///|
/// Trim equilibrium solution for straight-and-level flight.
#derive(Eq, @debug.Debug)
pub(all) struct TrimSolution {
  alpha_rad : Double
  throttle : Double
  elevator_rad : Double
  residual : Double
}

///|
/// 6-DoF fixed-wing aircraft parameters with inertia tensor and stability /
/// control derivatives (ENU world frame, FLU body frame).
#derive(Eq, @debug.Debug)
pub(all) struct FixedWing6DoF {
  mass_kg : Double
  wing_area_m2 : Double
  span_m : Double
  chord_m : Double
  gravity : Double
  max_thrust_n : Double
  ixx : Double
  iyy : Double
  izz : Double
  polar : @aero.AeroPolar
  cy_beta : Double
  cl_beta : Double
  cl_p : Double
  cl_da : Double
  cm0 : Double
  cm_alpha : Double
  cm_q : Double
  cm_de : Double
  cn_beta : Double
  cn_r : Double
  cn_dr : Double
}

///|
/// Builds a light 6-DoF fixed-wing aircraft model.
pub fn FixedWing6DoF::new(
  mass_kg~ : Double = 12.0,
  wing_area_m2~ : Double = 0.8,
  span_m~ : Double = 2.4,
  chord_m~ : Double = 0.35,
  gravity~ : Double = 9.80665,
  max_thrust_n~ : Double = 60.0,
  ixx~ : Double = 1.2,
  iyy~ : Double = 1.8,
  izz~ : Double = 2.6,
  polar? : @aero.AeroPolar,
) -> FixedWing6DoF {
  let p = match polar {
    Some(v) => v
    None => @aero.AeroPolar::new()
  }
  {
    mass_kg,
    wing_area_m2,
    span_m,
    chord_m,
    gravity,
    max_thrust_n,
    ixx,
    iyy,
    izz,
    polar: p,
    cy_beta: -0.35,
    cl_beta: -0.1,
    cl_p: -0.45,
    cl_da: 0.18,
    cm0: 0.02,
    cm_alpha: -0.85,
    cm_q: -8.0,
    cm_de: -1.1,
    cn_beta: 0.15,
    cn_r: -0.2,
    cn_dr: -0.1,
  }
}

///|
/// Solves straight-and-level trim `(alpha_rad, throttle, elevator_rad)` at
/// airspeed `v_m_s` and altitude `alt_m`.
pub fn FixedWing6DoF::solve_trim(
  self : FixedWing6DoF,
  v_m_s : Double,
  alt_m~ : Double = 100.0,
) -> TrimSolution {
  let atm = @aero.isa(alt_m)
  let q_bar = 0.5 * atm.density_kg_m3 * v_m_s * v_m_s * self.wing_area_m2
  let weight = self.mass_kg * self.gravity
  let mut alpha = 0.05
  let mut thr = 0.3
  for _ in 0..<25 {
    let cl = self.polar.cl0 + self.polar.cl_alpha * alpha
    let cd = self.polar.cd0 + self.polar.k_induced * cl * cl
    let lift = q_bar * cl
    let drag = q_bar * cd
    let f1 = lift + thr * self.max_thrust_n * @math.sin(alpha) - weight
    let f2 = thr * self.max_thrust_n * @math.cos(alpha) - drag
    let df1_da = q_bar * self.polar.cl_alpha +
      thr * self.max_thrust_n * @math.cos(alpha)
    let df1_dt = self.max_thrust_n * @math.sin(alpha)
    let dcd_da = 2.0 * self.polar.k_induced * cl * self.polar.cl_alpha
    let df2_da = -thr * self.max_thrust_n * @math.sin(alpha) - q_bar * dcd_da
    let df2_dt = self.max_thrust_n * @math.cos(alpha)
    let det = df1_da * df2_dt - df1_dt * df2_da
    if det.abs() < 1.0e-12 {
      break
    }
    let da = (-f1 * df2_dt + df1_dt * f2) / det
    let dt = (-df1_da * f2 + f1 * df2_da) / det
    alpha = alpha + da
    thr = thr + dt
    if da.abs() < 1.0e-12 && dt.abs() < 1.0e-12 {
      break
    }
  }
  let elev = -(self.cm0 + self.cm_alpha * alpha) / self.cm_de
  let cl = self.polar.cl0 + self.polar.cl_alpha * alpha
  let cd = self.polar.cd0 + self.polar.k_induced * cl * cl
  let r1 = q_bar * cl + thr * self.max_thrust_n * @math.sin(alpha) - weight
  let r2 = thr * self.max_thrust_n * @math.cos(alpha) - q_bar * cd
  let r3 = self.cm0 + self.cm_alpha * alpha + self.cm_de * elev
  let res = (r1 * r1 + r2 * r2 + r3 * r3).sqrt()
  { alpha_rad: alpha, throttle: thr, elevator_rad: elev, residual: res, }
}

///|
/// Computes the 13-element 6-DoF derivative for
/// `state = [px, py, pz, vx, vy, vz, qw, qx, qy, qz, p, q, r]` and
/// `control = [throttle, aileron_rad, elevator_rad, rudder_rad]`.
pub fn FixedWing6DoF::deriv_6dof(
  self : FixedWing6DoF,
  x : @moonvec.NDArray,
  u : @moonvec.NDArray,
) -> @moonvec.NDArray {
  let pz = @spec.vget(x, 2)
  let vx = @spec.vget(x, 3)
  let vy = @spec.vget(x, 4)
  let vz = @spec.vget(x, 5)
  let qw = @spec.vget(x, 6)
  let qx = @spec.vget(x, 7)
  let qy = @spec.vget(x, 8)
  let qz = @spec.vget(x, 9)
  let p = @spec.vget(x, 10)
  let q = @spec.vget(x, 11)
  let r = @spec.vget(x, 12)
  let thr = @spec.vget(u, 0)
  let da = if @spec.vlen(u) > 1 { @spec.vget(u, 1) } else { 0.0 }
  let de = if @spec.vlen(u) > 2 { @spec.vget(u, 2) } else { 0.0 }
  let dr = if @spec.vlen(u) > 3 { @spec.vget(u, 3) } else { 0.0 }
  let (bu, bv, bw) = rot_world_to_body(qw, qx, qy, qz, vx, vy, vz)
  let v2 = bu * bu + bv * bv + bw * bw
  let v = if v2 > 0.25 { v2.sqrt() } else { 0.5 }
  let alpha = @math.atan2(-bw, bu)
  let sin_b = bv / v
  let beta = @math.asin(
    if sin_b > 1.0 {
      1.0
    } else if sin_b < -1.0 {
      -1.0
    } else {
      sin_b
    },
  )
  let atm = @aero.isa(pz)
  let q_dyn = 0.5 * atm.density_kg_m3 * v * v
  let q_s = q_dyn * self.wing_area_m2
  let (lift, drag) = self.polar.forces_viterna(
    alpha,
    v,
    atm.density_kg_m3,
    self.wing_area_m2,
  )
  let ca = @math.cos(alpha)
  let sa = @math.sin(alpha)
  let fx_b = thr * self.max_thrust_n + lift * sa - drag * ca
  let fy_b = q_s * self.cy_beta * beta
  let fz_b = lift * ca + drag * sa
  let (fx_w, fy_w, fz_w) = rot_body_to_world(qw, qx, qy, qz, fx_b, fy_b, fz_b)
  let ax = fx_w / self.mass_kg
  let ay = fy_w / self.mass_kg
  let az = fz_w / self.mass_kg - self.gravity
  let phat = p * self.span_m / (2.0 * v)
  let qhat = q * self.chord_m / (2.0 * v)
  let rhat = r * self.span_m / (2.0 * v)
  let mx = q_s *
    self.span_m *
    (self.cl_beta * beta + self.cl_p * phat + self.cl_da * da)
  let my = q_s *
    self.chord_m *
    (self.cm0 + self.cm_alpha * alpha + self.cm_q * qhat + self.cm_de * de)
  let mz = q_s *
    self.span_m *
    (self.cn_beta * beta + self.cn_r * rhat + self.cn_dr * dr)
  let dqw = 0.5 * (-qx * p - qy * q - qz * r)
  let dqx = 0.5 * (qw * p + qy * r - qz * q)
  let dqy = 0.5 * (qw * q - qx * r + qz * p)
  let dqz = 0.5 * (qw * r + qx * q - qy * p)
  let dp = (mx - (self.izz - self.iyy) * q * r) / self.ixx
  let dq = (my - (self.ixx - self.izz) * r * p) / self.iyy
  let dr_dot = (mz - (self.iyy - self.ixx) * p * q) / self.izz
  @spec.vof([vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, dp, dq, dr_dot])
}

///|
/// True 13-state quaternion 6-DoF dynamics.
pub fn FixedWing6DoF::dynamics_6dof(self : FixedWing6DoF) -> @spec.Dynamics {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    self.deriv_6dof(x, u)
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4)
}

///|
/// Advances the 13-state 6-DoF fixed-wing state by `dt` seconds with canonical
/// quaternion re-normalization.
pub fn FixedWing6DoF::step_6dof(
  self : FixedWing6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  let next = self.dynamics_6dof().step(state, control, dt)
  let arr = @spec.vto_array(next)
  norm_canon_quat(arr, 6)
  @spec.vof(arr)
}

///|
/// Fixed-wing longitudinal dynamics for legacy 4-state `[x_m, z_m, v_m_s, gamma_rad]`.
pub fn FixedWing6DoF::dynamics(self : FixedWing6DoF) -> @spec.Dynamics {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let z = @spec.vget(x, 1)
    let v = if @spec.vget(x, 2) > 0.5 { @spec.vget(x, 2) } else { 0.5 }
    let gamma = @spec.vget(x, 3)
    let thr = @spec.vget(u, 0)
    let alpha = @spec.vget(u, 1)
    let atm = @aero.isa(z)
    let (lift, drag) = self.polar.forces_viterna(
      alpha,
      v,
      atm.density_kg_m3,
      self.wing_area_m2,
    )
    let thrust = thr * self.max_thrust_n
    let dx = v * @math.cos(gamma)
    let dz = v * @math.sin(gamma)
    let dv = (thrust * @math.cos(alpha) - drag) / self.mass_kg -
      self.gravity * @math.sin(gamma)
    let dgamma = (lift + thrust * @math.sin(alpha)) / (self.mass_kg * v) -
      self.gravity * @math.cos(gamma) / v
    @spec.vof([dx, dz, dv, dgamma])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray {
    @spec.vof([@spec.vget(x, 0), @spec.vget(x, 1), @spec.vget(x, 2)])
  }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4)
}

///|
pub impl @spec.Model for FixedWing6DoF with fn step(self, state, control, dt) {
  if @spec.vlen(state) >= 13 {
    self.step_6dof(state, control, dt)
  } else {
    self.dynamics().step(state, control, dt)
  }
}

///|
pub impl @spec.Model for FixedWing6DoF with fn observe(self, state) {
  if @spec.vlen(state) >= 13 {
    state
  } else {
    self.dynamics().observe(state)
  }
}
