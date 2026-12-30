// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Multi-stage variable-mass rocket dynamics supporting both 14-state true 3D
// quaternion 6-DoF (time-varying CG/inertia, CP-CG weathercock stability,
// dual-axis TVC gimbal, Earth-rotation Coriolis) and legacy 3-state vertical
// sounding-rocket mode.

///|
/// Multi-stage variable-mass rocket parameters.
#derive(Eq, @debug.Debug)
pub(all) struct Rocket6DoF {
  dry_mass_kg : Double
  prop_mass_kg : Double
  isp_s : Double
  cd : Double
  area_m2 : Double
  gravity : Double
  stage1_drop_kg : Double
  ixx_dry : Double
  iyy_dry : Double
  izz_dry : Double
  ixx_wet : Double
  iyy_wet : Double
  izz_wet : Double
  cg_dry_m : Double
  cg_wet_m : Double
  cp_m : Double
  nozzle_arm_m : Double
  earth_omega_rad_s : Double
  cn_alpha : Double
}

///|
/// Build a rocket model. Defaults are 10 kg dry, 5 kg propellant, 220 s
/// specific impulse, drag coefficient 0.45, 0.02 m^2 reference area.
pub fn Rocket6DoF::new(
  dry_mass_kg~ : Double = 10.0,
  prop_mass_kg~ : Double = 5.0,
  isp_s~ : Double = 220.0,
  cd~ : Double = 0.45,
  area_m2~ : Double = 0.02,
  gravity~ : Double = 9.80665,
  stage1_drop_kg~ : Double = 0.0,
  ixx_dry~ : Double = 0.8,
  iyy_dry~ : Double = 0.8,
  izz_dry~ : Double = 0.08,
  ixx_wet~ : Double = 1.6,
  iyy_wet~ : Double = 1.6,
  izz_wet~ : Double = 0.14,
  cg_dry_m~ : Double = 0.9,
  cg_wet_m~ : Double = 0.75,
  cp_m~ : Double = 0.55,
  nozzle_arm_m~ : Double = 0.7,
  earth_omega_rad_s~ : Double = 7.292115e-5,
  cn_alpha~ : Double = 8.0,
) -> Rocket6DoF {
  {
    dry_mass_kg,
    prop_mass_kg,
    isp_s,
    cd,
    area_m2,
    gravity,
    stage1_drop_kg,
    ixx_dry,
    iyy_dry,
    izz_dry,
    ixx_wet,
    iyy_wet,
    izz_wet,
    cg_dry_m,
    cg_wet_m,
    cp_m,
    nozzle_arm_m,
    earth_omega_rad_s,
    cn_alpha,
  }
}

///|
/// Linearly interpolated inertia tensor diagonal `(ixx, iyy, izz)` for mass `mass_kg`.
pub fn Rocket6DoF::inertia_at(
  self : Rocket6DoF,
  mass_kg : Double,
) -> (Double, Double, Double) {
  let frac = if self.prop_mass_kg > 1.0e-9 {
    let raw = (mass_kg - self.dry_mass_kg) / self.prop_mass_kg
    if raw < 0.0 {
      0.0
    } else if raw > 1.0 {
      1.0
    } else {
      raw
    }
  } else {
    0.0
  }
  (
    self.ixx_dry + frac * (self.ixx_wet - self.ixx_dry),
    self.iyy_dry + frac * (self.iyy_wet - self.iyy_dry),
    self.izz_dry + frac * (self.izz_wet - self.izz_dry),
  )
}

///|
/// Interpolated center of gravity position from aft nozzle plane in metres.
pub fn Rocket6DoF::cg_at(self : Rocket6DoF, mass_kg : Double) -> Double {
  let frac = if self.prop_mass_kg > 1.0e-9 {
    let raw = (mass_kg - self.dry_mass_kg) / self.prop_mass_kg
    if raw < 0.0 {
      0.0
    } else if raw > 1.0 {
      1.0
    } else {
      raw
    }
  } else {
    0.0
  }
  self.cg_dry_m + frac * (self.cg_wet_m - self.cg_dry_m)
}

///|
/// Static stability margin `cg - cp` in metres (positive = statically stable).
pub fn Rocket6DoF::static_margin_m(
  self : Rocket6DoF,
  mass_kg : Double,
) -> Double {
  self.cg_at(mass_kg) - self.cp_m
}

///|
/// Ideal Tsiolkovsky vacuum velocity increment `delta_v = isp * g0 * ln(m0 / mf)`.
pub fn Rocket6DoF::tsiolkovsky_dv(self : Rocket6DoF) -> Double {
  let g0 = 9.80665
  let m0 = self.dry_mass_kg + self.prop_mass_kg + self.stage1_drop_kg
  let mf = self.dry_mass_kg + self.stage1_drop_kg
  if mf <= 0.0 || m0 <= mf {
    0.0
  } else {
    self.isp_s * g0 * @math.ln(m0 / mf)
  }
}

///|
/// True 14-state quaternion 6-DoF dynamics (ENU world frame, body +Z nose up).
/// State: `[px, py, pz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz, mass_kg]`.
/// Control: `[thrust_n, tvc_x_rad, tvc_y_rad]`.
/// Optional wind `(wx_w, wy_w, wz_w)` and latitude `lat_rad` enable weathercock
/// torque and Earth-rotation Coriolis acceleration.
pub fn Rocket6DoF::step_6dof(
  self : Rocket6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
  wind~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  lat_rad~ : Double = 0.0,
) -> @moonvec.NDArray {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let pz = @spec.vget(x, 2)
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
    let mass = @spec.vget(x, 13)
    let has_prop = mass > self.dry_mass_kg
    let thrust = if has_prop { @spec.vget(u, 0) } else { 0.0 }
    let tvc_x = if @spec.vlen(u) > 1 { @spec.vget(u, 1) } else { 0.0 }
    let tvc_y = if @spec.vlen(u) > 2 { @spec.vget(u, 2) } else { 0.0 }
    // Thrust vector in body frame (+Z nose up)
    let ftx = thrust * @math.sin(tvc_y)
    let fty = -thrust * @math.sin(tvc_x)
    let ftz = thrust * @math.cos(tvc_x) * @math.cos(tvc_y)
    // Air-relative velocity transformed into body frame
    let rvx = vx - wind.0
    let rvy = vy - wind.1
    let rvz = vz - wind.2
    let (vbx, vby, vbz) = rot_world_to_body(qw, qx, qy, qz, rvx, rvy, rvz)
    let v2 = vbx * vbx + vby * vby + vbz * vbz
    let v_rel = v2.sqrt()
    let atm = @aero.isa(pz)
    let q_bar = 0.5 * atm.density_kg_m3 * v2
    // Axial drag opposing relative airspeed + normal weathercock restoring force
    let (fdx, fdy, fdz) = if v_rel > 1.0e-6 {
      let drag_mag = q_bar * self.cd * self.area_m2
      (
        -drag_mag * vbx / v_rel,
        -drag_mag * vby / v_rel,
        -drag_mag * vbz / v_rel,
      )
    } else {
      (0.0, 0.0, 0.0)
    }
    let eff_mass = if mass > 1.0e-6 { mass } else { 1.0e-6 }
    let (fx_w, fy_w, fz_w) = rot_body_to_world(
      qw,
      qx,
      qy,
      qz,
      ftx + fdx,
      fty + fdy,
      ftz + fdz,
    )
    // Earth-rotation Coriolis acceleration: -2 * (omega_E x v) in ENU
    let we_y = self.earth_omega_rad_s * @math.cos(lat_rad)
    let we_z = self.earth_omega_rad_s * @math.sin(lat_rad)
    let cor_x = -2.0 * (we_y * vz - we_z * vy)
    let cor_y = -2.0 * (we_z * vx)
    let cor_z = -2.0 * (-we_y * vx)
    let ax = fx_w / eff_mass + cor_x
    let ay = fy_w / eff_mass + cor_y
    let az = fz_w / eff_mass - self.gravity + cor_z
    // Moments: TVC gimbal + CP-CG static weathercock stability + aero damping
    let margin = self.static_margin_m(mass)
    let (na_x, na_y) = if v_rel > 0.5 {
      let n_scale = q_bar * self.area_m2 * self.cn_alpha / v_rel
      (-n_scale * vby * margin, n_scale * vbx * margin)
    } else {
      (0.0, 0.0)
    }
    let mx = fty * -self.nozzle_arm_m + na_x - 0.1 * wx
    let my = -ftx * -self.nozzle_arm_m + na_y - 0.1 * wy
    let mz = -0.02 * wz
    let (ixx, iyy, izz) = self.inertia_at(mass)
    let dqw = 0.5 * (-qx * wx - qy * wy - qz * wz)
    let dqx = 0.5 * (qw * wx + qy * wz - qz * wy)
    let dqy = 0.5 * (qw * wy - qx * wz + qz * wx)
    let dqz = 0.5 * (qw * wz + qx * wy - qy * wx)
    let dwx = (mx - (izz - iyy) * wy * wz) / ixx
    let dwy = (my - (ixx - izz) * wz * wx) / iyy
    let dwz = (mz - (iyy - ixx) * wx * wy) / izz
    let g0 = 9.80665
    let dm = if has_prop && thrust > 0.0 {
      -thrust / (self.isp_s * g0)
    } else {
      0.0
    }
    @spec.vof([vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, dwx, dwy, dwz, dm])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  let next = @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
  let arr = @spec.vto_array(next)
  norm_canon_quat(arr, 6)
  @spec.vof(arr)
}

///|
/// Vertical sounding-rocket dynamics (legacy 3-state `[alt_m, vel_z, mass_kg]`).
pub fn Rocket6DoF::dynamics(self : Rocket6DoF) -> @spec.Dynamics {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let alt = @spec.vget(x, 0)
    let vz = @spec.vget(x, 1)
    let mass = @spec.vget(x, 2)
    let has_prop = mass > self.dry_mass_kg
    let thrust = if has_prop { @spec.vget(u, 0) } else { 0.0 }
    let atm = @aero.isa(alt)
    let drag = 0.5 * atm.density_kg_m3 * vz * vz.abs() * self.cd * self.area_m2
    let eff_mass = if mass > 1.0e-6 { mass } else { 1.0e-6 }
    let az = (thrust - drag) / eff_mass - self.gravity
    let g0 = 9.80665
    let dm = if has_prop && thrust > 0.0 {
      -thrust / (self.isp_s * g0)
    } else {
      0.0
    }
    @spec.vof([vz, az, dm])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray {
    @spec.vof([@spec.vget(x, 0), @spec.vget(x, 1)])
  }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4)
}

///|
/// Separates spent booster dry mass once propellant reaches burnout threshold.
pub fn Rocket6DoF::separate_stage(
  self : Rocket6DoF,
  state : @moonvec.NDArray,
) -> @moonvec.NDArray {
  let mass_idx = if @spec.vlen(state) >= 14 { 13 } else { 2 }
  let mass = @spec.vget(state, mass_idx)
  if self.stage1_drop_kg > 0.0 && mass <= self.dry_mass_kg + self.stage1_drop_kg {
    let next = @spec.vto_array(state)
    let reduced = mass - self.stage1_drop_kg
    next[mass_idx] = if reduced > self.dry_mass_kg {
      reduced
    } else {
      self.dry_mass_kg
    }
    @spec.vof(next)
  } else {
    state
  }
}

///|
pub impl @spec.Model for Rocket6DoF with fn step(self, state, control, dt) {
  if @spec.vlen(state) >= 14 {
    self.step_6dof(state, control, dt)
  } else {
    self.dynamics().step(state, control, dt)
  }
}

///|
pub impl @spec.Model for Rocket6DoF with fn observe(self, state) {
  if @spec.vlen(state) >= 14 {
    state
  } else {
    self.dynamics().observe(state)
  }
}
