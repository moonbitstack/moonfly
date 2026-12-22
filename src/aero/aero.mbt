// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Full 7-layer 1976 US Standard Atmosphere (0-86 km), WGS-84 gravity,
// aerodynamic polar with Viterna post-stall extrapolation, rotor model, and
// `@moonvec/interp.RegularGrid` 3D coefficient lookup table.

///|
/// Atmosphere state at one altitude: temperature, pressure, density and the
/// local speed of sound.
#derive(Eq, @debug.Debug)
pub(all) struct IsaState {
  temperature_k : Double
  pressure_pa : Double
  density_kg_m3 : Double
  speed_of_sound_m_s : Double
}

///|
let isa_base_h : Array[Double] = [
  0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0,
]

///|
let isa_lapse : Array[Double] = [
  -0.0065, 0.0, 0.001, 0.0028, 0.0, -0.0028, -0.002,
]

///|
let isa_base_t : Array[Double] = [
  288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65,
]

///|
/// International Standard Atmosphere (US 1976) covering all 7 geopotential
/// layers from sea level to 86 km. Altitudes below 0 clamp to 0; above 86 km
/// clamp to 86 km.
pub fn isa(alt_m : Double) -> IsaState {
  let g0 = 9.80665
  let r_air = 287.05287
  let gamma = 1.4
  let h = if alt_m < 0.0 {
    0.0
  } else if alt_m > 86000.0 {
    86000.0
  } else {
    alt_m
  }
  let mut p = 101325.0
  let mut t = isa_base_t[0]
  for i in 0..<7 {
    let h0 = isa_base_h[i]
    let h1 = if i < 6 { isa_base_h[i + 1] } else { 86000.0 }
    if h <= h0 {
      break
    }
    let seg_top = if h < h1 { h } else { h1 }
    let dh = seg_top - h0
    let l = isa_lapse[i]
    let t0 = isa_base_t[i]
    if l.abs() < 1.0e-12 {
      t = t0
      p = p * @math.exp(-g0 * dh / (r_air * t0))
    } else {
      t = t0 + l * dh
      p = p * @math.pow(t / t0, -g0 / (l * r_air))
    }
  }
  let rho = p / (r_air * t)
  let a = (gamma * r_air * t).sqrt()
  {
    temperature_k: t,
    pressure_pa: p,
    density_kg_m3: rho,
    speed_of_sound_m_s: a,
  }
}

///|
/// WGS-84 latitude- and altitude-dependent gravitational acceleration in m/s^2.
pub fn gravity_wgs84(lat_rad : Double, alt_m : Double) -> Double {
  let s = @math.sin(lat_rad)
  let s2 = s * s
  let g_surf = 9.7803253359 *
    (1.0 + 0.00193185265241 * s2) /
    (1.0 - 0.00669437999013 * s2).sqrt()
  let r_earth = 6378137.0
  let h = if alt_m < 0.0 { 0.0 } else { alt_m }
  let ratio = r_earth / (r_earth + h)
  g_surf * ratio * ratio
}

///|
/// Linear lift curve with parabolic induced drag: `cl = cl0 + cl_alpha * alpha`,
/// `cd = cd0 + k_induced * cl^2`.
#derive(Eq, @debug.Debug)
pub(all) struct AeroPolar {
  cl0 : Double
  cl_alpha : Double
  cd0 : Double
  k_induced : Double
}

///|
/// Build a polar. Defaults model a light aircraft wing: zero-lift angle 0.2 rad,
/// lift slope 5.5 per radian, drag 0.025 at zero lift, induced factor 0.045.
pub fn AeroPolar::new(
  cl0~ : Double = 0.2,
  cl_alpha~ : Double = 5.5,
  cd0~ : Double = 0.025,
  k_induced~ : Double = 0.045,
) -> AeroPolar {
  { cl0, cl_alpha, cd0, k_induced, }
}

///|
/// Lift and drag forces for angle of attack `alpha_rad`, airspeed `airspeed`,
/// air density `rho` and reference area `area_m2`.
pub fn AeroPolar::forces(
  self : AeroPolar,
  alpha_rad : Double,
  airspeed : Double,
  rho : Double,
  area_m2 : Double,
) -> (Double, Double) {
  let q_bar = 0.5 * rho * airspeed * airspeed * area_m2
  let cl = self.cl0 + self.cl_alpha * alpha_rad
  let cd = self.cd0 + self.k_induced * cl * cl
  (q_bar * cl, q_bar * cd)
}

///|
/// Post-stall smooth Viterna extrapolation returning `(lift_n, drag_n)` across
/// the full `[-pi/2, pi/2]` angle-of-attack envelope.
pub fn AeroPolar::forces_viterna(
  self : AeroPolar,
  alpha_rad : Double,
  airspeed : Double,
  rho : Double,
  area_m2 : Double,
  alpha_stall~ : Double = 0.26,
  cd_max~ : Double = 1.8,
) -> (Double, Double) {
  let q_bar = 0.5 * rho * airspeed * airspeed * area_m2
  if alpha_rad.abs() <= alpha_stall {
    return self.forces(alpha_rad, airspeed, rho, area_m2)
  }
  let sign = if alpha_rad < 0.0 { -1.0 } else { 1.0 }
  let a = alpha_rad.abs()
  let sin_s = @math.sin(alpha_stall)
  let cos_s = @math.cos(alpha_stall)
  let cl_s = self.cl0 + self.cl_alpha * alpha_stall
  let cd_s = self.cd0 + self.k_induced * cl_s * cl_s
  let a1 = 0.5 * cd_max
  let b1 = cd_max
  let a2 = (cl_s - cd_max * sin_s * cos_s) * sin_s / (cos_s * cos_s)
  let b2 = (cd_s - cd_max * sin_s * sin_s) / cos_s
  let sa = @math.sin(a)
  let ca = @math.cos(a)
  let cl = if sa.abs() > 1.0e-6 {
    sign * (a1 * @math.sin(2.0 * a) + a2 * ca * ca / sa)
  } else {
    0.0
  }
  let cd = b1 * sa * sa + b2 * ca
  let cd_pos = if cd > self.cd0 { cd } else { self.cd0 }
  (q_bar * cl, q_bar * cd_pos)
}

///|
/// 3D aerodynamic coefficient lookup table `(alpha, beta, mach) -> coeff` backed
/// by `@moonvec/interp.RegularGrid`.
pub struct AeroTable {
  grid : @interp.RegularGrid
}

///|
/// Builds a trilinear `AeroTable` from monotonic `(alphas, betas, machs)` axes
/// and row-major flattened coefficient values.
pub fn AeroTable::new(
  alphas : Array[Double],
  betas : Array[Double],
  machs : Array[Double],
  values : Array[Double],
) -> AeroTable raise @moonvec.Refused {
  let grid = @interp.RegularGrid::new(
    [alphas, betas, machs],
    values,
    mode=@interp.Linear,
  )
  { grid, }
}

///|
/// Interpolates the aerodynamic coefficient at `(alpha_rad, beta_rad, mach)`.
pub fn AeroTable::eval(
  self : AeroTable,
  alpha_rad : Double,
  beta_rad : Double,
  mach : Double,
) -> Double {
  self.grid.eval([alpha_rad, beta_rad, mach][:])
}

///|
/// Thrust and torque coefficients of one rotor, measured at standard density.
#derive(Eq, @debug.Debug)
pub(all) struct RotorModel {
  k_thrust : Double
  k_torque : Double
}

///|
/// Build a rotor model. Defaults are a small multirotor motor: thrust
/// coefficient 1.2e-5 and torque coefficient 2.0e-7.
pub fn RotorModel::new(
  k_thrust~ : Double = 1.2e-5,
  k_torque~ : Double = 2.0e-7,
) -> RotorModel {
  { k_thrust, k_torque, }
}

///|
/// Thrust in newtons and aerodynamic torque in newton-metres at angular speed
/// `omega_rad_s` and air density `rho`, scaled by the density ratio to sea level.
pub fn RotorModel::thrust_torque(
  self : RotorModel,
  omega_rad_s : Double,
  rho : Double,
) -> (Double, Double) {
  let rho_ratio = rho / 1.225
  let w2 = omega_rad_s * omega_rad_s
  (self.k_thrust * rho_ratio * w2, self.k_torque * rho_ratio * w2)
}
