// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Archimedes buoyancy, metacentric restoring wrench, and Fossen added-mass /
// linear-quadratic hydrodynamic damping model for AUV/USV craft.

///|
/// Hydrodynamic coefficients for a 6-DoF marine craft (Fossen convention).
#derive(Eq, @debug.Debug)
pub(all) struct HydroModel {
  water_rho_kg_m3 : Double
  displaced_vol_m3 : Double
  gravity : Double
  bg_z_m : Double
  added_mass : Array[Double]
  lin_damp : Array[Double]
  quad_damp : Array[Double]
}

///|
/// Constructs a neutrally buoyant AUV `HydroModel` with sensible diagonal
/// added mass and damping coefficients.
pub fn HydroModel::new(
  water_rho_kg_m3~ : Double = 1025.0,
  displaced_vol_m3~ : Double = 0.05,
  gravity~ : Double = 9.80665,
  bg_z_m~ : Double = 0.03,
  added_mass~ : Array[Double] = [5.0, 20.0, 20.0, 0.5, 2.0, 2.0],
  lin_damp~ : Array[Double] = [8.0, 25.0, 25.0, 2.0, 4.0, 4.0],
  quad_damp~ : Array[Double] = [20.0, 60.0, 60.0, 3.0, 8.0, 8.0],
) -> HydroModel {
  {
    water_rho_kg_m3,
    displaced_vol_m3,
    gravity,
    bg_z_m,
    added_mass,
    lin_damp,
    quad_damp,
  }
}

///|
/// Computes hydrostatic net buoyancy force and metacentric restoring roll/pitch
/// torques `(fz_buoy_n, tau_roll_nm, tau_pitch_nm)` for vehicle mass `mass_kg`,
/// roll angle `phi_rad`, and pitch angle `theta_rad`.
pub fn HydroModel::restoring_wrench(
  self : HydroModel,
  mass_kg : Double,
  phi_rad : Double,
  theta_rad : Double,
) -> (Double, Double, Double) {
  let b = self.water_rho_kg_m3 * self.displaced_vol_m3 * self.gravity
  let w = mass_kg * self.gravity
  let fz = b - w
  let tau_roll = -self.bg_z_m * b * @math.sin(phi_rad) * @math.cos(theta_rad)
  let tau_pitch = -self.bg_z_m * b * @math.sin(theta_rad)
  (fz, tau_roll, tau_pitch)
}

///|
/// Computes Fossen 6-DoF diagonal hydrodynamic damping wrench opposing body
/// velocity `[u, v, w, p, q, r]`.
pub fn HydroModel::damping_wrench(
  self : HydroModel,
  nu : ArrayView[Double],
) -> Array[Double] {
  let out = Array::make(6, 0.0)
  for i in 0..<6 {
    let v = if i < nu.length() { nu[i] } else { 0.0 }
    let d1 = if i < self.lin_damp.length() { self.lin_damp[i] } else { 0.0 }
    let d2 = if i < self.quad_damp.length() { self.quad_damp[i] } else { 0.0 }
    out[i] = -(d1 + d2 * v.abs()) * v
  }
  out
}

///|
/// Returns the Fossen `6 x 6` skew-symmetric added-mass Coriolis/centripetal
/// matrix `C_A(nu)` for body velocity `nu = [u, v, w, p, q, r]`.
pub fn HydroModel::added_mass_coriolis(
  self : HydroModel,
  nu : ArrayView[Double],
) -> Array[Array[Double]] {
  let c : Array[Array[Double]] = []
  for _ in 0..<6 {
    c.push(Array::make(6, 0.0))
  }
  let u = if nu.length() > 0 { nu[0] } else { 0.0 }
  let v = if nu.length() > 1 { nu[1] } else { 0.0 }
  let w = if nu.length() > 2 { nu[2] } else { 0.0 }
  let p = if nu.length() > 3 { nu[3] } else { 0.0 }
  let q = if nu.length() > 4 { nu[4] } else { 0.0 }
  let r = if nu.length() > 5 { nu[5] } else { 0.0 }
  let xu = if self.added_mass.length() > 0 { self.added_mass[0] } else { 0.0 }
  let yv = if self.added_mass.length() > 1 { self.added_mass[1] } else { 0.0 }
  let zw = if self.added_mass.length() > 2 { self.added_mass[2] } else { 0.0 }
  let kp = if self.added_mass.length() > 3 { self.added_mass[3] } else { 0.0 }
  let mq = if self.added_mass.length() > 4 { self.added_mass[4] } else { 0.0 }
  let nr = if self.added_mass.length() > 5 { self.added_mass[5] } else { 0.0 }
  // Upper-right block: -S(A11 * v1)
  let a1 = xu * u
  let a2 = yv * v
  let a3 = zw * w
  c[0][5] = -a2
  c[0][4] = a3
  c[1][5] = a1
  c[1][3] = -a3
  c[2][4] = -a1
  c[2][3] = a2
  // Lower-left block: -S(A11 * v1) (skew-symmetric counterpart)
  c[3][2] = -a2
  c[3][1] = a3
  c[4][2] = a1
  c[4][0] = -a3
  c[5][1] = -a1
  c[5][0] = a2
  // Lower-right block: -S(A22 * v2)
  let b1 = kp * p
  let b2 = mq * q
  let b3 = nr * r
  c[3][5] = -b2
  c[3][4] = b3
  c[4][5] = b1
  c[4][3] = -b3
  c[5][4] = -b1
  c[5][3] = b2
  c
}

///|
/// Computes the opposing Fossen added-mass Coriolis wrench `-C_A(nu) * nu`.
pub fn HydroModel::coriolis_wrench(
  self : HydroModel,
  nu : ArrayView[Double],
) -> Array[Double] {
  let c = self.added_mass_coriolis(nu)
  let out = Array::make(6, 0.0)
  for i in 0..<6 {
    let mut s = 0.0
    for j in 0..<6 {
      let vj = if j < nu.length() { nu[j] } else { 0.0 }
      s = s + c[i][j] * vj
    }
    out[i] = -s
  }
  out
}
