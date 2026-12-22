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
