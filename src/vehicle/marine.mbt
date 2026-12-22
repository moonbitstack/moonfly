// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 6-DoF marine craft (AUV/USV) dynamics using Fossen added mass, damping, and
// Archimedes metacentric restoring wrench from `@aero.HydroModel`.

///|
/// Marine AUV/USV dynamics parameters.
#derive(Eq, @debug.Debug)
pub(all) struct Marine6DoF {
  mass_kg : Double
  ixx : Double
  iyy : Double
  izz : Double
  hydro : @aero.HydroModel
}

///|
/// Builds a neutrally buoyant `Marine6DoF` underwater vehicle.
pub fn Marine6DoF::new(
  mass_kg~ : Double = 51.25,
  ixx~ : Double = 2.0,
  iyy~ : Double = 8.0,
  izz~ : Double = 8.0,
  hydro? : @aero.HydroModel,
) -> Marine6DoF {
  let h = match hydro {
    Some(v) => v
    None => @aero.HydroModel::new()
  }
  { mass_kg, ixx, iyy, izz, hydro: h, }
}

///|
/// State: `[x, y, z, phi, theta, psi, u, v, w, p, q, r]` (12);
/// control: `[fx, fy, fz, tx, ty, tz]` (6).
pub impl @spec.Model for Marine6DoF with fn step(self, state, control, dt) {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
    let phi = @spec.vget(x, 3)
    let theta = @spec.vget(x, 4)
    let psi = @spec.vget(x, 5)
    let bu = @spec.vget(x, 6)
    let bv = @spec.vget(x, 7)
    let bw = @spec.vget(x, 8)
    let bp = @spec.vget(x, 9)
    let bq = @spec.vget(x, 10)
    let br = @spec.vget(x, 11)
    let damp = self.hydro.damping_wrench([bu, bv, bw, bp, bq, br][:])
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
    let du = (@spec.vget(u, 0) + damp[0]) /
      (self.mass_kg + self.hydro.added_mass[0])
    let dv = (@spec.vget(u, 1) + damp[1]) /
      (self.mass_kg + self.hydro.added_mass[1])
    let dw = (@spec.vget(u, 2) + damp[2] + fz_b) /
      (self.mass_kg + self.hydro.added_mass[2])
    let dp = (@spec.vget(u, 3) + damp[3] + tau_r) /
      (self.ixx + self.hydro.added_mass[3])
    let dq = (@spec.vget(u, 4) + damp[4] + tau_p) /
      (self.iyy + self.hydro.added_mass[4])
    let dr = (@spec.vget(u, 5) + damp[5]) /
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
