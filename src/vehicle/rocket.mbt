// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Multi-stage variable-mass vertical sounding rocket dynamics with ISA drag,
// stage separation, and Tsiolkovsky propellant burn.

///|
/// Vertical sounding-rocket parameters including optional upper-stage mass.
#derive(Eq, @debug.Debug)
pub(all) struct Rocket6DoF {
  dry_mass_kg : Double
  prop_mass_kg : Double
  isp_s : Double
  cd : Double
  area_m2 : Double
  gravity : Double
  stage1_drop_kg : Double
}

///|
/// Build a vertical rocket. Defaults are 10 kg dry, 5 kg propellant, 220 s
/// specific impulse, drag coefficient 0.45, 0.02 m^2 reference area.
pub fn Rocket6DoF::new(
  dry_mass_kg~ : Double = 10.0,
  prop_mass_kg~ : Double = 5.0,
  isp_s~ : Double = 220.0,
  cd~ : Double = 0.45,
  area_m2~ : Double = 0.02,
  gravity~ : Double = 9.80665,
  stage1_drop_kg~ : Double = 0.0,
) -> Rocket6DoF {
  { dry_mass_kg, prop_mass_kg, isp_s, cd, area_m2, gravity, stage1_drop_kg, }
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
/// Vertical sounding-rocket dynamics with 7-layer 1976 ISA drag and
/// Tsiolkovsky propellant burn. State: `[alt_m, vel_z, mass_kg]`; control:
/// `[thrust_n]`.
pub fn Rocket6DoF::dynamics(self : Rocket6DoF) -> @spec.Dynamics {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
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
  let mass = @spec.vget(state, 2)
  if self.stage1_drop_kg > 0.0 && mass <= self.dry_mass_kg + self.stage1_drop_kg {
    let next = @spec.vto_array(state)
    let reduced = mass - self.stage1_drop_kg
    next[2] = if reduced > self.dry_mass_kg {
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
  self.dynamics().step(state, control, dt)
}

///|
pub impl @spec.Model for Rocket6DoF with fn observe(self, state) {
  self.dynamics().observe(state)
}
