// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Fixed-wing, hybrid VTOL transition, and flapping-wing vehicle models
// implementing `@spec.Model`.

///|
/// Longitudinal/lateral fixed-wing point-mass + attitude-rate parameters.
#derive(Eq, @debug.Debug)
pub(all) struct FixedWing6DoF {
  mass_kg : Double
  wing_area_m2 : Double
  gravity : Double
  max_thrust_n : Double
  polar : @aero.AeroPolar
}

///|
/// Builds a light fixed-wing aircraft model.
pub fn FixedWing6DoF::new(
  mass_kg~ : Double = 12.0,
  wing_area_m2~ : Double = 0.8,
  gravity~ : Double = 9.80665,
  max_thrust_n~ : Double = 60.0,
  polar? : @aero.AeroPolar,
) -> FixedWing6DoF {
  let p = match polar {
    Some(v) => v
    None => @aero.AeroPolar::new()
  }
  { mass_kg, wing_area_m2, gravity, max_thrust_n, polar: p, }
}

///|
/// Fixed-wing dynamics using Viterna post-stall aerodynamics.
/// State: `[x_m, z_m, v_m_s, gamma_rad]`; control: `[throttle, alpha_rad]`.
pub fn FixedWing6DoF::dynamics(self : FixedWing6DoF) -> @spec.Dynamics {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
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
  self.dynamics().step(state, control, dt)
}

///|
pub impl @spec.Model for FixedWing6DoF with fn observe(self, state) {
  self.dynamics().observe(state)
}

///|
/// Hybrid VTOL blending hover rotor thrust with forward wing lift across a
/// continuous transition corridor `[v_hover, v_cruise]`.
#derive(Eq, @debug.Debug)
pub(all) struct Vtol6DoF {
  wing : FixedWing6DoF
  max_hover_n : Double
  v_hover : Double
  v_cruise : Double
}

///|
/// Builds a `Vtol6DoF` with default transition corridor `8..18 m/s`.
pub fn Vtol6DoF::new(
  wing? : FixedWing6DoF,
  max_hover_n~ : Double = 180.0,
  v_hover~ : Double = 8.0,
  v_cruise~ : Double = 18.0,
) -> Vtol6DoF {
  let w = match wing {
    Some(v) => v
    None => FixedWing6DoF::new()
  }
  { wing: w, max_hover_n, v_hover, v_cruise, }
}

///|
/// Smooth transition blend weight in `[0, 1]` (`0` = hover, `1` = wing-borne cruise).
pub fn Vtol6DoF::blend(self : Vtol6DoF, airspeed : Double) -> Double {
  if airspeed <= self.v_hover {
    0.0
  } else if airspeed >= self.v_cruise {
    1.0
  } else {
    (airspeed - self.v_hover) / (self.v_cruise - self.v_hover)
  }
}

///|
/// VTOL dynamics. State: `[x_m, z_m, vx, vz]`; control: `[hover_thr, fwd_thr, alpha_rad]`.
pub impl @spec.Model for Vtol6DoF with fn step(self, state, control, dt) {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
    let z = @spec.vget(x, 1)
    let vx = @spec.vget(x, 2)
    let vz = @spec.vget(x, 3)
    let v = (vx * vx + vz * vz).sqrt()
    let b = self.blend(v)
    let atm = @aero.isa(z)
    let (lift, drag) = self.wing.polar.forces_viterna(
      @spec.vget(u, 2),
      v,
      atm.density_kg_m3,
      self.wing.wing_area_m2,
    )
    let f_hover = (1.0 - b) * @spec.vget(u, 0) * self.max_hover_n
    let f_fwd = @spec.vget(u, 1) * self.wing.max_thrust_n
    let ax = (f_fwd - drag * b) / self.wing.mass_kg
    let az = (f_hover + lift * b) / self.wing.mass_kg - self.wing.gravity
    @spec.vof([vx, vz, ax, az])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
}

///|
pub impl @spec.Model for Vtol6DoF with fn observe(_self, state) {
  state
}

///|
/// Quasi-steady flapping-wing micro air vehicle model generating periodic
/// sinusoidal lift and net forward thrust over stroke frequency `freq_hz`.
#derive(Eq, @debug.Debug)
pub(all) struct Flapping6DoF {
  mass_kg : Double
  freq_hz : Double
  lift_amp_n : Double
  thrust_amp_n : Double
  gravity : Double
}

///|
/// Builds a `Flapping6DoF` micro air vehicle model.
pub fn Flapping6DoF::new(
  mass_kg~ : Double = 0.08,
  freq_hz~ : Double = 12.0,
  lift_amp_n~ : Double = 0.9,
  thrust_amp_n~ : Double = 0.25,
  gravity~ : Double = 9.80665,
) -> Flapping6DoF {
  { mass_kg, freq_hz, lift_amp_n, thrust_amp_n, gravity, }
}

///|
/// Flapping-wing step. State: `[x, z, vx, vz, phase_rad]`; control: `[amp_scale]`.
pub impl @spec.Model for Flapping6DoF with fn step(self, state, control, dt) {
  let f = fn(
    x : @moonvec.NDArray,
    u : @moonvec.NDArray,
    _t : Double,
  ) -> @moonvec.NDArray {
    let vx = @spec.vget(x, 2)
    let vz = @spec.vget(x, 3)
    let phase = @spec.vget(x, 4)
    let s = @spec.vget(u, 0)
    let lift = s * self.lift_amp_n * (1.0 + 0.3 * @math.sin(phase))
    let thrust = s * self.thrust_amp_n * (0.5 + 0.5 * @math.cos(2.0 * phase))
    let dphase = 6.283185307179586 * self.freq_hz
    @spec.vof([
      vx,
      vz,
      thrust / self.mass_kg,
      lift / self.mass_kg - self.gravity,
      dphase,
    ])
  }
  let h = fn(x : @moonvec.NDArray) -> @moonvec.NDArray { x }
  @spec.Dynamics::new(f~, h~, integrator=@spec.Integrator::Rk4).step(
    state, control, dt,
  )
}

///|
pub impl @spec.Model for Flapping6DoF with fn observe(_self, state) {
  state
}
