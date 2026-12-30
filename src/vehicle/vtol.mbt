// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Hybrid tilt/lift+cruise VTOL transition corridor dynamics and pitch-coupled
// flapping-wing micro air vehicle model.

///|
/// Hybrid tilt/lift+cruise VTOL blending rotor thrust and wing lift across
/// `[v_hover, v_cruise]` with first-order nacelle tilt servo dynamics.
#derive(Eq, @debug.Debug)
pub(all) struct Vtol6DoF {
  wing : FixedWing6DoF
  max_hover_n : Double
  v_hover : Double
  v_cruise : Double
  tilt_tau_s : Double
  cm_transition : Double
}

///|
/// Builds a `Vtol6DoF` with default transition corridor `8..18 m/s`.
pub fn Vtol6DoF::new(
  wing? : FixedWing6DoF,
  max_hover_n~ : Double = 180.0,
  v_hover~ : Double = 8.0,
  v_cruise~ : Double = 18.0,
  tilt_tau_s~ : Double = 0.4,
  cm_transition~ : Double = 0.15,
) -> Vtol6DoF {
  let w = match wing {
    Some(v) => v
    None => FixedWing6DoF::new()
  }
  { wing: w, max_hover_n, v_hover, v_cruise, tilt_tau_s, cm_transition, }
}

///|
/// Smooth transition blend weight in `[0, 1]` (`0` = hover, `1` = cruise).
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
/// 14-state 6-DoF VTOL step:
/// state `[px,py,pz, vx,vy,vz, qw,qx,qy,qz, p,q,r, tilt_rad]`,
/// control `[hover_thr, fwd_thr, tilt_cmd_rad, da, de, dr]`.
pub fn Vtol6DoF::step_6dof(
  self : Vtol6DoF,
  state : @moonvec.NDArray,
  control : @moonvec.NDArray,
  dt : Double,
) -> @moonvec.NDArray {
  let tau = if self.tilt_tau_s > 1.0e-3 { self.tilt_tau_s } else { 1.0e-3 }
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let tilt = @spec.vget(x, 13)
    let hover_thr = @spec.vget(u, 0)
    let fwd_thr = if @spec.vlen(u) > 1 { @spec.vget(u, 1) } else { 0.0 }
    let tilt_cmd = if @spec.vlen(u) > 2 { @spec.vget(u, 2) } else { 0.0 }
    let da = if @spec.vlen(u) > 3 { @spec.vget(u, 3) } else { 0.0 }
    let de = if @spec.vlen(u) > 4 { @spec.vget(u, 4) } else { 0.0 }
    let dr = if @spec.vlen(u) > 5 { @spec.vget(u, 5) } else { 0.0 }
    let base = self.wing.deriv_6dof(x, @spec.vof([fwd_thr, da, de, dr]))
    let arr = @spec.vto_array(base)
    let vx = @spec.vget(x, 3)
    let vy = @spec.vget(x, 4)
    let vz = @spec.vget(x, 5)
    let v = (vx * vx + vy * vy + vz * vz).sqrt()
    let b = self.blend(v)
    let f_rot = (1.0 - b) * hover_thr * self.max_hover_n
    let (fx_w, fy_w, fz_w) = rot_body_to_world(
      @spec.vget(x, 6),
      @spec.vget(x, 7),
      @spec.vget(x, 8),
      @spec.vget(x, 9),
      f_rot * @math.sin(tilt),
      0.0,
      f_rot * @math.cos(tilt),
    )
    arr[3] = arr[3] + fx_w / self.wing.mass_kg
    arr[4] = arr[4] + fy_w / self.wing.mass_kg
    arr[5] = arr[5] + fz_w / self.wing.mass_kg
    // Transition corridor pitch-up aerodynamic coupling moment
    arr[11] = arr[11] +
      self.cm_transition * @math.sin(2.0 * tilt) * b / self.wing.iyy
    arr.push((tilt_cmd - tilt) / tau)
    @spec.vof(arr)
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
pub impl @spec.Model for Vtol6DoF with fn step(self, state, control, dt) {
  if @spec.vlen(state) >= 14 {
    return self.step_6dof(state, control, dt)
  }
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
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
/// Quasi-steady flapping-wing micro air vehicle model with optional pitch coupling.
#derive(Eq, @debug.Debug)
pub(all) struct Flapping6DoF {
  mass_kg : Double
  freq_hz : Double
  lift_amp_n : Double
  thrust_amp_n : Double
  gravity : Double
  pitch_inertia : Double
  pitch_couple_nm : Double
}

///|
/// Builds a `Flapping6DoF` micro air vehicle model.
pub fn Flapping6DoF::new(
  mass_kg~ : Double = 0.08,
  freq_hz~ : Double = 12.0,
  lift_amp_n~ : Double = 0.9,
  thrust_amp_n~ : Double = 0.25,
  gravity~ : Double = 9.80665,
  pitch_inertia~ : Double = 2.0e-4,
  pitch_couple_nm~ : Double = 0.015,
) -> Flapping6DoF {
  {
    mass_kg,
    freq_hz,
    lift_amp_n,
    thrust_amp_n,
    gravity,
    pitch_inertia,
    pitch_couple_nm,
  }
}

///|
pub impl @spec.Model for Flapping6DoF with fn step(self, state, control, dt) {
  let f = fn(x : @moonvec.NDArray, u : @moonvec.NDArray, _t : Double) {
    let vx = @spec.vget(x, 2)
    let vz = @spec.vget(x, 3)
    let phase = @spec.vget(x, 4)
    let s = @spec.vget(u, 0)
    let lift = s * self.lift_amp_n * (1.0 + 0.3 * @math.sin(phase))
    let thrust = s * self.thrust_amp_n * (0.5 + 0.5 * @math.cos(2.0 * phase))
    let dphase = 6.283185307179586 * self.freq_hz
    if @spec.vlen(x) >= 7 {
      let theta = @spec.vget(x, 5)
      let q = @spec.vget(x, 6)
      let tau_p = s * self.pitch_couple_nm * @math.sin(phase) - 0.002 * q
      let fx = thrust * @math.cos(theta) - lift * @math.sin(theta)
      let fz = thrust * @math.sin(theta) + lift * @math.cos(theta)
      @spec.vof([
        vx,
        vz,
        fx / self.mass_kg,
        fz / self.mass_kg - self.gravity,
        dphase,
        q,
        tau_p / self.pitch_inertia,
      ])
    } else {
      @spec.vof([
        vx,
        vz,
        thrust / self.mass_kg,
        lift / self.mass_kg - self.gravity,
        dphase,
      ])
    }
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
