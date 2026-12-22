// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// TECS longitudinal energy controller, L1 lateral guidance, and 3D True /
// Augmented Proportional Navigation (`ProportionalNav`).

///|
fn clamp(v : Double, lo : Double, hi : Double) -> Double {
  if v < lo {
    lo
  } else if v > hi {
    hi
  } else {
    v
  }
}

///|
/// Total Energy Control System gains and throttle bounds.
#derive(Eq, @debug.Debug)
pub(all) struct TecsController {
  kp_e : Double
  kp_b : Double
  min_throttle : Double
  max_throttle : Double
}

///|
/// Build a TECS controller. Defaults are energy gain 0.05, balance gain 0.04
/// and throttle bounds [0, 1].
pub fn TecsController::new(
  kp_e~ : Double = 0.05,
  kp_b~ : Double = 0.04,
  min_throttle~ : Double = 0.0,
  max_throttle~ : Double = 1.0,
) -> TecsController {
  { kp_e, kp_b, min_throttle, max_throttle, }
}

///|
/// Total Energy Control System: returns `(throttle, pitch_cmd_rad)`.
pub fn TecsController::compute(
  self : TecsController,
  alt : Double,
  alt_ref : Double,
  spd : Double,
  spd_ref : Double,
  g : Double,
) -> (Double, Double) {
  let spe_err = g * (alt_ref - alt)
  let ske_err = 0.5 * (spd_ref * spd_ref - spd * spd)
  let total_energy_err = spe_err + ske_err
  let balance_err = spe_err - ske_err
  let throttle = clamp(
    0.5 + self.kp_e * total_energy_err,
    self.min_throttle,
    self.max_throttle,
  )
  let pitch_cmd = clamp(self.kp_b * balance_err, -0.45, 0.45)
  (throttle, pitch_cmd)
}

///|
/// L1 lateral guidance parameters: path period and damping ratio.
#derive(Eq, @debug.Debug)
pub(all) struct L1LateralGuidance {
  l1_period : Double
  l1_damping : Double
}

///|
/// Build an L1 lateral guidance law. Defaults are an 18 s period and a damping
/// ratio of 0.707.
pub fn L1LateralGuidance::new(
  l1_period~ : Double = 18.0,
  l1_damping~ : Double = 0.707,
) -> L1LateralGuidance {
  { l1_period, l1_damping, }
}

///|
/// Lateral acceleration command for ground speed `ground_speed` and angle
/// `eta_rad` between the velocity vector and the L1 reference point.
pub fn L1LateralGuidance::lateral_accel(
  self : L1LateralGuidance,
  ground_speed : Double,
  eta_rad : Double,
) -> Double {
  let l1_dist = 1.0 /
    3.141592653589793 *
    self.l1_damping *
    self.l1_period *
    ground_speed
  if l1_dist <= 1.0e-6 {
    0.0
  } else {
    2.0 * ground_speed * ground_speed * @math.sin(eta_rad) / l1_dist
  }
}

///|
/// 3D True & Augmented Proportional Navigation (`PN`/`APN`) interceptor guidance.
#derive(Eq, @debug.Debug)
pub(all) struct ProportionalNav {
  nav_gain : Double
  max_accel : Double
}

///|
/// Builds a `ProportionalNav` guidance law with navigation constant `N` (default 4.0).
pub fn ProportionalNav::new(
  nav_gain~ : Double = 4.0,
  max_accel~ : Double = 150.0,
) -> ProportionalNav {
  { nav_gain, max_accel, }
}

///|
/// Computes 3D commanded acceleration `(ax, ay, az)` using line-of-sight angular
/// rate `omega = (r x v_rel) / |r|^2` and optional target acceleration feed-forward.
pub fn ProportionalNav::accel(
  self : ProportionalNav,
  r_rel : (Double, Double, Double),
  v_rel : (Double, Double, Double),
  target_accel~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
) -> (Double, Double, Double) {
  let r2 = r_rel.0 * r_rel.0 + r_rel.1 * r_rel.1 + r_rel.2 * r_rel.2
  if r2 < 1.0e-9 {
    return (0.0, 0.0, 0.0)
  }
  let r_norm = r2.sqrt()
  let vc = -(r_rel.0 * v_rel.0 + r_rel.1 * v_rel.1 + r_rel.2 * v_rel.2) / r_norm
  let ox = (r_rel.1 * v_rel.2 - r_rel.2 * v_rel.1) / r2
  let oy = (r_rel.2 * v_rel.0 - r_rel.0 * v_rel.2) / r2
  let oz = (r_rel.0 * v_rel.1 - r_rel.1 * v_rel.0) / r2
  let urx = r_rel.0 / r_norm
  let ury = r_rel.1 / r_norm
  let urz = r_rel.2 / r_norm
  let mut ax = self.nav_gain * vc * (oy * urz - oz * ury) +
    0.5 * self.nav_gain * target_accel.0
  let mut ay = self.nav_gain * vc * (oz * urx - ox * urz) +
    0.5 * self.nav_gain * target_accel.1
  let mut az = self.nav_gain * vc * (ox * ury - oy * urx) +
    0.5 * self.nav_gain * target_accel.2
  let mag = (ax * ax + ay * ay + az * az).sqrt()
  if mag > self.max_accel {
    let s = self.max_accel / mag
    ax = ax * s
    ay = ay * s
    az = az * s
  }
  (ax, ay, az)
}
