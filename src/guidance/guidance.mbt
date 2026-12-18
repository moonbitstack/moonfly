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
/// Quaternion PD attitude controller with a per-axis torque limit.
#derive(Eq, Debug)
pub(all) struct QuatAttitudeController {
  kp : Double
  kd : Double
  max_torque : Double
}

///|
/// Build an attitude controller. Defaults are proportional gain 6.0, derivative
/// gain 1.8 and a 2.0 N m torque limit per axis.
pub fn QuatAttitudeController::new(
  kp~ : Double = 6.0,
  kd~ : Double = 1.8,
  max_torque~ : Double = 2.0,
) -> QuatAttitudeController {
  { kp, kd, max_torque, }
}

///|
/// Implements `@contract.Controller`: state is
/// `[qw, qx, qy, qz, wx, wy, wz]`, target is `[qw_ref, qx_ref, qy_ref, qz_ref]`,
/// and the returned vector is the clamped body torque `[tx, ty, tz]`.
pub impl @contract.Controller for QuatAttitudeController with fn update(
  self,
  state,
  target,
  _dt,
) {
  let qw = state.get(0)
  let qx = state.get(1)
  let qy = state.get(2)
  let qz = state.get(3)
  let wx = state.get(4)
  let wy = state.get(5)
  let wz = state.get(6)

  let rw = target.get(0)
  let rx = target.get(1)
  let ry = target.get(2)
  let rz = target.get(3)

  // q_err = q^* * q_ref (vector part gives body-frame attitude error)
  let ew = qw * rw + qx * rx + qy * ry + qz * rz
  let sign = if ew < 0.0 { -1.0 } else { 1.0 }
  let ex = sign * (qw * rx - qx * rw - qy * rz + qz * ry)
  let ey = sign * (qw * ry + qx * rz - qy * rw - qz * rx)
  let ez = sign * (qw * rz - qx * ry + qy * rx - qz * rw)

  let tx = clamp(self.kp * ex - self.kd * wx, -self.max_torque, self.max_torque)
  let ty = clamp(self.kp * ey - self.kd * wy, -self.max_torque, self.max_torque)
  let tz = clamp(self.kp * ez - self.kd * wz, -self.max_torque, self.max_torque)
  @linear.Vec::of([tx, ty, tz])
}

///|
pub impl @contract.Controller for QuatAttitudeController with fn reset(_self) {
  ()
}

///|
/// Total Energy Control System gains and throttle bounds.
#derive(Eq, Debug)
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
/// Total Energy Control System: returns `(throttle, pitch_cmd_rad)`. Specific
/// energy error drives throttle, the imbalance between potential and kinetic
/// energy drives pitch, and pitch is clamped to +/-0.45 rad.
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
#derive(Eq, Debug)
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
/// Lateral acceleration command for ground speed `ground_speed` and the angle
/// `eta_rad` between the velocity vector and the L1 reference point.
pub fn L1LateralGuidance::lateral_accel(
  self : L1LateralGuidance,
  ground_speed : Double,
  eta_rad : Double,
) -> Double {
  let omega = 6.283185307179586 / self.l1_period
  let l1_dist = 1.0 /
    3.141592653589793 *
    self.l1_damping *
    self.l1_period *
    ground_speed
  let _ = omega
  if l1_dist <= 1.0e-6 {
    0.0
  } else {
    2.0 * ground_speed * ground_speed * @math.sin(eta_rad) / l1_dist
  }
}
