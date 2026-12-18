///|
fn clamp01(u : Double) -> Double {
  if u < 0.0 {
    0.0
  } else if u > 1.0 {
    1.0
  } else {
    u
  }
}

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
/// Quad-X allocation geometry: arm length, total thrust ceiling per vehicle and
/// the yaw torque produced by one newton of differential thrust.
#derive(Eq, Debug)
pub(all) struct QuadXMixer {
  arm_m : Double
  max_thrust_n : Double
  yaw_coeff : Double
}

///|
/// Build a Quad-X mixer. Defaults are a 0.25 m arm, 32 N total thrust and a
/// yaw coefficient of 0.05 m.
pub fn QuadXMixer::new(
  arm_m~ : Double = 0.25,
  max_thrust_n~ : Double = 32.0,
  yaw_coeff~ : Double = 0.05,
) -> QuadXMixer {
  { arm_m, max_thrust_n, yaw_coeff, }
}

///|
/// Allocate collective `thrust_n` and body torques to four Quad-X throttles in
/// [0, 1]. Motor order is 0 front-right (CCW), 1 rear-left (CCW), 2 front-left
/// (CW), 3 rear-right (CW) on 45-degree arms. Each throttle is clamped.
pub fn QuadXMixer::mix(
  self : QuadXMixer,
  thrust_n : Double,
  roll_nm : Double,
  pitch_nm : Double,
  yaw_nm : Double,
) -> Array[Double] {
  let l_eff = self.arm_m * 0.7071067811865476
  let f_base = thrust_n / 4.0
  let df_roll = roll_nm / (4.0 * l_eff)
  let df_pitch = pitch_nm / (4.0 * l_eff)
  let df_yaw = yaw_nm / (4.0 * self.yaw_coeff)
  let per_motor_max = self.max_thrust_n / 4.0

  let m0 = (f_base - df_roll + df_pitch + df_yaw) / per_motor_max
  let m1 = (f_base + df_roll - df_pitch + df_yaw) / per_motor_max
  let m2 = (f_base + df_roll + df_pitch - df_yaw) / per_motor_max
  let m3 = (f_base - df_roll - df_pitch - df_yaw) / per_motor_max
  [clamp01(m0), clamp01(m1), clamp01(m2), clamp01(m3)]
}

///|
/// Forward wrench of four normalized throttles: returns total thrust in newtons
/// and body torques in newton-metres. Out-of-range throttles clamp to [0, 1].
pub fn QuadXMixer::forward_wrench(
  self : QuadXMixer,
  throttles : Array[Double],
) -> (Double, Double, Double, Double) {
  let per_motor_max = self.max_thrust_n / 4.0
  let l_eff = self.arm_m * 0.7071067811865476
  let f0 = clamp01(throttles[0]) * per_motor_max
  let f1 = clamp01(throttles[1]) * per_motor_max
  let f2 = clamp01(throttles[2]) * per_motor_max
  let f3 = clamp01(throttles[3]) * per_motor_max
  let thrust = f0 + f1 + f2 + f3
  let roll = l_eff * (-f0 + f1 + f2 - f3)
  let pitch = l_eff * (f0 - f1 + f2 - f3)
  let yaw = self.yaw_coeff * (f0 + f1 - f2 - f3)
  (thrust, roll, pitch, yaw)
}

///|
/// Fixed-wing surface mixer with a symmetric deflection limit in radians.
#derive(Eq, Debug)
pub(all) struct FixedWingMixer {
  max_deflection_rad : Double
}

///|
/// Build a fixed-wing mixer. The default maximum deflection is 0.45 rad.
pub fn FixedWingMixer::new(
  max_deflection_rad~ : Double = 0.45,
) -> FixedWingMixer {
  { max_deflection_rad, }
}

///|
/// Mix roll, pitch and yaw commands into `(left_aileron, right_aileron, rudder,
/// throttle)`. Surface deflections clamp to the mixer limit and throttle to [0, 1].
pub fn FixedWingMixer::mix(
  self : FixedWingMixer,
  roll_cmd : Double,
  pitch_cmd : Double,
  yaw_cmd : Double,
  throttle : Double,
) -> (Double, Double, Double, Double) {
  let lim = self.max_deflection_rad
  let left_ail = clamp((roll_cmd + pitch_cmd) * lim, -lim, lim)
  let right_ail = clamp((-roll_cmd + pitch_cmd) * lim, -lim, lim)
  let rudder = clamp(yaw_cmd * lim, -lim, lim)
  (left_ail, right_ail, rudder, clamp01(throttle))
}
