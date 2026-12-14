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
#derive(Eq, Debug)
pub(all) struct QuadXMixer {
  arm_m : Double
  max_thrust_n : Double
  yaw_coeff : Double
}

///|
pub fn QuadXMixer::new(
  arm_m~ : Double = 0.25,
  max_thrust_n~ : Double = 32.0,
  yaw_coeff~ : Double = 0.05,
) -> QuadXMixer {
  { arm_m, max_thrust_n, yaw_coeff, }
}

///|
/// Allocate (thrust, roll, pitch, yaw) to 4 Quad-X motor throttles in [0, 1].
/// Motor geometry: 0=FR(CCW), 1=RL(CCW), 2=FL(CW), 3=RR(CW) at 45 deg.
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
#derive(Eq, Debug)
pub(all) struct FixedWingMixer {
  max_deflection_rad : Double
}

///|
pub fn FixedWingMixer::new(
  max_deflection_rad~ : Double = 0.45,
) -> FixedWingMixer {
  { max_deflection_rad, }
}

///|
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
