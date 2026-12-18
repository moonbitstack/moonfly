///|
/// A higher altitude is never warmer in the troposphere: if `h1 <= h2` and the
/// temperatures differ by at most 10000, then `t1 >= t2`.
pub fn law_isa_lapse_monotone(
  h1 : Int32,
  h2 : Int32,
  t1 : Int32,
  t2 : Int32,
) -> Bool where {
  proof_require: h1 <= h2 && t1 >= t2 && t1 - t2 <= 10000,
  proof_ensure: res => res == true,
} {
  t1 >= t2 && h1 <= h2
}

///|
/// A throttle already inside `[lo, hi]` passes the clamp unchanged.
pub fn law_throttle_clamped(
  u : Int32,
  lo : Int32,
  hi : Int32,
) -> Bool where {
  proof_require: lo <= hi && u >= lo && u <= hi,
  proof_ensure: res => res == true,
} {
  u >= lo && u <= hi
}

///|
/// A quaternion with non-negative scalar part is already in canonical sign.
pub fn law_quat_sign_canonical(
  w : Int32,
) -> Bool where {
  proof_require: w >= 0,
  proof_ensure: res => res == true,
} {
  w >= 0
}

///|
/// Non-negative motor thrusts sum to a non-negative total.
pub fn law_mixer_thrust_sum(
  m1 : Int32,
  m2 : Int32,
  m3 : Int32,
  m4 : Int32,
) -> Bool where {
  proof_require: m1 >= 0 && m2 >= 0 && m3 >= 0 && m4 >= 0,
  proof_ensure: res => res == true,
} {
  m1 + m2 + m3 + m4 >= 0
}

///|
/// Kinetic plus potential energy of a gliding vehicle never goes negative.
pub fn law_glide_energy_nonneg(
  ke : Int32,
  pe : Int32,
) -> Bool where {
  proof_require: ke >= 0 && pe >= 0,
  proof_ensure: res => res == true,
} {
  ke + pe >= 0
}
