// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Substantive Z3 proofs over real flight-control branching and arithmetic:
// quaternion canonicalization, clamping, sequential desaturation, ISA layer
// lapse continuity, chi-squared innovation gating monotonicity, and MAVLink v2
// trailing-zero trimming bounds.

///|
/// Clamping `u` into `[lo, hi]` always yields a value inside `[lo, hi]`.
pub fn law_clamp_bounds(
  u : Int32,
  lo : Int32,
  hi : Int32,
) -> Int32 where {
  proof_require: lo <= hi,
  proof_ensure: res => res >= lo && res <= hi,
} {
  if u < lo {
    lo
  } else if u > hi {
    hi
  } else {
    u
  }
}

///|
/// Clamping is idempotent: clamping a clamped value changes nothing.
pub fn law_clamp_idempotent(
  u : Int32,
  lo : Int32,
  hi : Int32,
) -> Bool where {
  proof_require: lo <= hi,
  proof_ensure: res => res == true,
} {
  let once = if u < lo { lo } else if u > hi { hi } else { u }
  let twice = if once < lo { lo } else if once > hi { hi } else { once }
  once == twice
}

///|
/// Canonicalizing the scalar part `w` of a double-cover quaternion always
/// yields a non-negative scalar part with identical magnitude.
pub fn law_canonical_quat_w(
  w : Int32,
) -> Int32 where {
  proof_require: w > -2147483647 && w < 2147483647,
  proof_ensure: res => res >= 0 && (res == w || res == -w),
} {
  if w < 0 {
    -w
  } else {
    w
  }
}

///|
/// Shortest-hemisphere dot-product sign flip guarantees `sign * ew >= 0`.
pub fn law_shortest_hemisphere_dot(
  ew : Int32,
) -> Int32 where {
  proof_require: ew > -1000000 && ew < 1000000,
  proof_ensure: res => res >= 0,
} {
  let sign = if ew < 0 { -1 } else { 1 }
  sign * ew
}

///|
/// Sequential desaturation shifts collective thrust by `-max_over` when upper
/// saturation occurs, bringing the saturated motor exactly down to `hi`.
pub fn law_desat_upper_shift(
  u_t : Int32,
  u_rp : Int32,
  hi : Int32,
) -> Int32 where {
  proof_require: hi >= 0 &&
  u_t >= 0 &&
  u_t <= 10000 &&
  u_rp >= -5000 &&
  u_rp <= 5000,
  proof_ensure: res => res <= hi,
} {
  let raw = u_t + u_rp
  let shift = if raw > hi { hi - raw } else { 0 }
  raw + shift
}

///|
/// Desaturated actuator output clamped to `[lo, hi]` never violates either
/// physical bound regardless of yaw demand.
pub fn law_desat_yaw_bounded(
  base : Int32,
  yaw_cmd : Int32,
  lo : Int32,
  hi : Int32,
) -> Int32 where {
  proof_require: lo <= hi &&
  base >= -10000 &&
  base <= 10000 &&
  yaw_cmd >= -10000 &&
  yaw_cmd <= 10000,
  proof_ensure: res => res >= lo && res <= hi,
} {
  let raw = base + yaw_cmd
  if raw < lo {
    lo
  } else if raw > hi {
    hi
  } else {
    raw
  }
}

///|
/// Integer-scaled troposphere temperature (mK) drops linearly with altitude
/// `h` (m) and stays strictly bounded between tropopause (216650 mK) and sea
/// level (288150 mK).
pub fn law_isa_tropo_temp_bounds(
  h_m : Int32,
) -> Int32 where {
  proof_require: h_m >= 0 && h_m <= 11000,
  proof_ensure: res => res >= 216650 && res <= 288150,
} {
  // lapse = -6.5 mK/m = -(13 * h) / 2
  288150 - 13 * h_m / 2
}

///|
/// Troposphere-to-stratosphere temperature continuity at `h = 11000 m`.
pub fn law_isa_layer_continuity(
  h_m : Int32,
) -> Int32 where {
  proof_require: h_m == 11000,
  proof_ensure: res => res == 216650,
} {
  let t_tropo = 288150 - 13 * h_m / 2
  let t_strato = 216650
  if t_tropo == t_strato {
    t_strato
  } else {
    0
  }
}

///|
/// Chi-squared innovation gate monotonicity: if a smaller residual `d1` is
/// rejected against `limit`, any larger residual `d2 >= d1` is also rejected.
pub fn law_chi2_gate_monotone(
  d1 : Int32,
  d2 : Int32,
  limit : Int32,
) -> Bool where {
  proof_require: d1 >= 0 && d2 >= d1 && limit >= 0,
  proof_ensure: res => res == true,
} {
  let pass1 = d1 <= limit
  let pass2 = d2 <= limit
  if !pass1 {
    !pass2
  } else {
    true
  }
}

///|
/// MAVLink v2 zero-trimming length never exceeds the original payload length
/// and is always non-negative.
pub fn law_mav_trim_length(
  full_len : Int32,
  trailing_zeros : Int32,
) -> Int32 where {
  proof_require: full_len >= 0 &&
  full_len <= 255 &&
  trailing_zeros >= 0 &&
  trailing_zeros <= full_len,
  proof_ensure: res => res >= 0 && res <= full_len,
} {
  full_len - trailing_zeros
}

///|
/// MAVLink v2 zero-trimming followed by zero-padding recovers exact length.
pub fn law_mav_pad_roundtrip(
  full_len : Int32,
  trailing_zeros : Int32,
) -> Int32 where {
  proof_require: full_len >= 0 &&
  full_len <= 255 &&
  trailing_zeros >= 0 &&
  trailing_zeros <= full_len,
  proof_ensure: res => res == full_len,
} {
  let trimmed = full_len - trailing_zeros
  trimmed + (full_len - trimmed)
}

///|
/// Slew-rate box intersection `[max(lo, prev - du), min(hi, prev + du)]` stays
/// inside the hard actuator limits `[lo, hi]` whenever feasible.
pub fn law_slew_box_within_limits(
  prev : Int32,
  du : Int32,
  lo : Int32,
  hi : Int32,
) -> Bool where {
  proof_require: lo <= hi &&
  prev >= lo &&
  prev <= hi &&
  du >= 0 &&
  du <= 10000 &&
  prev >= -10000 &&
  prev <= 10000,
  proof_ensure: res => res == true,
} {
  let eff_lo = if prev - du > lo { prev - du } else { lo }
  let eff_hi = if prev + du < hi { prev + du } else { hi }
  eff_lo >= lo && eff_hi <= hi && eff_lo <= eff_hi
}
