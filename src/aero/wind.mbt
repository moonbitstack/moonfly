// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Wind shear, discrete 1-cosine gusts, and Dryden continuous turbulence driven
// by an injected `&@rand_contract.Rng`.

///|
/// Uniform-plus-power-law boundary-layer wind shear returning `(wx, wy, wz)` in m/s.
pub fn wind_shear(
  alt_m : Double,
  ref_alt_m~ : Double = 10.0,
  ref_speed_m_s~ : Double = 5.0,
  dir_rad~ : Double = 0.0,
  exponent~ : Double = 0.143,
) -> (Double, Double, Double) {
  let h = if alt_m > 0.5 { alt_m } else { 0.5 }
  let speed = ref_speed_m_s * @math.pow(h / ref_alt_m, exponent)
  (speed * @math.cos(dir_rad), speed * @math.sin(dir_rad), 0.0)
}

///|
/// Standard MIL-F-8785C 1-cosine discrete gust profile returning gust velocity
/// at distance `dist_m` over gust gradient length `length_m` and peak `peak_m_s`.
pub fn gust_1cos(
  dist_m : Double,
  length_m~ : Double = 25.0,
  peak_m_s~ : Double = 4.0,
) -> Double {
  if dist_m <= 0.0 || dist_m >= 2.0 * length_m || length_m <= 1.0e-6 {
    0.0
  } else {
    0.5 * peak_m_s * (1.0 - @math.cos(3.141592653589793 * dist_m / length_m))
  }
}

///|
/// First-order discrete Dryden turbulence shaping filter generating correlated
/// deterministic 3-axis gust velocities `(ug, vg, wg)` in m/s.
pub struct DrydenFilter {
  scale_len_m : Double
  sigma_m_s : Double
  mut ug : Double
  mut vg : Double
  mut wg : Double
}

///|
/// Constructs a zero-initialized `DrydenFilter`.
pub fn DrydenFilter::new(
  scale_len_m~ : Double = 100.0,
  sigma_m_s~ : Double = 1.5,
) -> DrydenFilter {
  { scale_len_m, sigma_m_s, ug: 0.0, vg: 0.0, wg: 0.0, }
}

///|
fn gaussian_sample(rng : &@rand_contract.Rng) -> Double {
  // Deterministic Box-Muller using two uniform draws in (0, 1].
  let max_u = 18446744073709551615.0
  let u1_raw = rng.next_u64().to_double() / max_u
  let u2_raw = rng.next_u64().to_double() / max_u
  let u1 = if u1_raw < 1.0e-12 { 1.0e-12 } else { u1_raw }
  (-2.0 * @math.ln(u1)).sqrt() * @math.cos(6.283185307179586 * u2_raw)
}

///|
/// Advances the Dryden turbulence state by `dt` seconds at airspeed `airspeed_m_s`
/// using the injected RNG and returns `(ug, vg, wg)` in m/s.
pub fn DrydenFilter::step(
  self : DrydenFilter,
  airspeed_m_s : Double,
  dt : Double,
  rng : &@rand_contract.Rng,
) -> (Double, Double, Double) {
  let v = if airspeed_m_s > 0.1 { airspeed_m_s } else { 0.1 }
  let tau = self.scale_len_m / v
  let alpha = @math.exp(-dt / tau)
  let gain = self.sigma_m_s * (1.0 - alpha * alpha).sqrt()
  self.ug = alpha * self.ug + gain * gaussian_sample(rng)
  self.vg = alpha * self.vg + gain * gaussian_sample(rng)
  self.wg = alpha * self.wg + gain * gaussian_sample(rng)
  (self.ug, self.vg, self.wg)
}
