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

///|
/// Computes spatial angular-velocity gust gradients `(p_g, q_g, r_g)` in rad/s
/// induced across wingspan `span_m` from the current Dryden linear turbulence
/// state and airspeed `airspeed_m_s` (MIL-HDBK-1797 convention).
pub fn DrydenFilter::step_rates(
  self : DrydenFilter,
  airspeed_m_s : Double,
  dt : Double,
  span_m : Double,
  rng : &@rand_contract.Rng,
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let prev_v = self.vg
  let prev_w = self.wg
  let lin = self.step(airspeed_m_s, dt, rng)
  let v = if airspeed_m_s > 0.5 { airspeed_m_s } else { 0.5 }
  let b = if span_m > 0.1 { span_m } else { 0.1 }
  let inv_dt = if dt > 1.0e-6 { 1.0 / dt } else { 0.0 }
  let l_w = if self.scale_len_m > 1.0 { self.scale_len_m } else { 1.0 }
  let pg_scale = 0.8 *
    @math.pow(3.141592653589793 * l_w / (4.0 * b), 1.0 / 3.0) /
    (4.0 * b)
  let p_g = pg_scale * (lin.2 - prev_w)
  let q_g = (lin.2 - prev_w) * inv_dt / v
  let r_g = -(lin.1 - prev_v) * inv_dt / v
  (lin, (p_g, q_g, r_g))
}

///|
/// MIL-HDBK-1797 turbulence intensity level.
#derive(Eq, @debug.Debug)
pub(all) enum TurbulenceLevel {
  Light
  Moderate
  Severe
}

///|
/// Rational approximation of the MIL-HDBK-1797 von Karman continuous 3-axis
/// turbulence shaping filter (`-5/3` PSD roll-off). Parameterized by altitude
/// and turbulence level with second-order longitudinal/lateral/vertical states.
pub struct VonKarmanFilter {
  scale_len_m : Double
  sigma_m_s : Double
  mut u1 : Double
  mut u2 : Double
  mut v1 : Double
  mut v2 : Double
  mut w1 : Double
  mut w2 : Double
}

///|
/// Builds a `VonKarmanFilter` at altitude `alt_m` and `level`.
pub fn VonKarmanFilter::new(
  alt_m~ : Double = 100.0,
  level~ : TurbulenceLevel = Moderate,
) -> VonKarmanFilter {
  let h = if alt_m > 3.0 { alt_m } else { 3.0 }
  let scale_len_m = if h < 533.4 {
    h / @math.pow(0.177 + 0.000823 * h, 1.2)
  } else {
    533.4
  }
  let base_sigma = match level {
    Light => 1.5
    Moderate => 3.5
    Severe => 6.5
  }
  let sigma_m_s = if h < 304.8 {
    base_sigma * (0.6 + 0.4 * h / 304.8)
  } else {
    base_sigma
  }
  {
    scale_len_m,
    sigma_m_s,
    u1: 0.0,
    u2: 0.0,
    v1: 0.0,
    v2: 0.0,
    w1: 0.0,
    w2: 0.0,
  }
}

///|
fn vk_axis_step(
  x1 : Double,
  x2 : Double,
  tau : Double,
  sigma : Double,
  dt : Double,
  noise : Double,
) -> (Double, Double) {
  let a1 = @math.exp(-dt / tau)
  let a2 = @math.exp(-dt / (0.25 * tau))
  let g1 = sigma * (1.0 - a1 * a1).sqrt()
  let n1 = a1 * x1 + g1 * noise
  let n2 = a2 * x2 + (1.0 - a2) * n1
  (n1, n2)
}

///|
/// Advances the von Karman filter by `dt` seconds at airspeed `airspeed_m_s`
/// using the injected RNG and returns `(ug, vg, wg)` in m/s.
pub fn VonKarmanFilter::step(
  self : VonKarmanFilter,
  airspeed_m_s : Double,
  dt : Double,
  rng : &@rand_contract.Rng,
) -> (Double, Double, Double) {
  let v = if airspeed_m_s > 0.5 { airspeed_m_s } else { 0.5 }
  let tau = self.scale_len_m / v
  let (nu1, nu2) = vk_axis_step(
    self.u1,
    self.u2,
    tau,
    self.sigma_m_s,
    dt,
    gaussian_sample(rng),
  )
  let (nv1, nv2) = vk_axis_step(
    self.v1,
    self.v2,
    0.5 * tau,
    self.sigma_m_s,
    dt,
    gaussian_sample(rng),
  )
  let (nw1, nw2) = vk_axis_step(
    self.w1,
    self.w2,
    0.5 * tau,
    self.sigma_m_s * 0.85,
    dt,
    gaussian_sample(rng),
  )
  self.u1 = nu1
  self.u2 = nu2
  self.v1 = nv1
  self.v2 = nv2
  self.w1 = nw1
  self.w2 = nw2
  (0.75 * nu1 + 0.25 * nu2, 0.75 * nv1 + 0.25 * nv2, 0.75 * nw1 + 0.25 * nw2)
}

///|
/// Advances the von Karman filter and returns both linear gusts `(ug, vg, wg)`
/// and spatial angular velocity gradients `(p_g, q_g, r_g)` over `span_m`.
pub fn VonKarmanFilter::step_rates(
  self : VonKarmanFilter,
  airspeed_m_s : Double,
  dt : Double,
  span_m : Double,
  rng : &@rand_contract.Rng,
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let prev_v = 0.75 * self.v1 + 0.25 * self.v2
  let prev_w = 0.75 * self.w1 + 0.25 * self.w2
  let lin = self.step(airspeed_m_s, dt, rng)
  let v = if airspeed_m_s > 0.5 { airspeed_m_s } else { 0.5 }
  let b = if span_m > 0.1 { span_m } else { 0.1 }
  let inv_dt = if dt > 1.0e-6 { 1.0 / dt } else { 0.0 }
  let pg_scale = 0.8 *
    @math.pow(3.141592653589793 * self.scale_len_m / (4.0 * b), 1.0 / 3.0) /
    (4.0 * b)
  let p_g = pg_scale * (lin.2 - prev_w)
  let q_g = (lin.2 - prev_w) * inv_dt / v
  let r_g = -(lin.1 - prev_v) * inv_dt / v
  (lin, (p_g, q_g, r_g))
}
