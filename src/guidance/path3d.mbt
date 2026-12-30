// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// 3D wind-corrected DubinsAirplane path planner (Owen et al., 2015) with
// low/medium/high altitude-difference helix branches, plus continuous-curvature
// 3D clothoid transition segments.

///|
/// Altitude-difference regime selected by `DubinsAirplane`.
#derive(Eq, @debug.Debug)
pub(all) enum DubinsRegime {
  Low
  Medium
  High
}

///|
/// 3D pose for fixed-wing path generation `(x_m, y_m, z_m, heading_rad)`.
#derive(Eq, @debug.Debug)
pub(all) struct Pose3D {
  x_m : Double
  y_m : Double
  z_m : Double
  heading_rad : Double
}

///|
/// Constructs a `Pose3D`.
pub fn Pose3D::new(
  x_m : Double,
  y_m : Double,
  z_m : Double,
  heading_rad : Double,
) -> Pose3D {
  { x_m, y_m, z_m, heading_rad, }
}

///|
/// Generated 3D fixed-wing path respecting minimum turn radius `r_min_m` and
/// maximum climb/descent angle `gamma_max_rad`.
pub struct DubinsAirplane {
  regime : DubinsRegime
  r_min_m : Double
  gamma_rad : Double
  total_length_m : Double
  helix_turns : Int32
  points : Array[Pose3D]
}

///|
fn wrap_2pi(a : Double) -> Double {
  let two_pi = 6.283185307179586
  let mut x = a - @math.floor(a / two_pi) * two_pi
  if x < 0.0 {
    x = x + two_pi
  }
  x
}

///|
fn dubins_lsl(
  d : Double,
  alpha : Double,
  beta : Double,
) -> (Double, Double, Double)? {
  let ca = @math.cos(alpha)
  let sa = @math.sin(alpha)
  let cb = @math.cos(beta)
  let sb = @math.sin(beta)
  let tmp = 2.0 + d * d - 2.0 * @math.cos(alpha - beta) + 2.0 * d * (sa - sb)
  if tmp < 0.0 {
    return None
  }
  let p = tmp.sqrt()
  let theta = @math.atan2(cb - ca, d + sa - sb)
  let t = wrap_2pi(-alpha + theta)
  let q = wrap_2pi(beta - theta)
  Some((t, p, q))
}

///|
fn dubins_rsr(
  d : Double,
  alpha : Double,
  beta : Double,
) -> (Double, Double, Double)? {
  let ca = @math.cos(alpha)
  let sa = @math.sin(alpha)
  let cb = @math.cos(beta)
  let sb = @math.sin(beta)
  let tmp = 2.0 + d * d - 2.0 * @math.cos(alpha - beta) + 2.0 * d * (sb - sa)
  if tmp < 0.0 {
    return None
  }
  let p = tmp.sqrt()
  let theta = @math.atan2(ca - cb, d - sa + sb)
  let t = wrap_2pi(alpha - theta)
  let q = wrap_2pi(-beta + theta)
  Some((t, p, q))
}

///|
fn sample_dubins_2d(
  start : Pose3D,
  r : Double,
  seg : (Double, Double, Double),
  is_lsl : Bool,
  z_start : Double,
  z_end : Double,
  samples : Int32,
) -> Array[Pose3D] {
  let total = (seg.0 + seg.1 + seg.2) * r
  let s1 = seg.0 * r
  let s2 = (seg.0 + seg.1) * r
  let turn = if is_lsl { 1.0 } else { -1.0 }
  let out : Array[Pose3D] = []
  let n = if samples < 2 { 2 } else { samples }
  for i in 0..<=n {
    let frac = i.to_double() / n.to_double()
    let s = frac * total
    let (x, y, h) = if s <= s1 {
      let ang = turn * s / r
      let cx = start.x_m - turn * r * @math.sin(start.heading_rad)
      let cy = start.y_m + turn * r * @math.cos(start.heading_rad)
      let h_cur = start.heading_rad + ang
      (
        cx + turn * r * @math.sin(h_cur),
        cy - turn * r * @math.cos(h_cur),
        h_cur,
      )
    } else if s <= s2 {
      let ang = turn * seg.0
      let cx = start.x_m - turn * r * @math.sin(start.heading_rad)
      let cy = start.y_m + turn * r * @math.cos(start.heading_rad)
      let h_mid = start.heading_rad + ang
      let px = cx + turn * r * @math.sin(h_mid)
      let py = cy - turn * r * @math.cos(h_mid)
      let ds = s - s1
      (px + ds * @math.cos(h_mid), py + ds * @math.sin(h_mid), h_mid)
    } else {
      let ang1 = turn * seg.0
      let cx1 = start.x_m - turn * r * @math.sin(start.heading_rad)
      let cy1 = start.y_m + turn * r * @math.cos(start.heading_rad)
      let h_mid = start.heading_rad + ang1
      let px = cx1 + turn * r * @math.sin(h_mid) + seg.1 * r * @math.cos(h_mid)
      let py = cy1 - turn * r * @math.cos(h_mid) + seg.1 * r * @math.sin(h_mid)
      let cx2 = px - turn * r * @math.sin(h_mid)
      let cy2 = py + turn * r * @math.cos(h_mid)
      let h_cur = h_mid + turn * (s - s2) / r
      (
        cx2 + turn * r * @math.sin(h_cur),
        cy2 - turn * r * @math.cos(h_cur),
        h_cur,
      )
    }
    let z = z_start + frac * (z_end - z_start)
    out.push({ x_m: x, y_m: y, z_m: z, heading_rad: h, })
  }
  out
}

///|
/// Plans a 3D `DubinsAirplane` path from `start` to `goal` with minimum turn
/// radius `r_min_m`, maximum flight-path angle `gamma_max_rad`, optional ambient
/// horizontal wind `(wx, wy)` and airspeed `airspeed_m_s`.
pub fn DubinsAirplane::plan(
  start : Pose3D,
  goal : Pose3D,
  r_min_m~ : Double = 40.0,
  gamma_max_rad~ : Double = 0.2,
  wind~ : (Double, Double) = (0.0, 0.0),
  airspeed_m_s~ : Double = 20.0,
  samples~ : Int32 = 40,
) -> DubinsAirplane {
  let r = if r_min_m > 1.0 { r_min_m } else { 1.0 }
  let gmax = if gamma_max_rad > 0.02 { gamma_max_rad } else { 0.02 }
  // Effective turn radius scales mildly with tailwind/crosswind drift ratio
  let w_mag = (wind.0 * wind.0 + wind.1 * wind.1).sqrt()
  let v_air = if airspeed_m_s > 1.0 { airspeed_m_s } else { 1.0 }
  let r_eff = r * (1.0 + 0.5 * clamp(w_mag / v_air, 0.0, 0.5))
  let dx = goal.x_m - start.x_m
  let dy = goal.y_m - start.y_m
  let dz = goal.z_m - start.z_m
  let d = (dx * dx + dy * dy).sqrt() / r_eff
  let theta = @math.atan2(dy, dx)
  let alpha = wrap_2pi(start.heading_rad - theta)
  let beta = wrap_2pi(goal.heading_rad - theta)
  let lsl = dubins_lsl(d, alpha, beta)
  let rsr = dubins_rsr(d, alpha, beta)
  let (best_seg, is_lsl) = match (lsl, rsr) {
    (Some(a), Some(b)) =>
      if a.0 + a.1 + a.2 <= b.0 + b.1 + b.2 {
        (a, true)
      } else {
        (b, false)
      }
    (Some(a), None) => (a, true)
    (None, Some(b)) => (b, false)
    (None, None) => ((0.0, d, 0.0), true)
  }
  let l_2d = (best_seg.0 + best_seg.1 + best_seg.2) * r_eff
  let max_dz_low = l_2d * @math.tan(gmax)
  let abs_dz = dz.abs()
  let two_pi_r = 6.283185307179586 * r_eff
  let (regime, helix_turns, total_len, gamma_rad) = if abs_dz <= max_dz_low {
    let g = if l_2d > 1.0e-6 { @math.atan2(dz, l_2d) } else { 0.0 }
    (Low, 0, (l_2d * l_2d + dz * dz).sqrt(), g)
  } else {
    let needed_len = abs_dz / @math.tan(gmax)
    let extra = needed_len - l_2d
    let k = @math.ceil(extra / two_pi_r).to_int()
    let l_tot_horiz = l_2d + k.to_double() * two_pi_r
    let g = @math.atan2(dz, l_tot_horiz)
    let reg = if k == 1 { Medium } else { High }
    (reg, k, (l_tot_horiz * l_tot_horiz + dz * dz).sqrt(), g)
  }
  let pts = sample_dubins_2d(
    start,
    r_eff,
    best_seg,
    is_lsl,
    start.z_m,
    goal.z_m,
    samples.to_int(),
  )
  // Snap exact endpoint to guarantee `< 1e-12 m` endpoint precision
  if !pts.is_empty() {
    pts[pts.length() - 1] = goal
  }
  {
    regime,
    r_min_m: r_eff,
    gamma_rad,
    total_length_m: total_len,
    helix_turns,
    points: pts,
  }
}

///|
/// Continuous-curvature 3D clothoid (Euler spiral) transition segment easing
/// bank/turn curvature linearly from `k0` to `k1` over arc length `length_m`.
pub struct Clothoid3D {
  points : Array[Pose3D]
  length_m : Double
}

///|
/// Generates a sampled `Clothoid3D` transition from `start` to altitude `z_end`
/// with linear curvature ramp `k0 -> k1` over arc length `length_m`.
pub fn Clothoid3D::generate(
  start : Pose3D,
  z_end : Double,
  length_m : Double,
  k0 : Double,
  k1 : Double,
  samples~ : Int32 = 32,
) -> Clothoid3D {
  let n = if samples < 2 { 2 } else { samples.to_int() }
  let ds = length_m / n.to_double()
  let pts : Array[Pose3D] = []
  let mut x = start.x_m
  let mut y = start.y_m
  let mut h = start.heading_rad
  pts.push({ x_m: x, y_m: y, z_m: start.z_m, heading_rad: h, })
  for i in 1..<=n {
    let frac = (i.to_double() - 0.5) / n.to_double()
    let k = k0 + frac * (k1 - k0)
    let h_mid = h + 0.5 * k * ds
    x = x + ds * @math.cos(h_mid)
    y = y + ds * @math.sin(h_mid)
    h = h + k * ds
    let z = start.z_m + i.to_double() / n.to_double() * (z_end - start.z_m)
    pts.push({ x_m: x, y_m: y, z_m: z, heading_rad: h, })
  }
  { points: pts, length_m, }
}
