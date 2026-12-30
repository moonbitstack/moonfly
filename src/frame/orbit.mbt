// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// NORAD TLE parser, Vallado-style SGP4 near-Earth propagator, Keplerian
// orbital elements conversion, and universal-variable Lambert solver.

///|
let mu_km3_s2 : Double = 398600.4418

///|
let re_km : Double = 6378.137

///|
let j2_sgp4 : Double = 1.08262998905e-3

///|
/// Parsed NORAD Two-Line Element set (angles in radians, mean motion in rad/min).
#derive(Eq, @debug.Debug)
pub(all) struct Tle {
  norad_id : Int32
  epoch_year : Int32
  epoch_day : Double
  bstar : Double
  incl_rad : Double
  raan_rad : Double
  ecc : Double
  argp_rad : Double
  mean_anom_rad : Double
  mean_motion_rad_min : Double
}

///|
fn tle_checksum(line : String) -> Int32 {
  let mut sum = 0
  let n = if line.length() >= 68 { 68 } else { line.length() }
  for i in 0..<n {
    let ch = line[i]
    if ch >= '0' && ch <= '9' {
      sum = sum + (ch.to_int() - '0'.to_int())
    } else if ch == '-' {
      sum = sum + 1
    }
  }
  sum % 10
}

///|
fn parse_int_slice(s : String, start : Int32, len : Int32) -> Int32 {
  let mut neg = false
  let mut val = 0
  let end = if start + len <= s.length() { start + len } else { s.length() }
  for i in start..<end {
    let ch = s[i]
    if ch == '-' {
      neg = true
    } else if ch >= '0' && ch <= '9' {
      val = val * 10 + (ch.to_int() - '0'.to_int())
    }
  }
  if neg {
    -val
  } else {
    val
  }
}

///|
fn parse_double_slice(s : String, start : Int32, len : Int32) -> Double {
  let end = if start + len <= s.length() { start + len } else { s.length() }
  let mut neg = false
  let mut int_part = 0.0
  let mut frac_part = 0.0
  let mut frac_div = 1.0
  let mut in_frac = false
  for i in start..<end {
    let ch = s[i]
    if ch == '-' {
      neg = true
    } else if ch == '.' {
      in_frac = true
    } else if ch >= '0' && ch <= '9' {
      let d = (ch.to_int() - '0'.to_int()).to_double()
      if in_frac {
        frac_div = frac_div * 10.0
        frac_part = frac_part + d / frac_div
      } else {
        int_part = int_part * 10.0 + d
      }
    }
  }
  let v = int_part + frac_part
  if neg {
    -v
  } else {
    v
  }
}

///|
fn parse_tle_exp(s : String, start : Int32) -> Double {
  if start + 8 > s.length() {
    return 0.0
  }
  let sign = if s[start] == '-' { -1.0 } else { 1.0 }
  let mant = parse_double_slice(s, start + 1, 5) * 1.0e-5
  let exp_sign = if s[start + 6] == '-' { -1.0 } else { 1.0 }
  let exp_val = parse_int_slice(s, start + 7, 1).to_double()
  sign * mant * @math.pow(10.0, exp_sign * exp_val)
}

///|
/// Parses a standard NORAD two-line element set verifying line numbers and
/// modulo-10 checksums.
pub fn Tle::parse(line1 : String, line2 : String) -> Tle? {
  if line1.length() < 69 || line2.length() < 69 {
    return None
  }
  if line1[0] != '1' || line2[0] != '2' {
    return None
  }
  let c1 = line1[68].to_int() - '0'.to_int()
  let c2 = line2[68].to_int() - '0'.to_int()
  if tle_checksum(line1) != c1 || tle_checksum(line2) != c2 {
    return None
  }
  let deg2rad = 0.017453292519943295
  let two_pi = 6.283185307179586
  let norad_id = parse_int_slice(line1, 2, 5)
  let yr2 = parse_int_slice(line1, 18, 2)
  let epoch_year = if yr2 < 57 { 2000 + yr2 } else { 1900 + yr2 }
  let epoch_day = parse_double_slice(line1, 20, 12)
  let bstar = parse_tle_exp(line1, 53)
  let incl_rad = parse_double_slice(line2, 8, 8) * deg2rad
  let raan_rad = parse_double_slice(line2, 17, 8) * deg2rad
  let ecc = parse_double_slice(line2, 26, 7) * 1.0e-7
  let argp_rad = parse_double_slice(line2, 34, 8) * deg2rad
  let mean_anom_rad = parse_double_slice(line2, 43, 8) * deg2rad
  let rev_day = parse_double_slice(line2, 52, 11)
  let mean_motion_rad_min = rev_day * two_pi / 1440.0
  Some({
    norad_id,
    epoch_year,
    epoch_day,
    bstar,
    incl_rad,
    raan_rad,
    ecc,
    argp_rad,
    mean_anom_rad,
    mean_motion_rad_min,
  })
}

///|
/// Classical Keplerian orbital elements (km, radians).
#derive(Eq, @debug.Debug)
pub(all) struct KeplerElements {
  a_km : Double
  ecc : Double
  incl_rad : Double
  raan_rad : Double
  argp_rad : Double
  nu_rad : Double
}

///|
/// Converts classical Keplerian elements to ECI `(pos_km, vel_km_s)`.
pub fn KeplerElements::to_state(
  self : KeplerElements,
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let p = self.a_km * (1.0 - self.ecc * self.ecc)
  let cnu = @math.cos(self.nu_rad)
  let snu = @math.sin(self.nu_rad)
  let r_pf = p / (1.0 + self.ecc * cnu)
  let v_scale = (mu_km3_s2 / p).sqrt()
  let rx = r_pf * cnu
  let ry = r_pf * snu
  let vx = -v_scale * snu
  let vy = v_scale * (self.ecc + cnu)
  let co = @math.cos(self.raan_rad)
  let so = @math.sin(self.raan_rad)
  let cw = @math.cos(self.argp_rad)
  let sw = @math.sin(self.argp_rad)
  let ci = @math.cos(self.incl_rad)
  let si = @math.sin(self.incl_rad)
  let r11 = co * cw - so * sw * ci
  let r12 = -co * sw - so * cw * ci
  let r21 = so * cw + co * sw * ci
  let r22 = -so * sw + co * cw * ci
  let r31 = sw * si
  let r32 = cw * si
  (
    (r11 * rx + r12 * ry, r21 * rx + r22 * ry, r31 * rx + r32 * ry),
    (r11 * vx + r12 * vy, r21 * vx + r22 * vy, r31 * vx + r32 * vy),
  )
}

///|
/// Near-Earth SGP4 secular + J2 short-period propagator initialized from a `Tle`.
pub struct Sgp4Propagator {
  tle : Tle
  a0_km : Double
  n0_rad_min : Double
  raan_dot : Double
  argp_dot : Double
  m_dot : Double
}

///|
/// Builds an `Sgp4Propagator` for the given `Tle`.
pub fn Sgp4Propagator::new(tle : Tle) -> Sgp4Propagator {
  let n_rad_s = tle.mean_motion_rad_min / 60.0
  let a0_km = @math.pow(mu_km3_s2 / (n_rad_s * n_rad_s), 1.0 / 3.0)
  let p = a0_km * (1.0 - tle.ecc * tle.ecc)
  let ratio = re_km / p
  let ci = @math.cos(tle.incl_rad)
  let j2_fac = 1.5 * j2_sgp4 * ratio * ratio
  let raan_dot = -j2_fac * tle.mean_motion_rad_min * ci
  let argp_dot = 0.5 * j2_fac * tle.mean_motion_rad_min * (5.0 * ci * ci - 1.0)
  let m_dot = tle.mean_motion_rad_min +
    0.5 *
    j2_fac *
    tle.mean_motion_rad_min *
    (1.0 - tle.ecc * tle.ecc).sqrt() *
    (3.0 * ci * ci - 1.0)
  {
    tle,
    a0_km,
    n0_rad_min: tle.mean_motion_rad_min,
    raan_dot,
    argp_dot,
    m_dot,
  }
}

///|
/// Propagates the satellite `tsince_min` minutes from epoch returning TEME/ECI
/// `(pos_km, vel_km_s)`.
pub fn Sgp4Propagator::propagate(
  self : Sgp4Propagator,
  tsince_min : Double,
) -> ((Double, Double, Double), (Double, Double, Double)) {
  let t = tsince_min
  let drag_decay = 1.0 - 1.5 * self.tle.bstar * self.n0_rad_min * t
  let a_factor = if drag_decay > 0.5 { drag_decay } else { 0.5 }
  let a_km = self.a0_km * a_factor * a_factor
  let ecc = self.tle.ecc
  let m = self.tle.mean_anom_rad + self.m_dot * t
  let raan = self.tle.raan_rad + self.raan_dot * t
  let argp = self.tle.argp_rad + self.argp_dot * t
  // Solve Kepler's equation E - e*sin(E) = M via Newton-Raphson
  let mut ea = m
  for _ in 0..<8 {
    let f = ea - ecc * @math.sin(ea) - m
    let fp = 1.0 - ecc * @math.cos(ea)
    let step = f / fp
    ea = ea - step
    if step.abs() < 1.0e-12 {
      break
    }
  }
  let se = @math.sin(ea)
  let ce = @math.cos(ea)
  let nu = @math.atan2((1.0 - ecc * ecc).sqrt() * se, ce - ecc)
  let ke : KeplerElements = {
    a_km,
    ecc,
    incl_rad: self.tle.incl_rad,
    raan_rad: raan,
    argp_rad: argp,
    nu_rad: nu,
  }
  ke.to_state()
}

///|
/// Computes ground-station look angles `(azimuth_rad, elevation_rad, range_km)`
/// to a satellite at `sat_ecef` from observer `obs`.
pub fn look_angles(sat_ecef : Ecef, obs : Geodetic) -> (Double, Double, Double) {
  let ned = ecef_to_ned(sat_ecef, obs)
  let horiz = (ned.n_m * ned.n_m + ned.e_m * ned.e_m).sqrt()
  let range_m = (horiz * horiz + ned.d_m * ned.d_m).sqrt()
  let az = @math.atan2(ned.e_m, ned.n_m)
  let el = @math.atan2(-ned.d_m, horiz)
  (az, el, range_m * 0.001)
}

///|
fn stumpff_c(z : Double) -> Double {
  if z > 1.0e-6 {
    (1.0 - @math.cos(z.sqrt())) / z
  } else if z < -1.0e-6 {
    (@math.cosh((-z).sqrt()) - 1.0) / -z
  } else {
    0.5 - z / 24.0
  }
}

///|
fn stumpff_s(z : Double) -> Double {
  if z > 1.0e-6 {
    let sz = z.sqrt()
    (sz - @math.sin(sz)) / (sz * sz * sz)
  } else if z < -1.0e-6 {
    let sz = (-z).sqrt()
    (@math.sinh(sz) - sz) / (sz * sz * sz)
  } else {
    1.0 / 6.0 - z / 120.0
  }
}

///|
/// Universal-variable prograde Lambert two-impulse transfer solver returning
/// `(v1_km_s, v2_km_s)` for positions `r1`, `r2` (km) and transfer time `tof_s`.
pub fn lambert_solve(
  r1 : (Double, Double, Double),
  r2 : (Double, Double, Double),
  tof_s : Double,
) -> ((Double, Double, Double), (Double, Double, Double))? {
  let r1n = (r1.0 * r1.0 + r1.1 * r1.1 + r1.2 * r1.2).sqrt()
  let r2n = (r2.0 * r2.0 + r2.1 * r2.1 + r2.2 * r2.2).sqrt()
  if r1n < 1.0 || r2n < 1.0 || tof_s <= 0.0 {
    return None
  }
  let dot = r1.0 * r2.0 + r1.1 * r2.1 + r1.2 * r2.2
  let cos_dnu = dot / (r1n * r2n)
  let c = if cos_dnu > 1.0 {
    1.0
  } else if cos_dnu < -1.0 {
    -1.0
  } else {
    cos_dnu
  }
  let cross_z = r1.0 * r2.1 - r1.1 * r2.0
  let dnu = if cross_z >= 0.0 {
    @math.acos(c)
  } else {
    6.283185307179586 - @math.acos(c)
  }
  let sin_dnu = @math.sin(dnu)
  if sin_dnu.abs() < 1.0e-9 {
    return None
  }
  let a = sin_dnu * (r1n * r2n / (1.0 - c)).sqrt()
  let mut z = 0.0
  for _ in 0..<40 {
    let sc = stumpff_c(z)
    let ss = stumpff_s(z)
    let y = r1n + r2n + a * (z * ss - 1.0) / sc.sqrt()
    if y < 0.0 {
      z = z + 0.5
      continue
    }
    let y_sc = (y / sc).sqrt()
    let f = y_sc * y_sc * y_sc * ss + a * y.sqrt() - mu_km3_s2.sqrt() * tof_s
    let df = if z.abs() > 1.0e-6 {
      y_sc *
      y_sc *
      y_sc *
      (1.0 / (2.0 * z) * (sc - 1.5 * ss / sc) + 0.75 * ss * ss / sc) +
      0.125 * a * (3.0 * ss * y.sqrt() / sc + a * (sc / y).sqrt())
    } else {
      let y0 = r1n + r2n - a / 0.7071067811865476
      0.025 * 1.4142135623730951 * y0 * y0.sqrt() +
      0.125 * a * (y0.sqrt() + a / (2.0 * y0).sqrt())
    }
    if df.abs() < 1.0e-12 {
      break
    }
    let dz = f / df
    z = z - dz
    if dz.abs() < 1.0e-9 {
      break
    }
  }
  let sc = stumpff_c(z)
  let ss = stumpff_s(z)
  let y = r1n + r2n + a * (z * ss - 1.0) / sc.sqrt()
  if y <= 0.0 {
    return None
  }
  let fg = 1.0 - y / r1n
  let gg = a * (y / mu_km3_s2).sqrt()
  let gd = 1.0 - y / r2n
  if gg.abs() < 1.0e-12 {
    return None
  }
  let v1 = (
    (r2.0 - fg * r1.0) / gg,
    (r2.1 - fg * r1.1) / gg,
    (r2.2 - fg * r1.2) / gg,
  )
  let v2 = (
    (gd * r2.0 - r1.0) / gg,
    (gd * r2.1 - r1.1) / gg,
    (gd * r2.2 - r1.2) / gg,
  )
  Some((v1, v2))
}
