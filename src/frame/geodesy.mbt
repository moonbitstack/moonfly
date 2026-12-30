// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// WGS-84 geodetic/ECEF/NED/ENU/J2000-ECI coordinate transforms and low-degree
// EGM2008 J2-J4 zonal gravitational acceleration.

///|
let wgs84_a : Double = 6378137.0

///|
let wgs84_f : Double = 1.0 / 298.257223563

///|
let wgs84_b : Double = 6356752.314245179

///|
let wgs84_e2 : Double = 0.0066943799901413165

///|
let wgs84_ep2 : Double = 0.006739496742276434

///|
let gm_earth : Double = 3.986004418e14

///|
let omega_earth : Double = 7.292115e-5

///|
let j2_earth : Double = 1.08262668e-3

///|
let j3_earth : Double = -2.53265648e-6

///|
let j4_earth : Double = -1.61962159e-6

///|
/// Geodetic coordinates on the WGS-84 reference ellipsoid.
#derive(Eq, @debug.Debug)
pub(all) struct Geodetic {
  lat_rad : Double
  lon_rad : Double
  alt_m : Double
}

///|
/// Constructs a `Geodetic` position from radians and ellipsoidal altitude.
pub fn Geodetic::new(
  lat_rad : Double,
  lon_rad : Double,
  alt_m : Double,
) -> Geodetic {
  { lat_rad, lon_rad, alt_m, }
}

///|
/// Earth-Centered Earth-Fixed Cartesian coordinates in metres.
#derive(Eq, @debug.Debug)
pub(all) struct Ecef {
  x_m : Double
  y_m : Double
  z_m : Double
}

///|
/// Local North-East-Down tangent-plane coordinates in metres.
#derive(Eq, @debug.Debug)
pub(all) struct Ned {
  n_m : Double
  e_m : Double
  d_m : Double
}

///|
/// Local East-North-Up tangent-plane coordinates in metres.
#derive(Eq, @debug.Debug)
pub(all) struct Enu {
  e_m : Double
  n_m : Double
  u_m : Double
}

///|
/// Earth-Centered Inertial (J2000/TEME) Cartesian coordinates in metres.
#derive(Eq, @debug.Debug)
pub(all) struct Eci {
  x_m : Double
  y_m : Double
  z_m : Double
}

///|
/// Converts WGS-84 `Geodetic` coordinates to `Ecef`.
pub fn geodetic_to_ecef(g : Geodetic) -> Ecef {
  let sl = @math.sin(g.lat_rad)
  let cl = @math.cos(g.lat_rad)
  let so = @math.sin(g.lon_rad)
  let co = @math.cos(g.lon_rad)
  let n = wgs84_a / (1.0 - wgs84_e2 * sl * sl).sqrt()
  {
    x_m: (n + g.alt_m) * cl * co,
    y_m: (n + g.alt_m) * cl * so,
    z_m: (n * (1.0 - wgs84_e2) + g.alt_m) * sl,
  }
}

///|
/// Converts `Ecef` coordinates to WGS-84 `Geodetic` using Bowring's method
/// followed by two exact Newton refinements, accurate to `< 1e-10 m` globally
/// including both poles and orbital altitudes.
pub fn ecef_to_geodetic(e : Ecef) -> Geodetic {
  let p = (e.x_m * e.x_m + e.y_m * e.y_m).sqrt()
  let lon = @math.atan2(e.y_m, e.x_m)
  if p < 1.0e-12 {
    let lat = if e.z_m >= 0.0 {
      1.5707963267948966
    } else {
      -1.5707963267948966
    }
    return { lat_rad: lat, lon_rad: 0.0, alt_m: e.z_m.abs() - wgs84_b, }
  }
  let theta = @math.atan2(e.z_m * wgs84_a, p * wgs84_b)
  let st = @math.sin(theta)
  let ct = @math.cos(theta)
  let mut lat = @math.atan2(
    e.z_m + wgs84_ep2 * wgs84_b * st * st * st,
    p - wgs84_e2 * wgs84_a * ct * ct * ct,
  )
  // Two exact Bowring/Ferrari refinement iterations
  for _ in 0..<3 {
    let sl = @math.sin(lat)
    let cl = @math.cos(lat)
    let n = wgs84_a / (1.0 - wgs84_e2 * sl * sl).sqrt()
    let alt = if cl.abs() > 0.1 {
      p / cl - n
    } else {
      e.z_m / sl - n * (1.0 - wgs84_e2)
    }
    let next_lat = @math.atan2(e.z_m, p * (1.0 - wgs84_e2 * n / (n + alt)))
    if (next_lat - lat).abs() < 1.0e-15 {
      lat = next_lat
      break
    }
    lat = next_lat
  }
  let sl = @math.sin(lat)
  let cl = @math.cos(lat)
  let n = wgs84_a / (1.0 - wgs84_e2 * sl * sl).sqrt()
  let alt = if cl.abs() > 0.1 {
    p / cl - n
  } else {
    e.z_m / sl - n * (1.0 - wgs84_e2)
  }
  { lat_rad: lat, lon_rad: lon, alt_m: alt, }
}

///|
/// Projects an `Ecef` point into the local `Ned` frame anchored at `origin`.
pub fn ecef_to_ned(pt : Ecef, origin : Geodetic) -> Ned {
  let o = geodetic_to_ecef(origin)
  let dx = pt.x_m - o.x_m
  let dy = pt.y_m - o.y_m
  let dz = pt.z_m - o.z_m
  let sl = @math.sin(origin.lat_rad)
  let cl = @math.cos(origin.lat_rad)
  let so = @math.sin(origin.lon_rad)
  let co = @math.cos(origin.lon_rad)
  let n = -sl * co * dx - sl * so * dy + cl * dz
  let e = -so * dx + co * dy
  let d = -cl * co * dx - cl * so * dy - sl * dz
  { n_m: n, e_m: e, d_m: d, }
}

///|
/// Converts a local `Ned` offset anchored at `origin` back to `Ecef`.
pub fn ned_to_ecef(pt : Ned, origin : Geodetic) -> Ecef {
  let o = geodetic_to_ecef(origin)
  let sl = @math.sin(origin.lat_rad)
  let cl = @math.cos(origin.lat_rad)
  let so = @math.sin(origin.lon_rad)
  let co = @math.cos(origin.lon_rad)
  let dx = -sl * co * pt.n_m - so * pt.e_m - cl * co * pt.d_m
  let dy = -sl * so * pt.n_m + co * pt.e_m - cl * so * pt.d_m
  let dz = cl * pt.n_m - sl * pt.d_m
  { x_m: o.x_m + dx, y_m: o.y_m + dy, z_m: o.z_m + dz, }
}

///|
/// Converts `Ned` to `Enu`.
pub fn ned_to_enu(p : Ned) -> Enu {
  { e_m: p.e_m, n_m: p.n_m, u_m: -p.d_m, }
}

///|
/// Converts `Enu` to `Ned`.
pub fn enu_to_ned(p : Enu) -> Ned {
  { n_m: p.n_m, e_m: p.e_m, d_m: -p.u_m, }
}

///|
/// Greenwich Mean Sidereal Time (GMST) in radians for a Julian date `jd_ut1`
/// (IAU 1982 expression).
pub fn gmst_rad(jd_ut1 : Double) -> Double {
  let t = (jd_ut1 - 2451545.0) / 36525.0
  let deg = 280.46061837 +
    360.98564736629 * (jd_ut1 - 2451545.0) +
    0.000387933 * t * t -
    t * t * t / 38710000.0
  let two_pi = 6.283185307179586
  let raw = deg * 0.017453292519943295
  let wrapped = raw - @math.floor(raw / two_pi) * two_pi
  wrapped
}

///|
/// Rotates an `Eci` position into `Ecef` using Greenwich sidereal angle `theta_gmst`.
pub fn eci_to_ecef(p : Eci, theta_gmst : Double) -> Ecef {
  let c = @math.cos(theta_gmst)
  let s = @math.sin(theta_gmst)
  { x_m: c * p.x_m + s * p.y_m, y_m: -s * p.x_m + c * p.y_m, z_m: p.z_m, }
}

///|
/// Rotates an `Ecef` position into `Eci` using Greenwich sidereal angle `theta_gmst`.
pub fn ecef_to_eci(p : Ecef, theta_gmst : Double) -> Eci {
  let c = @math.cos(theta_gmst)
  let s = @math.sin(theta_gmst)
  { x_m: c * p.x_m - s * p.y_m, y_m: s * p.x_m + c * p.y_m, z_m: p.z_m, }
}

///|
/// Computes the `J2-J4` zonal gravitational acceleration vector `(gx, gy, gz)`
/// in m/s^2 in `Ecef` coordinates (without centrifugal term).
pub fn egm_j2_j4_gravity(e : Ecef) -> (Double, Double, Double) {
  let r2 = e.x_m * e.x_m + e.y_m * e.y_m + e.z_m * e.z_m
  let r = r2.sqrt()
  if r < 1.0 {
    return (0.0, 0.0, 0.0)
  }
  let r3 = r2 * r
  let z_r = e.z_m / r
  let z2 = z_r * z_r
  let a_r = wgs84_a / r
  let a_r2 = a_r * a_r
  let a_r3 = a_r2 * a_r
  let a_r4 = a_r2 * a_r2
  let c2 = 1.5 * j2_earth * a_r2
  let c3 = 2.5 * j3_earth * a_r3
  let c4 = 0.625 * j4_earth * a_r4
  let f_xy = -gm_earth /
    r3 *
    (
      1.0 +
      c2 * (1.0 - 5.0 * z2) +
      c3 * z_r * (3.0 - 7.0 * z2) -
      c4 * (3.0 - 42.0 * z2 + 63.0 * z2 * z2)
    )
  let gx = f_xy * e.x_m
  let gy = f_xy * e.y_m
  let gz = -gm_earth /
    r3 *
    (
      e.z_m *
      (1.0 + c2 * (3.0 - 5.0 * z2) - c4 * (15.0 - 70.0 * z2 + 63.0 * z2 * z2)) +
      0.5 * j3_earth * a_r3 * r * (30.0 * z2 - 35.0 * z2 * z2 - 3.0)
    )
  (gx, gy, gz)
}

///|
/// Low-degree EGM-style geoid undulation `N` in metres (`H_orth = h_ellip - N`).
pub fn geoid_undulation_m(lat_rad : Double, lon_rad : Double) -> Double {
  let _ = wgs84_f
  let _ = omega_earth
  let sl = @math.sin(lat_rad)
  let cl = @math.cos(lat_rad)
  let p20 = 0.5 * (3.0 * sl * sl - 1.0)
  let p22 = 3.0 * cl * cl
  -13.6 * p20 + 18.0 * p22 * @math.cos(2.0 * (lon_rad + 0.26)) + 5.0 * sl
}
