// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// IGRF-style spherical harmonic geomagnetic reference field (Schmidt
// semi-normalized associated Legendre recursion, degree 1..4).

///|
/// Geomagnetic field vector and angles in local `NED` frame (nanotesla, radians).
#derive(Eq, @debug.Debug)
pub(all) struct MagField {
  bn_nt : Double
  be_nt : Double
  bd_nt : Double
  horiz_nt : Double
  total_nt : Double
  decl_rad : Double
  incl_rad : Double
}

///|
/// Spherical-harmonic geomagnetic reference model anchored at `epoch_year`.
pub struct IgrfModel {
  epoch_year : Double
  max_deg : Int32
  g : Array[Array[Double]]
  h : Array[Array[Double]]
  sv_g : Array[Array[Double]]
  sv_h : Array[Array[Double]]
}

///|
/// Builds the default IGRF-14 (2025.0 epoch) degree-4 main-field and secular
/// variation model suitable for global heading & ES-EKF magnetic referencing.
pub fn IgrfModel::new() -> IgrfModel {
  let g : Array[Array[Double]] = [
    [0.0],
    [0.0, -29351.8, -1410.8],
    [0.0, -2556.6, 2951.1, 1649.3],
    [0.0, 1361.0, -2404.1, 1243.8, 453.6],
    [0.0, 895.0, 799.5, 55.7, -281.1, 12.1],
  ]
  let h : Array[Array[Double]] = [
    [0.0],
    [0.0, 0.0, 4545.4],
    [0.0, 0.0, -3133.6, -815.1],
    [0.0, 0.0, -56.6, 237.5, -549.5],
    [0.0, 0.0, 278.6, -133.9, 212.0, -375.6],
  ]
  let sv_g : Array[Array[Double]] = [
    [0.0],
    [0.0, 12.0, 9.7],
    [0.0, -11.6, -5.2, -8.0],
    [0.0, -1.3, -4.2, 0.4, -15.6],
    [0.0, -1.6, -2.4, -6.0, 5.6, -7.0],
  ]
  let sv_h : Array[Array[Double]] = [
    [0.0],
    [0.0, 0.0, -21.5],
    [0.0, 0.0, -27.7, -12.1],
    [0.0, 0.0, 4.0, -0.3, -4.1],
    [0.0, 0.0, -1.1, 4.1, 1.6, -4.4],
  ]
  { epoch_year: 2025.0, max_deg: 4, g, h, sv_g, sv_h, }
}

///|
/// Evaluates the geomagnetic field at WGS-84 `pos` and decimal `year`.
pub fn IgrfModel::field(
  self : IgrfModel,
  pos : Geodetic,
  year : Double,
) -> MagField {
  let a_ref = 6371200.0
  let ecef = geodetic_to_ecef(pos)
  let r = (ecef.x_m * ecef.x_m + ecef.y_m * ecef.y_m + ecef.z_m * ecef.z_m).sqrt()
  let r_safe = if r > 1.0 { r } else { a_ref }
  // Geocentric latitude and colatitude
  let sin_gc = ecef.z_m / r_safe
  let gc_lat = @math.asin(
    if sin_gc > 1.0 {
      1.0
    } else if sin_gc < -1.0 {
      -1.0
    } else {
      sin_gc
    },
  )
  let theta = 1.5707963267948966 - gc_lat
  let ct = @math.cos(theta)
  let st = @math.sin(theta)
  let st_safe = if st.abs() > 1.0e-8 { st } else { 1.0e-8 }
  let dt = year - self.epoch_year
  let nmax = self.max_deg.to_int()
  // Schmidt semi-normalized associated Legendre polynomials P_n^m and dP/dtheta
  let p : Array[Array[Double]] = []
  let dp : Array[Array[Double]] = []
  for n in 0..<=nmax {
    p.push(Array::make(n + 1, 0.0))
    dp.push(Array::make(n + 1, 0.0))
  }
  p[0][0] = 1.0
  dp[0][0] = 0.0
  for n in 1..<=nmax {
    let nf = n.to_double()
    for m in 0..<=n {
      if n == m {
        let sfac = if n == 1 {
          1.0
        } else {
          ((2.0 * nf - 1.0) / (2.0 * nf)).sqrt()
        }
        p[n][n] = sfac * st * p[n - 1][n - 1]
        dp[n][n] = sfac * (ct * p[n - 1][n - 1] + st * dp[n - 1][n - 1])
      } else {
        let mf = m.to_double()
        let denom = (nf * nf - mf * mf).sqrt()
        let c1 = (2.0 * nf - 1.0) / denom
        let c2 = if n >= 2 && m <= n - 2 {
          ((nf - 1.0) * (nf - 1.0) - mf * mf).sqrt() / denom
        } else {
          0.0
        }
        p[n][m] = c1 * ct * p[n - 1][m] -
          (if n >= 2 && m <= n - 2 { c2 * p[n - 2][m] } else { 0.0 })
        dp[n][m] = c1 * (ct * dp[n - 1][m] - st * p[n - 1][m]) -
          (if n >= 2 && m <= n - 2 { c2 * dp[n - 2][m] } else { 0.0 })
      }
    }
  }
  let mut br = 0.0
  let mut bt = 0.0
  let mut bp = 0.0
  let a_r = a_ref / r_safe
  let mut pow_ar = a_r * a_r
  for n in 1..<=nmax {
    pow_ar = pow_ar * a_r
    let nf = n.to_double()
    for m in 0..<=n {
      let gnm = self.g[n][m] + dt * self.sv_g[n][m]
      let hnm = self.h[n][m] + dt * self.sv_h[n][m]
      let mf = m.to_double()
      let cm = @math.cos(mf * pos.lon_rad)
      let sm = @math.sin(mf * pos.lon_rad)
      let comb = gnm * cm + hnm * sm
      br = br + pow_ar * (nf + 1.0) * comb * p[n][m]
      bt = bt - pow_ar * comb * dp[n][m]
      bp = bp - pow_ar * mf * (-gnm * sm + hnm * cm) * p[n][m] / st_safe
    }
  }
  // Rotate geocentric spherical (B_north = -B_theta, B_east = B_phi, B_down = -B_r)
  // into geodetic NED.
  let psi = gc_lat - pos.lat_rad
  let cpsi = @math.cos(psi)
  let spsi = @math.sin(psi)
  let bn = -bt * cpsi - br * spsi
  let be = bp
  let bd = bt * spsi - br * cpsi
  let horiz = (bn * bn + be * be).sqrt()
  let total = (horiz * horiz + bd * bd).sqrt()
  let decl = @math.atan2(be, bn)
  let incl = @math.atan2(bd, horiz)
  {
    bn_nt: bn,
    be_nt: be,
    bd_nt: bd,
    horiz_nt: horiz,
    total_nt: total,
    decl_rad: decl,
    incl_rad: incl,
  }
}
