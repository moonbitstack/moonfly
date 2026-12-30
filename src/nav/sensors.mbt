// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Open navigation sensor measurement trait, concrete asynchronous sensor
// kernels (GNSS w/ lever arm, baro, IGRF mag, airspeed, optical flow/range),
// and Mahalanobis chi-squared innovation gating for fault isolation.

///|
/// Per-channel sensor fault status flags set by innovation gating.
#derive(Eq, @debug.Debug)
pub(all) struct SensorFaultFlags {
  mut gnss_rejected : Bool
  mut baro_rejected : Bool
  mut mag_rejected : Bool
  mut airspeed_rejected : Bool
  mut flow_rejected : Bool
  mut custom_rejected : Bool
  mut reject_count : Int32
}

///|
/// Returns clean fault flags with zero rejections.
pub fn SensorFaultFlags::clean() -> SensorFaultFlags {
  {
    gnss_rejected: false,
    baro_rejected: false,
    mag_rejected: false,
    airspeed_rejected: false,
    flow_rejected: false,
    custom_rejected: false,
    reject_count: 0,
  }
}

///|
/// Mahalanobis chi-squared innovation gate returning `true` when measurement
/// residual `innov` with innovation covariance `s` is statistically consistent.
pub fn chi2_gate_pass(
  innov : @moonvec.NDArray,
  s_inv : @moonvec.NDArray,
  threshold : Double,
) -> (Bool, Double) {
  let s_inv_r = @spec.mapply(s_inv, innov)
  let m = @spec.vlen(innov)
  let mut d2 = 0.0
  for i in 0..<m {
    d2 = d2 + @spec.vget(innov, i) * @spec.vget(s_inv_r, i)
  }
  (d2 <= threshold, d2)
}

///|
/// Open sensor measurement contract enabling custom onboard sensors (UWB, DVL,
/// star tracker) to fuse into `InsEkf::fuse` with automatic chi-squared gating.
pub(open) trait NavMeasurement {
  fn channel_name(Self) -> String
  fn innovation_and_jacobian(Self, InsEkf) -> (
    @moonvec.NDArray,
    @moonvec.NDArray,
    @moonvec.NDArray,
  )
  fn gate_threshold(Self) -> Double
}

///|
/// GNSS 3D position (+ optional lever-arm offset) measurement in local frame.
pub struct GnssMeasurement {
  pos : (Double, Double, Double)
  lever_arm_b : (Double, Double, Double)
  variance : Double
  chi2_limit : Double
}

///|
/// Constructs a `GnssMeasurement` with default 99.9% 3-DoF chi-squared gate `16.27`.
pub fn GnssMeasurement::new(
  pos : (Double, Double, Double),
  lever_arm_b~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  variance~ : Double = 0.25,
  chi2_limit~ : Double = 16.27,
) -> GnssMeasurement {
  { pos, lever_arm_b, variance, chi2_limit, }
}

///|
pub impl NavMeasurement for GnssMeasurement with fn channel_name(_self) {
  "gnss"
}

///|
pub impl NavMeasurement for GnssMeasurement with fn innovation_and_jacobian(
  self,
  ekf,
) {
  let (lx, ly, lz) = ekf.rot.act(
    self.lever_arm_b.0,
    self.lever_arm_b.1,
    self.lever_arm_b.2,
  )
  let h = @spec.mzeros(3, 15)
  @spec.mset(h, 0, 0, 1.0)
  @spec.mset(h, 1, 1, 1.0)
  @spec.mset(h, 2, 2, 1.0)
  let r = @spec.mscale(@spec.meye(3), self.variance)
  let innov = @spec.vof([
    self.pos.0 - (ekf.pos.0 + lx),
    self.pos.1 - (ekf.pos.1 + ly),
    self.pos.2 - (ekf.pos.2 + lz),
  ])
  (innov, h, r)
}

///|
pub impl NavMeasurement for GnssMeasurement with fn gate_threshold(self) {
  self.chi2_limit
}

///|
/// Barometric altitude measurement (`z` coordinate in local ENU frame).
pub struct BaroMeasurement {
  alt_m : Double
  variance : Double
  chi2_limit : Double
}

///|
/// Constructs a `BaroMeasurement` with default 1-DoF chi-squared gate `10.83`.
pub fn BaroMeasurement::new(
  alt_m : Double,
  variance~ : Double = 0.5,
  chi2_limit~ : Double = 10.83,
) -> BaroMeasurement {
  { alt_m, variance, chi2_limit, }
}

///|
pub impl NavMeasurement for BaroMeasurement with fn channel_name(_self) {
  "baro"
}

///|
pub impl NavMeasurement for BaroMeasurement with fn innovation_and_jacobian(
  self,
  ekf,
) {
  let h = @spec.mzeros(1, 15)
  @spec.mset(h, 0, 2, 1.0)
  let r = @spec.mscale(@spec.meye(1), self.variance)
  let innov = @spec.vof([self.alt_m - ekf.pos.2])
  (innov, h, r)
}

///|
pub impl NavMeasurement for BaroMeasurement with fn gate_threshold(self) {
  self.chi2_limit
}

///|
/// 3-axis magnetometer body-frame measurement referenced against world field `ref_world`.
pub struct MagMeasurement {
  meas_body : (Double, Double, Double)
  ref_world : (Double, Double, Double)
  variance : Double
  chi2_limit : Double
}

///|
/// Constructs a `MagMeasurement`.
pub fn MagMeasurement::new(
  meas_body : (Double, Double, Double),
  ref_world : (Double, Double, Double),
  variance~ : Double = 0.04,
  chi2_limit~ : Double = 16.27,
) -> MagMeasurement {
  { meas_body, ref_world, variance, chi2_limit, }
}

///|
pub impl NavMeasurement for MagMeasurement with fn channel_name(_self) {
  "mag"
}

///|
pub impl NavMeasurement for MagMeasurement with fn innovation_and_jacobian(
  self,
  ekf,
) {
  let (bx, by, bz) = ekf.rot
    .inverse()
    .act(self.ref_world.0, self.ref_world.1, self.ref_world.2)
  let innov = @spec.vof([
    self.meas_body.0 - bx,
    self.meas_body.1 - by,
    self.meas_body.2 - bz,
  ])
  // d(R^T b_ref)/d(theta) = [b_pred]_x
  let h = @spec.mzeros(3, 15)
  @spec.mset(h, 0, 7, -bz)
  @spec.mset(h, 0, 8, by)
  @spec.mset(h, 1, 6, bz)
  @spec.mset(h, 1, 8, -bx)
  @spec.mset(h, 2, 6, -by)
  @spec.mset(h, 2, 7, bx)
  let r = @spec.mscale(@spec.meye(3), self.variance)
  (innov, h, r)
}

///|
pub impl NavMeasurement for MagMeasurement with fn gate_threshold(self) {
  self.chi2_limit
}

///|
/// Pitot true airspeed scalar measurement assuming ambient wind `wind_world`.
pub struct AirspeedMeasurement {
  airspeed_m_s : Double
  wind_world : (Double, Double, Double)
  variance : Double
  chi2_limit : Double
}

///|
/// Constructs an `AirspeedMeasurement`.
pub fn AirspeedMeasurement::new(
  airspeed_m_s : Double,
  wind_world~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  variance~ : Double = 0.4,
  chi2_limit~ : Double = 10.83,
) -> AirspeedMeasurement {
  { airspeed_m_s, wind_world, variance, chi2_limit, }
}

///|
pub impl NavMeasurement for AirspeedMeasurement with fn channel_name(_self) {
  "airspeed"
}

///|
pub impl NavMeasurement for AirspeedMeasurement with fn innovation_and_jacobian(
  self,
  ekf,
) {
  let vx = ekf.vel.0 - self.wind_world.0
  let vy = ekf.vel.1 - self.wind_world.1
  let vz = ekf.vel.2 - self.wind_world.2
  let v_pred = (vx * vx + vy * vy + vz * vz).sqrt()
  let v_safe = if v_pred > 1.0e-3 { v_pred } else { 1.0e-3 }
  let h = @spec.mzeros(1, 15)
  @spec.mset(h, 0, 3, vx / v_safe)
  @spec.mset(h, 0, 4, vy / v_safe)
  @spec.mset(h, 0, 5, vz / v_safe)
  let r = @spec.mscale(@spec.meye(1), self.variance)
  let innov = @spec.vof([self.airspeed_m_s - v_pred])
  (innov, h, r)
}

///|
pub impl NavMeasurement for AirspeedMeasurement with fn gate_threshold(self) {
  self.chi2_limit
}

///|
/// Optical-flow / laser-rangefinder ground-velocity + height-above-ground measurement.
pub struct OpticalFlowMeasurement {
  vx_m_s : Double
  vy_m_s : Double
  hag_m : Double
  variance : Double
  chi2_limit : Double
}

///|
/// Constructs an `OpticalFlowMeasurement`.
pub fn OpticalFlowMeasurement::new(
  vx_m_s : Double,
  vy_m_s : Double,
  hag_m : Double,
  variance~ : Double = 0.2,
  chi2_limit~ : Double = 16.27,
) -> OpticalFlowMeasurement {
  { vx_m_s, vy_m_s, hag_m, variance, chi2_limit, }
}

///|
pub impl NavMeasurement for OpticalFlowMeasurement with fn channel_name(_self) {
  "flow"
}

///|
pub impl NavMeasurement for OpticalFlowMeasurement with fn innovation_and_jacobian(
  self,
  ekf,
) {
  let h = @spec.mzeros(3, 15)
  @spec.mset(h, 0, 3, 1.0)
  @spec.mset(h, 1, 4, 1.0)
  @spec.mset(h, 2, 2, 1.0)
  let r = @spec.mscale(@spec.meye(3), self.variance)
  let innov = @spec.vof([
    self.vx_m_s - ekf.vel.0,
    self.vy_m_s - ekf.vel.1,
    self.hag_m - ekf.pos.2,
  ])
  (innov, h, r)
}

///|
pub impl NavMeasurement for OpticalFlowMeasurement with fn gate_threshold(self) {
  self.chi2_limit
}
