// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Autonomous flight mission state machine (`Takeoff`, `Waypoint`, `Loiter`,
// `Rtl`, `Land`) with crosswind-compensated heading correction.

///|
/// High-level autonomous flight mission phase.
#derive(Eq, @debug.Debug)
pub(all) enum MissionPhase {
  Preflight
  Takeoff
  Waypoint
  Loiter
  Rtl
  Land
  Complete
}

///|
/// 3D navigation waypoint in local ENU coordinates.
#derive(Eq, @debug.Debug)
pub(all) struct Waypoint {
  x_m : Double
  y_m : Double
  z_m : Double
  accept_radius_m : Double
}

///|
/// Constructs a `Waypoint`.
pub fn Waypoint::new(
  x_m : Double,
  y_m : Double,
  z_m : Double,
  accept_radius_m~ : Double = 5.0,
) -> Waypoint {
  { x_m, y_m, z_m, accept_radius_m, }
}

///|
/// Polygon geofence (inclusion or exclusion zone) in local ENU XY coordinates.
#derive(Eq, @debug.Debug)
pub(all) struct GeoFence {
  vertices : Array[(Double, Double)]
  is_inclusion : Bool
}

///|
/// Constructs a `GeoFence` polygon.
pub fn GeoFence::new(
  vertices : Array[(Double, Double)],
  is_inclusion~ : Bool = true,
) -> GeoFence {
  { vertices, is_inclusion, }
}

///|
/// Ray-casting point-in-polygon check returning `true` if `(x, y)` lies inside.
pub fn GeoFence::point_inside(self : GeoFence, x : Double, y : Double) -> Bool {
  let n = self.vertices.length()
  if n < 3 {
    return false
  }
  let mut inside = false
  let mut j = n - 1
  for i in 0..<n {
    let (xi, yi) = self.vertices[i]
    let (xj, yj) = self.vertices[j]
    let crosses = (yi > y) != (yj > y) &&
      x < (xj - xi) * (y - yi) / (yj - yi + 1.0e-15) + xi
    if crosses {
      inside = !inside
    }
    j = i
  }
  inside
}

///|
/// Returns `true` if `(x, y)` violates this geofence (outside an inclusion
/// zone or inside an exclusion keep-out zone).
pub fn GeoFence::is_violated(self : GeoFence, x : Double, y : Double) -> Bool {
  let inside = self.point_inside(x, y)
  if self.is_inclusion {
    !inside
  } else {
    inside
  }
}

///|
/// Emergency rally point coordinate for geofence/failsafe diversion.
#derive(Eq, @debug.Debug)
pub(all) struct RallyPoint {
  x_m : Double
  y_m : Double
  z_m : Double
}

///|
/// Constructs a `RallyPoint`.
pub fn RallyPoint::new(x_m : Double, y_m : Double, z_m : Double) -> RallyPoint {
  { x_m, y_m, z_m, }
}

///|
/// Computes the nearest rally point to `pos`, falling back to `home`.
pub fn nearest_rally(
  pos : (Double, Double, Double),
  home : (Double, Double, Double),
  rallies : Array[RallyPoint],
) -> (Double, Double, Double) {
  let mut best = home
  let mut best_d2 = (pos.0 - home.0) * (pos.0 - home.0) +
    (pos.1 - home.1) * (pos.1 - home.1)
  for rp in rallies {
    let d2 = (pos.0 - rp.x_m) * (pos.0 - rp.x_m) +
      (pos.1 - rp.y_m) * (pos.1 - rp.y_m)
    if d2 < best_d2 {
      best_d2 = d2
      best = (rp.x_m, rp.y_m, rp.z_m)
    }
  }
  best
}

///|
/// Computes true tangent wind-corrected circular loiter heading and centripetal
/// lateral acceleration `(heading_rad, a_lat_m_s2)` around `center` at `radius_m`.
pub fn loiter_guidance(
  pos : (Double, Double),
  center : (Double, Double),
  radius_m : Double,
  wind : (Double, Double),
  airspeed_m_s : Double,
  clockwise~ : Bool = true,
) -> (Double, Double) {
  let rx = pos.0 - center.0
  let ry = pos.1 - center.1
  let dist = (rx * rx + ry * ry).sqrt()
  let dir = if clockwise { -1.0 } else { 1.0 }
  let r_safe = if radius_m > 1.0 { radius_m } else { 1.0 }
  // Radial angle from center to aircraft and unit tangent vector
  let phi = @math.atan2(ry, rx)
  let rad_err = dist - r_safe
  let corr = @math.atan2(rad_err, r_safe)
  let tang_angle = phi + dir * (1.5707963267948966 - clamp(corr, -1.0, 1.0))
  let target_pt = (
    pos.0 + r_safe * @math.cos(tang_angle),
    pos.1 + r_safe * @math.sin(tang_angle),
  )
  let heading = wind_corrected_heading(pos, target_pt, wind, airspeed_m_s)
  let a_lat = dir * airspeed_m_s * airspeed_m_s / r_safe
  (heading, a_lat)
}

///|
/// Exponential fixed-wing landing flare sink-rate command (negative = descending).
pub fn flare_sink_rate(
  agl_m : Double,
  flare_alt_m~ : Double = 5.0,
  approach_sink_m_s~ : Double = 2.0,
  touchdown_sink_m_s~ : Double = 0.4,
) -> Double {
  if agl_m >= flare_alt_m || flare_alt_m <= 0.1 {
    return -approach_sink_m_s
  }
  let h = if agl_m > 0.0 { agl_m } else { 0.0 }
  let ratio = h / flare_alt_m
  -(touchdown_sink_m_s +
  (approach_sink_m_s - touchdown_sink_m_s) * ratio * ratio)
}

///|
/// Stateful mission runner stepping through takeoff, waypoint list, loiter,
/// return-to-launch (with polygon `GeoFence` and `RallyPoint` diversion), and landing.
pub struct MissionRunner {
  home : (Double, Double, Double)
  takeoff_alt_m : Double
  waypoints : Array[Waypoint]
  mut phase : MissionPhase
  mut wp_idx : Int32
  fence_radius_m : Double
  fences : Array[GeoFence]
  rallies : Array[RallyPoint]
  loiter_radius_m : Double
}

///|
/// Creates a `MissionRunner` ready for launch from `home`.
pub fn MissionRunner::new(
  waypoints : Array[Waypoint],
  home~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  takeoff_alt_m~ : Double = 20.0,
  fence_radius_m~ : Double = 500.0,
  fences~ : Array[GeoFence] = [],
  rallies~ : Array[RallyPoint] = [],
  loiter_radius_m~ : Double = 30.0,
) -> MissionRunner {
  {
    home,
    takeoff_alt_m,
    waypoints,
    phase: Preflight,
    wp_idx: 0,
    fence_radius_m,
    fences,
    rallies,
    loiter_radius_m,
  }
}

///|
/// Arms and launches the mission into `Takeoff`.
pub fn MissionRunner::arm_and_launch(self : MissionRunner) -> Unit {
  self.phase = Takeoff
}

///|
/// Computes wind-corrected ground-track heading angle targeting `dst` from `pos`
/// under ambient wind `(wind_x, wind_y)` at airspeed `airspeed`.
pub fn wind_corrected_heading(
  pos : (Double, Double),
  dst : (Double, Double),
  wind : (Double, Double),
  airspeed : Double,
) -> Double {
  let track = @math.atan2(dst.1 - pos.1, dst.0 - pos.0)
  if airspeed <= 0.1 {
    return track
  }
  let cross_wind = -wind.0 * @math.sin(track) + wind.1 * @math.cos(track)
  let ratio = clamp(cross_wind / airspeed, -0.95, 0.95)
  track - @math.asin(ratio)
}

///|
/// Advances the mission state machine given current ENU position and returns
/// the active `(phase, target_xyz)`. Checks circular and polygon `GeoFence`
/// boundaries and diverts to the nearest `RallyPoint` on violation.
pub fn MissionRunner::update(
  self : MissionRunner,
  pos : (Double, Double, Double),
) -> (MissionPhase, (Double, Double, Double)) {
  let dx_h = pos.0 - self.home.0
  let dy_h = pos.1 - self.home.1
  let mut fence_hit = (dx_h * dx_h + dy_h * dy_h).sqrt() > self.fence_radius_m
  if !fence_hit {
    for gf in self.fences {
      if gf.is_violated(pos.0, pos.1) {
        fence_hit = true
        break
      }
    }
  }
  if fence_hit &&
    self.phase != Rtl &&
    self.phase != Land &&
    self.phase != Complete {
    self.phase = Rtl
  }
  match self.phase {
    Preflight => (Preflight, self.home)
    Takeoff =>
      if pos.2 >= self.takeoff_alt_m - 1.0 {
        self.phase = if self.waypoints.is_empty() { Loiter } else { Waypoint }
        (self.phase, self.target_pos())
      } else {
        (Takeoff, (self.home.0, self.home.1, self.takeoff_alt_m))
      }
    Waypoint => {
      let wp = self.waypoints[self.wp_idx.to_int()]
      let dx = pos.0 - wp.x_m
      let dy = pos.1 - wp.y_m
      let dz = pos.2 - wp.z_m
      if (dx * dx + dy * dy + dz * dz).sqrt() <= wp.accept_radius_m {
        self.wp_idx = self.wp_idx + 1
        if self.wp_idx >= self.waypoints.length() {
          self.phase = Rtl
        }
      }
      (self.phase, self.target_pos())
    }
    Loiter => {
      // Return tangent lookahead point on the circular loiter orbit
      let rx = pos.0 - self.home.0
      let ry = pos.1 - self.home.1
      let ang = @math.atan2(ry, rx) - 0.5
      let tx = self.home.0 + self.loiter_radius_m * @math.cos(ang)
      let ty = self.home.1 + self.loiter_radius_m * @math.sin(ang)
      (Loiter, (tx, ty, self.takeoff_alt_m))
    }
    Rtl => {
      let dst = nearest_rally(pos, self.home, self.rallies)
      let ddx = pos.0 - dst.0
      let ddy = pos.1 - dst.1
      if (ddx * ddx + ddy * ddy).sqrt() <= 3.0 {
        self.phase = Land
      }
      (self.phase, (dst.0, dst.1, self.takeoff_alt_m))
    }
    Land => {
      let dst = nearest_rally(pos, self.home, self.rallies)
      if pos.2 <= dst.2 + 0.3 {
        self.phase = Complete
      }
      (self.phase, dst)
    }
    Complete => (Complete, self.home)
  }
}

///|
/// Plan obstacle-free 3D flight waypoints from `start` to `goal` through a
/// `moonpath/octree.OctreeNav` safe flight corridor.
pub fn plan_corridor_waypoints(
  nav : @octree.OctreeNav,
  start : (Double, Double, Double),
  goal : (Double, Double, Double),
  accept_radius_m~ : Double = 5.0,
) -> Array[Waypoint]? {
  let s = @moonmath.Vec3::new(
    Float::from_double(start.0),
    Float::from_double(start.1),
    Float::from_double(start.2),
  )
  let g = @moonmath.Vec3::new(
    Float::from_double(goal.0),
    Float::from_double(goal.1),
    Float::from_double(goal.2),
  )
  match nav.find_corridor(s, g) {
    None => None
    Some(corridor) => {
      let out : Array[Waypoint] = []
      for b in corridor.boxes() {
        let cx = 0.5 * (b.min.x.to_double() + b.max.x.to_double())
        let cy = 0.5 * (b.min.y.to_double() + b.max.y.to_double())
        let cz = 0.5 * (b.min.z.to_double() + b.max.z.to_double())
        out.push(Waypoint::new(cx, cy, cz, accept_radius_m~))
      }
      out.push(Waypoint::new(goal.0, goal.1, goal.2, accept_radius_m~))
      Some(out)
    }
  }
}

///|
fn MissionRunner::target_pos(self : MissionRunner) -> (Double, Double, Double) {
  match self.phase {
    Waypoint =>
      if self.wp_idx < self.waypoints.length() {
        let wp = self.waypoints[self.wp_idx.to_int()]
        (wp.x_m, wp.y_m, wp.z_m)
      } else {
        self.home
      }
    Takeoff | Loiter | Rtl => (self.home.0, self.home.1, self.takeoff_alt_m)
    _ => self.home
  }
}
