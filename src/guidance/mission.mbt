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
/// Stateful mission runner stepping through takeoff, waypoint list, loiter,
/// return-to-launch, and landing.
pub struct MissionRunner {
  home : (Double, Double, Double)
  takeoff_alt_m : Double
  waypoints : Array[Waypoint]
  mut phase : MissionPhase
  mut wp_idx : Int32
  fence_radius_m : Double
}

///|
/// Creates a `MissionRunner` ready for launch from `home`.
pub fn MissionRunner::new(
  waypoints : Array[Waypoint],
  home~ : (Double, Double, Double) = (0.0, 0.0, 0.0),
  takeoff_alt_m~ : Double = 20.0,
  fence_radius_m~ : Double = 500.0,
) -> MissionRunner {
  {
    home,
    takeoff_alt_m,
    waypoints,
    phase: Preflight,
    wp_idx: 0,
    fence_radius_m,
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
/// the active `(phase, target_xyz)`.
pub fn MissionRunner::update(
  self : MissionRunner,
  pos : (Double, Double, Double),
) -> (MissionPhase, (Double, Double, Double)) {
  let dx_h = pos.0 - self.home.0
  let dy_h = pos.1 - self.home.1
  if (dx_h * dx_h + dy_h * dy_h).sqrt() > self.fence_radius_m &&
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
    Loiter => (Loiter, (self.home.0, self.home.1, self.takeoff_alt_m))
    Rtl => {
      if (dx_h * dx_h + dy_h * dy_h).sqrt() <= 3.0 {
        self.phase = Land
      }
      (self.phase, (self.home.0, self.home.1, self.takeoff_alt_m))
    }
    Land => {
      if pos.2 <= self.home.2 + 0.3 {
        self.phase = Complete
      }
      (self.phase, self.home)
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
