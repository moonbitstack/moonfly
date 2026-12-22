// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Singularity-free quaternion PD attitude controller and Lee SO(3) geometric
// attitude controller over `@lie.So3`, both implementing `@spec.Controller`.

///|
fn clamp_att(v : Double, lo : Double, hi : Double) -> Double {
  if v < lo {
    lo
  } else if v > hi {
    hi
  } else {
    v
  }
}

///|
/// Quaternion PD attitude controller with a per-axis torque limit.
#derive(Eq, @debug.Debug)
pub(all) struct QuatAttitudeController {
  kp : Double
  kd : Double
  max_torque : Double
}

///|
/// Build an attitude controller. Defaults are proportional gain 6.0, derivative
/// gain 1.8 and a 2.0 N m torque limit per axis.
pub fn QuatAttitudeController::new(
  kp~ : Double = 6.0,
  kd~ : Double = 1.8,
  max_torque~ : Double = 2.0,
) -> QuatAttitudeController {
  { kp, kd, max_torque, }
}

///|
/// Implements `@spec.Controller`: state is `[qw, qx, qy, qz, wx, wy, wz]`,
/// target is `[qw_ref, qx_ref, qy_ref, qz_ref]`, returns `[tx, ty, tz]`.
pub impl @spec.Controller for QuatAttitudeController with fn update(
  self,
  state,
  target,
  _dt,
) {
  let qw = @spec.vget(state, 0)
  let qx = @spec.vget(state, 1)
  let qy = @spec.vget(state, 2)
  let qz = @spec.vget(state, 3)
  let wx = @spec.vget(state, 4)
  let wy = @spec.vget(state, 5)
  let wz = @spec.vget(state, 6)
  let rw = @spec.vget(target, 0)
  let rx = @spec.vget(target, 1)
  let ry = @spec.vget(target, 2)
  let rz = @spec.vget(target, 3)
  // Shortest-hemisphere canonical sign handles double cover q == -q.
  let ew = qw * rw + qx * rx + qy * ry + qz * rz
  let sign = if ew < 0.0 { -1.0 } else { 1.0 }
  let ex = sign * (qw * rx - qx * rw - qy * rz + qz * ry)
  let ey = sign * (qw * ry + qx * rz - qy * rw - qz * rx)
  let ez = sign * (qw * rz - qx * ry + qy * rx - qz * rw)
  let tx = clamp_att(
    self.kp * ex - self.kd * wx,
    -self.max_torque,
    self.max_torque,
  )
  let ty = clamp_att(
    self.kp * ey - self.kd * wy,
    -self.max_torque,
    self.max_torque,
  )
  let tz = clamp_att(
    self.kp * ez - self.kd * wz,
    -self.max_torque,
    self.max_torque,
  )
  @spec.vof([tx, ty, tz])
}

///|
pub impl @spec.Controller for QuatAttitudeController with fn reset(_self) {
  ()
}

///|
/// Global geometric attitude controller on `SO(3)` (Lee et al., CDC 2010)
/// avoiding Euler singularities during inverted and aerobatic maneuvers.
#derive(Eq, @debug.Debug)
pub(all) struct So3AttitudeController {
  kr : Double
  kw : Double
  max_torque : Double
}

///|
/// Builds a Lee `SO(3)` geometric attitude controller.
pub fn So3AttitudeController::new(
  kr~ : Double = 8.0,
  kw~ : Double = 2.0,
  max_torque~ : Double = 4.0,
) -> So3AttitudeController {
  { kr, kw, max_torque, }
}

///|
fn quat_to_so3(w : Double, x : Double, y : Double, z : Double) -> @lie.So3 {
  let n = (w * w + x * x + y * y + z * z).sqrt()
  if n < 1.0e-12 {
    return @lie.So3::identity()
  }
  let sign = if w < 0.0 { -1.0 } else { 1.0 }
  let nw = sign * w / n
  let nx = sign * x / n
  let ny = sign * y / n
  let nz = sign * z / n
  let vnorm = (nx * nx + ny * ny + nz * nz).sqrt()
  if vnorm < 1.0e-12 {
    return @lie.So3::identity()
  }
  let theta = 2.0 * @math.atan2(vnorm, nw)
  @lie.So3::exp(theta * nx / vnorm, theta * ny / vnorm, theta * nz / vnorm)
}

///|
/// Implements `@spec.Controller` with error `e_R = 0.5 * vee(R_d^T R - R^T R_d)`.
pub impl @spec.Controller for So3AttitudeController with fn update(
  self,
  state,
  target,
  _dt,
) {
  let q = quat_to_so3(
    @spec.vget(state, 0),
    @spec.vget(state, 1),
    @spec.vget(state, 2),
    @spec.vget(state, 3),
  )
  let qd = quat_to_so3(
    @spec.vget(target, 0),
    @spec.vget(target, 1),
    @spec.vget(target, 2),
    @spec.vget(target, 3),
  )
  let r_err = qd.inverse().compose(q).matrix()
  let erx = 0.5 * (r_err[7] - r_err[5])
  let ery = 0.5 * (r_err[2] - r_err[6])
  let erz = 0.5 * (r_err[3] - r_err[1])
  let wx = @spec.vget(state, 4)
  let wy = @spec.vget(state, 5)
  let wz = @spec.vget(state, 6)
  let tx = clamp_att(
    -self.kr * erx - self.kw * wx,
    -self.max_torque,
    self.max_torque,
  )
  let ty = clamp_att(
    -self.kr * ery - self.kw * wy,
    -self.max_torque,
    self.max_torque,
  )
  let tz = clamp_att(
    -self.kr * erz - self.kw * wz,
    -self.max_torque,
    self.max_torque,
  )
  @spec.vof([tx, ty, tz])
}

///|
pub impl @spec.Controller for So3AttitudeController with fn reset(_self) {
  ()
}
