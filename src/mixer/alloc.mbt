// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Arbitrary-geometry control effectiveness matrix and constrained QP priority
// control allocator (delegating optimization to `@moonopt/qp.solve_qp_prox`).

///|
/// Linear actuator effectiveness mapping `u in [u_min, u_max]^m` to virtual
/// wrench `[thrust_n, roll_nm, pitch_nm, yaw_nm] = B * u`.
pub struct EffectivenessMatrix {
  n_actuators : Int32
  b : Array[Array[Double]]
  u_min : Array[Double]
  u_max : Array[Double]
}

///|
/// Builds an `EffectivenessMatrix` from a `4 x m` matrix `b` and actuator bounds.
pub fn EffectivenessMatrix::new(
  b : Array[Array[Double]],
  u_min : Array[Double],
  u_max : Array[Double],
) -> EffectivenessMatrix {
  let m = u_min.length()
  { n_actuators: m, b, u_min, u_max, }
}

///|
/// Standard flat hexacopter effectiveness matrix with radius `arm_m`, maximum
/// single-motor thrust `max_motor_n`, and yaw torque coefficient `yaw_coeff`.
pub fn EffectivenessMatrix::hexacopter(
  arm_m~ : Double = 0.3,
  max_motor_n~ : Double = 10.0,
  yaw_coeff~ : Double = 0.05,
) -> EffectivenessMatrix {
  let b : Array[Array[Double]] = [
    Array::make(6, 0.0),
    Array::make(6, 0.0),
    Array::make(6, 0.0),
    Array::make(6, 0.0),
  ]
  for i in 0..<6 {
    let ang = i.to_double() * 6.283185307179586 / 6.0
    let x = arm_m * @math.cos(ang)
    let y = arm_m * @math.sin(ang)
    let spin = if i % 2 == 0 { 1.0 } else { -1.0 }
    b[0][i] = max_motor_n
    b[1][i] = y * max_motor_n
    b[2][i] = -x * max_motor_n
    b[3][i] = spin * yaw_coeff * max_motor_n
  }
  { n_actuators: 6, b, u_min: Array::make(6, 0.0), u_max: Array::make(6, 1.0), }
}

///|
/// Evaluates achieved virtual wrench `B * u`.
pub fn EffectivenessMatrix::wrench(
  self : EffectivenessMatrix,
  u : ArrayView[Double],
) -> Array[Double] {
  let out = Array::make(4, 0.0)
  for r in 0..<4 {
    let mut s = 0.0
    for c in 0..<self.n_actuators.to_int() {
      if c < u.length() {
        s = s + self.b[r][c] * u[c]
      }
    }
    out[r] = s
  }
  out
}

///|
/// Priority-weighted constrained control allocator supporting live single- or
/// multi-motor failure masks, slew-rate limits (`du_max`), and a fast-path
/// PX4-style sequential desaturation mixer (`allocate_sequential`).
/// Default weights prioritize roll/pitch stabilization above thrust and yaw.
pub struct ControlAllocator {
  matrix : EffectivenessMatrix
  weights : Array[Double]
  reg : Double
  healthy : Array[Bool]
  du_max : Double
  last_u : Array[Double]
}

///|
/// Creates a `ControlAllocator` with all actuators healthy.
/// `du_max <= 0.0` disables per-tick slew-rate clamping.
pub fn ControlAllocator::new(
  matrix : EffectivenessMatrix,
  weights~ : Array[Double] = [10.0, 100.0, 100.0, 1.0],
  reg~ : Double = 1.0e-3,
  du_max~ : Double = 0.0,
) -> ControlAllocator {
  let n = matrix.n_actuators.to_int()
  let healthy = Array::make(n, true)
  let last_u = Array::make(n, 0.0)
  { matrix, weights, reg, healthy, du_max, last_u, }
}

///|
/// Marks actuator `idx` healthy (`true`) or failed/locked-off (`false`).
pub fn ControlAllocator::set_healthy(
  self : ControlAllocator,
  idx : Int32,
  ok : Bool,
) -> Unit {
  if idx >= 0 && idx < self.healthy.length() {
    self.healthy[idx.to_int()] = ok
  }
}

///|
/// Resets the stored previous actuator output used by slew-rate limiting.
pub fn ControlAllocator::reset_prev(
  self : ControlAllocator,
  prev : ArrayView[Double],
) -> Unit {
  for i in 0..<self.last_u.length() {
    self.last_u[i] = if i < prev.length() { prev[i] } else { 0.0 }
  }
}

///|
/// Decomposes a desired 2D tiltrotor force `(fx_n, fz_n)` into `(thrust_n, tilt_rad)`
/// with tilt clamped to `[min_tilt_rad, max_tilt_rad]`.
pub fn tilt_decompose(
  fx_n : Double,
  fz_n : Double,
  min_tilt_rad~ : Double = -0.5,
  max_tilt_rad~ : Double = 1.5707963267948966,
) -> (Double, Double) {
  let thrust = (fx_n * fx_n + fz_n * fz_n).sqrt()
  if thrust < 1.0e-9 {
    return (0.0, 0.0)
  }
  let tilt = clamp(@math.atan2(fx_n, fz_n), min_tilt_rad, max_tilt_rad)
  (thrust, tilt)
}

///|
/// Fast-path zero-iteration PX4-style sequential desaturation allocator.
/// Strictly prioritizes roll/pitch authority over collective thrust and yaw,
/// preserving actuator bounds `[u_min, u_max]` and optional slew-rate `du_max`.
pub fn ControlAllocator::allocate_sequential(
  self : ControlAllocator,
  desired_wrench : ArrayView[Double],
) -> Array[Double] {
  let m = self.matrix.n_actuators.to_int()
  let mut n_ok = 0
  for i in 0..<m {
    if self.healthy[i] {
      n_ok = n_ok + 1
    }
  }
  if n_ok == 0 {
    return Array::make(m, 0.0)
  }
  let wt = if desired_wrench.length() > 0 { desired_wrench[0] } else { 0.0 }
  let wr = if desired_wrench.length() > 1 { desired_wrench[1] } else { 0.0 }
  let wp = if desired_wrench.length() > 2 { desired_wrench[2] } else { 0.0 }
  let wy = if desired_wrench.length() > 3 { desired_wrench[3] } else { 0.0 }
  // Compute per-row squared norm over healthy actuators for pseudoinverse steps
  let norm_r = Array::make(4, 0.0)
  for r in 0..<4 {
    let mut s = 0.0
    for i in 0..<m {
      if self.healthy[i] {
        s = s + self.matrix.b[r][i] * self.matrix.b[r][i]
      }
    }
    norm_r[r] = if s > 1.0e-12 { s } else { 1.0 }
  }
  // Effective bounds with optional slew-rate constraint
  let lb = Array::make(m, 0.0)
  let ub = Array::make(m, 0.0)
  for i in 0..<m {
    if self.healthy[i] {
      let mut lo = self.matrix.u_min[i]
      let mut hi = self.matrix.u_max[i]
      if self.du_max > 0.0 {
        lo = if self.last_u[i] - self.du_max > lo {
          self.last_u[i] - self.du_max
        } else {
          lo
        }
        hi = if self.last_u[i] + self.du_max < hi {
          self.last_u[i] + self.du_max
        } else {
          hi
        }
      }
      lb[i] = lo
      ub[i] = if hi >= lo { hi } else { lo }
    }
  }
  // Step 1: Roll + Pitch high-priority allocation
  let u_rp = Array::make(m, 0.0)
  for i in 0..<m {
    if self.healthy[i] {
      u_rp[i] = self.matrix.b[1][i] * wr / norm_r[1] +
        self.matrix.b[2][i] * wp / norm_r[2]
    }
  }
  // Step 2: Collective thrust allocation shifted to avoid clipping roll/pitch
  let u_t = Array::make(m, 0.0)
  for i in 0..<m {
    if self.healthy[i] {
      u_t[i] = self.matrix.b[0][i] * wt / norm_r[0]
    }
  }
  let u = Array::make(m, 0.0)
  let mut max_over = 0.0
  let mut max_under = 0.0
  for i in 0..<m {
    if self.healthy[i] {
      let s = u_t[i] + u_rp[i]
      if s - ub[i] > max_over {
        max_over = s - ub[i]
      }
      if lb[i] - s > max_under {
        max_under = lb[i] - s
      }
    }
  }
  // Desaturate by shifting collective thrust away from hard bounds
  let shift = if max_over > 0.0 && max_under == 0.0 {
    -max_over
  } else if max_under > 0.0 && max_over == 0.0 {
    max_under
  } else {
    0.0
  }
  for i in 0..<m {
    if self.healthy[i] {
      u[i] = u_t[i] + u_rp[i] + shift
    }
  }
  // Step 3: Yaw allocation scaled down smoothly to fit remaining headroom
  let du_yaw = Array::make(m, 0.0)
  let mut yaw_scale = 1.0
  for i in 0..<m {
    if self.healthy[i] {
      let dy = self.matrix.b[3][i] * wy / norm_r[3]
      du_yaw[i] = dy
      if dy > 1.0e-12 {
        let room = ub[i] - u[i]
        let f = if room > 0.0 { room / dy } else { 0.0 }
        if f < yaw_scale {
          yaw_scale = f
        }
      } else if dy < -1.0e-12 {
        let room = u[i] - lb[i]
        let f = if room > 0.0 { room / -dy } else { 0.0 }
        if f < yaw_scale {
          yaw_scale = f
        }
      }
    }
  }
  for i in 0..<m {
    let val = if self.healthy[i] {
      clamp(u[i] + yaw_scale * du_yaw[i], lb[i], ub[i])
    } else {
      0.0
    }
    u[i] = val
    self.last_u[i] = val
  }
  u
}

///|
/// Solves `min_u sum_k w_k (B_k u - v_k)^2 + reg ||u||^2` subject to actuator
/// bounds (with failed actuators forced to `0.0` and optional `du_max` slew
/// rate clamping) via `@moonopt/qp.solve_qp_prox`.
pub fn ControlAllocator::allocate(
  self : ControlAllocator,
  desired_wrench : ArrayView[Double],
) -> Array[Double] {
  let m = self.matrix.n_actuators.to_int()
  let h : Array[Array[Double]] = []
  let g = Array::make(m, 0.0)
  for i in 0..<m {
    h.push(Array::make(m, 0.0))
    h[i][i] = self.reg
  }
  for r in 0..<4 {
    let w = if r < self.weights.length() { self.weights[r] } else { 1.0 }
    let target = if r < desired_wrench.length() {
      desired_wrench[r]
    } else {
      0.0
    }
    for i in 0..<m {
      let bi = self.matrix.b[r][i]
      g[i] = g[i] - w * bi * target
      for j in 0..<m {
        h[i][j] = h[i][j] + w * bi * self.matrix.b[r][j]
      }
    }
  }
  let a_eye : Array[Array[Double]] = []
  let lb : Array[Double] = []
  let ub : Array[Double] = []
  for i in 0..<m {
    let row = Array::make(m, 0.0)
    row[i] = 1.0
    a_eye.push(row)
    if self.healthy[i] {
      let mut lo = self.matrix.u_min[i]
      let mut hi = self.matrix.u_max[i]
      if self.du_max > 0.0 {
        lo = if self.last_u[i] - self.du_max > lo {
          self.last_u[i] - self.du_max
        } else {
          lo
        }
        hi = if self.last_u[i] + self.du_max < hi {
          self.last_u[i] + self.du_max
        } else {
          hi
        }
      }
      lb.push(lo)
      ub.push(if hi >= lo { hi } else { lo })
    } else {
      lb.push(0.0)
      ub.push(0.0)
    }
  }
  let res = @qp.solve_qp_prox(h, g, a_eye, lb, ub, max_iter=200, tol=1.0e-6)
  let out : Array[Double] = []
  for i in 0..<m {
    let v = if i < res.x.length() { res.x[i] } else { 0.0 }
    let cv = clamp(v, lb[i], ub[i])
    out.push(cv)
    self.last_u[i] = cv
  }
  out
}
