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
/// multi-motor failure masks via `@moonopt/qp.solve_qp_prox`.
/// Default weights prioritize roll/pitch stabilization above thrust and yaw.
pub struct ControlAllocator {
  matrix : EffectivenessMatrix
  weights : Array[Double]
  reg : Double
  healthy : Array[Bool]
}

///|
/// Creates a `ControlAllocator` with all actuators healthy.
pub fn ControlAllocator::new(
  matrix : EffectivenessMatrix,
  weights~ : Array[Double] = [10.0, 100.0, 100.0, 1.0],
  reg~ : Double = 1.0e-3,
) -> ControlAllocator {
  let healthy = Array::make(matrix.n_actuators.to_int(), true)
  { matrix, weights, reg, healthy, }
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
/// Solves `min_u sum_k w_k (B_k u - v_k)^2 + reg ||u||^2` subject to actuator
/// bounds (with failed actuators forced to `0.0`) via `@moonopt/qp.solve_qp_prox`.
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
      lb.push(self.matrix.u_min[i])
      ub.push(self.matrix.u_max[i])
    } else {
      lb.push(0.0)
      ub.push(0.0)
    }
  }
  let res = @qp.solve_qp_prox(h, g, a_eye, lb, ub, max_iter=200, tol=1.0e-6)
  let out : Array[Double] = []
  for i in 0..<m {
    let v = if i < res.x.length() { res.x[i] } else { 0.0 }
    out.push(clamp(v, lb[i], ub[i]))
  }
  out
}
