///|
/// Rigid-body quadrotor parameters: mass, gravity, principal inertias and a
/// linear drag coefficient.
#derive(Eq, Debug)
pub(all) struct Quadrotor6DoF {
  mass_kg : Double
  gravity : Double
  ixx : Double
  iyy : Double
  izz : Double
  drag_lin : Double
}

///|
/// Build a quadrotor. Defaults are a 1.5 kg airframe, gravity 9.80665 m/s^2,
/// inertias 0.029 / 0.029 / 0.055 kg m^2 and no linear drag.
pub fn Quadrotor6DoF::new(
  mass_kg~ : Double = 1.5,
  gravity~ : Double = 9.80665,
  ixx~ : Double = 0.029,
  iyy~ : Double = 0.029,
  izz~ : Double = 0.055,
  drag_lin~ : Double = 0.0,
) -> Quadrotor6DoF {
  { mass_kg, gravity, ixx, iyy, izz, drag_lin, }
}

///|
/// 6-DoF rigid-body quadrotor dynamics in an ENU (Z-up) frame, integrated with
/// RK4. State: `[px, py, pz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz]`; control:
/// `[thrust_n, tau_x, tau_y, tau_z]`. Body thrust rotates through the quaternion
/// and gravity acts along -Z.
pub fn Quadrotor6DoF::dynamics(self : Quadrotor6DoF) -> @contract.Dynamics {
  let f = fn(x : @linear.Vec, u : @linear.Vec, _t : Double) -> @linear.Vec {
    let vx = x.get(3)
    let vy = x.get(4)
    let vz = x.get(5)
    let qw = x.get(6)
    let qx = x.get(7)
    let qy = x.get(8)
    let qz = x.get(9)
    let wx = x.get(10)
    let wy = x.get(11)
    let wz = x.get(12)

    let thrust = u.get(0)
    let tx = u.get(1)
    let ty = u.get(2)
    let tz = u.get(3)

    // Rotate body thrust (0, 0, thrust) to world frame via quaternion q
    let fx_w = 2.0 * (qx * qz + qw * qy) * thrust - self.drag_lin * vx
    let fy_w = 2.0 * (qy * qz - qw * qx) * thrust - self.drag_lin * vy
    let fz_w = (qw * qw - qx * qx - qy * qy + qz * qz) * thrust -
      self.drag_lin * vz

    let ax = fx_w / self.mass_kg
    let ay = fy_w / self.mass_kg
    let az = fz_w / self.mass_kg - self.gravity

    // Quaternion derivative: 0.5 * q * (0, wx, wy, wz)
    let dqw = 0.5 * (-qx * wx - qy * wy - qz * wz)
    let dqx = 0.5 * (qw * wx + qy * wz - qz * wy)
    let dqy = 0.5 * (qw * wy - qx * wz + qz * wx)
    let dqz = 0.5 * (qw * wz + qx * wy - qy * wx)

    // Rigid-body Euler rotational dynamics
    let dwx = (tx - (self.izz - self.iyy) * wy * wz) / self.ixx
    let dwy = (ty - (self.ixx - self.izz) * wz * wx) / self.iyy
    let dwz = (tz - (self.iyy - self.ixx) * wx * wy) / self.izz

    @linear.Vec::of([vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, dwx, dwy, dwz])
  }
  let h = fn(x : @linear.Vec) -> @linear.Vec {
    @linear.Vec::of([
      x.get(0),
      x.get(1),
      x.get(2),
      x.get(6),
      x.get(7),
      x.get(8),
      x.get(9),
    ])
  }
  @contract.Dynamics::new(f~, h~, integrator=@contract.Integrator::Rk4)
}

///|
/// Advance one step with RK4 and return the next state with the quaternion
/// re-normalized and its scalar part made non-negative.
pub fn Quadrotor6DoF::step(
  self : Quadrotor6DoF,
  state : @linear.Vec,
  control : @linear.Vec,
  dt : Double,
) -> @linear.Vec {
  let next = self.dynamics().step(state, control, dt)
  let arr = next.to_array()
  let qw = arr[6]
  let qx = arr[7]
  let qy = arr[8]
  let qz = arr[9]
  let qnorm = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt()
  if qnorm > 1.0e-12 {
    let sign = if qw < 0.0 { -1.0 } else { 1.0 }
    arr[6] = sign * qw / qnorm
    arr[7] = sign * qx / qnorm
    arr[8] = sign * qy / qnorm
    arr[9] = sign * qz / qnorm
  }
  @linear.Vec::of(arr)
}

///|
/// Vertical sounding-rocket parameters: dry mass, propellant mass, specific
/// impulse, drag coefficient, reference area and gravity.
#derive(Eq, Debug)
pub(all) struct Rocket6DoF {
  dry_mass_kg : Double
  prop_mass_kg : Double
  isp_s : Double
  cd : Double
  area_m2 : Double
  gravity : Double
}

///|
/// Build a vertical rocket. Defaults are 10 kg dry, 5 kg propellant, 220 s
/// specific impulse, drag coefficient 0.45, 0.02 m^2 reference area.
pub fn Rocket6DoF::new(
  dry_mass_kg~ : Double = 10.0,
  prop_mass_kg~ : Double = 5.0,
  isp_s~ : Double = 220.0,
  cd~ : Double = 0.45,
  area_m2~ : Double = 0.02,
  gravity~ : Double = 9.80665,
) -> Rocket6DoF {
  { dry_mass_kg, prop_mass_kg, isp_s, cd, area_m2, gravity, }
}

///|
/// Vertical sounding-rocket dynamics with ISA aerodynamic drag and
/// Tsiolkovsky propellant burn. State: `[alt_m, vel_z, mass_kg]`; control:
/// `[thrust_n]`. Thrust cuts out once mass reaches dry mass, and drag opposes
/// the vertical velocity.
pub fn Rocket6DoF::dynamics(self : Rocket6DoF) -> @contract.Dynamics {
  let f = fn(x : @linear.Vec, u : @linear.Vec, _t : Double) -> @linear.Vec {
    let alt = x.get(0)
    let vz = x.get(1)
    let mass = x.get(2)
    let has_prop = mass > self.dry_mass_kg
    let thrust = if has_prop { u.get(0) } else { 0.0 }
    let atm = @aero.isa(alt)
    let drag = 0.5 * atm.density_kg_m3 * vz * vz.abs() * self.cd * self.area_m2
    let eff_mass = if mass > 1.0e-6 { mass } else { 1.0e-6 }
    let az = (thrust - drag) / eff_mass - self.gravity
    let dm = if has_prop && thrust > 0.0 {
      -thrust / (self.isp_s * self.gravity)
    } else {
      0.0
    }
    @linear.Vec::of([vz, az, dm])
  }
  let h = fn(x : @linear.Vec) -> @linear.Vec {
    @linear.Vec::of([x.get(0), x.get(1)])
  }
  @contract.Dynamics::new(f~, h~, integrator=@contract.Integrator::Rk4)
}
