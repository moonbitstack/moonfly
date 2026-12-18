///|
/// Atmosphere state at one altitude: temperature, pressure, density and the
/// local speed of sound.
#derive(Eq, Debug)
pub(all) struct IsaState {
  temperature_k : Double
  pressure_pa : Double
  density_kg_m3 : Double
  speed_of_sound_m_s : Double
}

///|
/// International Standard Atmosphere for the troposphere and lower
/// stratosphere (0 to 20 km). Altitudes below sea level clamp to 0.
pub fn isa(alt_m : Double) -> IsaState {
  let h = if alt_m < 0.0 { 0.0 } else { alt_m }
  let g0 = 9.80665
  let r_air = 287.05287
  let gamma = 1.4
  let t0 = 288.15
  let p0 = 101325.0
  let lapse = 0.0065
  let (t, p) = if h <= 11000.0 {
    let temp = t0 - lapse * h
    let pres = p0 * @math.pow(temp / t0, g0 / (lapse * r_air))
    (temp, pres)
  } else {
    let t11 = 216.65
    let p11 = p0 * @math.pow(t11 / t0, g0 / (lapse * r_air))
    let pres = p11 * @math.exp(-g0 * (h - 11000.0) / (r_air * t11))
    (t11, pres)
  }
  let rho = p / (r_air * t)
  let a = (gamma * r_air * t).sqrt()
  {
    temperature_k: t,
    pressure_pa: p,
    density_kg_m3: rho,
    speed_of_sound_m_s: a,
  }
}

///|
/// Linear lift curve with parabolic induced drag: `cl = cl0 + cl_alpha * alpha`,
/// `cd = cd0 + k_induced * cl^2`.
#derive(Eq, Debug)
pub(all) struct AeroPolar {
  cl0 : Double
  cl_alpha : Double
  cd0 : Double
  k_induced : Double
}

///|
/// Build a polar. Defaults model a light aircraft wing: zero-lift angle 0.2 rad,
/// lift slope 5.5 per radian, drag 0.025 at zero lift, induced factor 0.045.
pub fn AeroPolar::new(
  cl0~ : Double = 0.2,
  cl_alpha~ : Double = 5.5,
  cd0~ : Double = 0.025,
  k_induced~ : Double = 0.045,
) -> AeroPolar {
  { cl0, cl_alpha, cd0, k_induced, }
}

///|
/// Lift and drag forces for angle of attack `alpha_rad`, airspeed `airspeed`,
/// air density `rho` and reference area `area_m2`.
pub fn AeroPolar::forces(
  self : AeroPolar,
  alpha_rad : Double,
  airspeed : Double,
  rho : Double,
  area_m2 : Double,
) -> (Double, Double) {
  let q_bar = 0.5 * rho * airspeed * airspeed * area_m2
  let cl = self.cl0 + self.cl_alpha * alpha_rad
  let cd = self.cd0 + self.k_induced * cl * cl
  (q_bar * cl, q_bar * cd)
}

///|
/// Thrust and torque coefficients of one rotor, measured at standard density.
#derive(Eq, Debug)
pub(all) struct RotorModel {
  k_thrust : Double
  k_torque : Double
}

///|
/// Build a rotor model. Defaults are a small multirotor motor: thrust
/// coefficient 1.2e-5 and torque coefficient 2.0e-7.
pub fn RotorModel::new(
  k_thrust~ : Double = 1.2e-5,
  k_torque~ : Double = 2.0e-7,
) -> RotorModel {
  { k_thrust, k_torque, }
}

///|
/// Thrust in newtons and aerodynamic torque in newton-metres at angular speed
/// `omega_rad_s` and air density `rho`, scaled by the density ratio to sea level.
pub fn RotorModel::thrust_torque(
  self : RotorModel,
  omega_rad_s : Double,
  rho : Double,
) -> (Double, Double) {
  let rho_ratio = rho / 1.225
  let w2 = omega_rad_s * omega_rad_s
  (self.k_thrust * rho_ratio * w2, self.k_torque * rho_ratio * w2)
}
