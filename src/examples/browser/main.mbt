// Browser glue for the moonfly documentation site. Every number the pages show
// is computed here by the library itself; the page scripts only format it.

///|
fn num(x : Double) -> String {
  if x == 0.0 {
    "0"
  } else if x.abs() < 1.0e-12 {
    "0"
  } else {
    x.to_string()
  }
}

///|
fn bool_text(b : Bool) -> String {
  if b {
    "true"
  } else {
    "false"
  }
}

///|
/// ISA atmosphere state at `alt_m` metres as a JSON object.
#export_name("moonfly_isa")
pub fn isa_json(alt_m : Double) -> String {
  let atm = @aero.isa(alt_m)
  "{\"alt\":" +
  num(alt_m) +
  ",\"t\":" +
  num(atm.temperature_k) +
  ",\"p\":" +
  num(atm.pressure_pa) +
  ",\"rho\":" +
  num(atm.density_kg_m3) +
  ",\"a\":" +
  num(atm.speed_of_sound_m_s) +
  "}"
}

///|
/// Hover thrust in newtons for a mass and gravity.
#export_name("moonfly_hover_thrust")
pub fn hover_thrust(mass_kg : Double, gravity : Double) -> Double {
  @moonfly.hover_thrust(mass_kg, gravity~)
}

///|
/// Quad-X allocation: returns motor throttles, the wrench actually produced and
/// whether any throttle hit the [0, 1] rail.
#export_name("moonfly_mix")
pub fn mix_json(
  thrust : Double,
  roll : Double,
  pitch : Double,
  yaw : Double,
  arm_m : Double,
  max_thrust_n : Double,
  yaw_coeff : Double,
) -> String {
  let mixer = @mixer.QuadXMixer::new(arm_m~, max_thrust_n~, yaw_coeff~)
  let u = mixer.mix(thrust, roll, pitch, yaw)
  let (t, r, p, y) = mixer.forward_wrench(u)
  let d_t = (t - thrust).abs()
  let d_r = (r - roll).abs()
  let d_p = (p - pitch).abs()
  let d_y = (y - yaw).abs()
  let clamped = d_t > 1.0e-9 || d_r > 1.0e-9 || d_p > 1.0e-9 || d_y > 1.0e-9
  "{\"throttles\":[" +
  num(u[0]) +
  "," +
  num(u[1]) +
  "," +
  num(u[2]) +
  "," +
  num(u[3]) +
  "],\"thrust\":" +
  num(t) +
  ",\"roll\":" +
  num(r) +
  ",\"pitch\":" +
  num(p) +
  ",\"yaw\":" +
  num(y) +
  ",\"clamped\":" +
  bool_text(clamped) +
  "}"
}

///|
/// Two seconds of a quadrotor hop: 1.2x hover thrust with a short roll torque
/// pulse, 201 samples. JSON arrays hold altitude, vertical speed, roll angle in
/// degrees and thrust in newtons.
#export_name("moonfly_hover_trace")
pub fn hover_trace_json(dt : Double, steps : Int32) -> String {
  let quad = @vehicle.Quadrotor6DoF::new()
  let hover = @moonfly.hover_thrust(1.5)
  let mut s = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let mut zs = ""
  let mut vzs = ""
  let mut rolls = ""
  let mut thrusts = ""
  let mut i = 0
  while i <= steps {
    let qw = @spec.vget(s, 6)
    let qx = @spec.vget(s, 7)
    let roll = 2.0 * @math.atan2(qx.abs(), qw.abs()) * 180.0 / 3.141592653589793
    let signed_roll = if qx < 0.0 { -roll } else { roll }
    zs = zs + (if i == 0 { "" } else { "," }) + num(@spec.vget(s, 2))
    vzs = vzs + (if i == 0 { "" } else { "," }) + num(@spec.vget(s, 5))
    rolls = rolls + (if i == 0 { "" } else { "," }) + num(signed_roll)
    thrusts = thrusts + (if i == 0 { "" } else { "," }) + num(hover * 1.2)
    if i < steps {
      let tx = if i < 15 { 0.04 } else { 0.0 }
      let u = @spec.vof([hover * 1.2, tx, 0.0, 0.0])
      s = quad.step(s, u, dt)
    }
    i = i + 1
  }
  "{\"dt\":" +
  num(dt) +
  ",\"steps\":" +
  steps.to_string() +
  ",\"hover\":" +
  num(hover) +
  ",\"z\":[" +
  zs +
  "],\"vz\":[" +
  vzs +
  "],\"roll\":[" +
  rolls +
  "],\"thrust\":[" +
  thrusts +
  "]}"
}

///|
/// Vertical rocket flight: a constant 400 N burn long enough to empty the
/// tank, followed by a coast. JSON arrays hold altitude, vertical speed, mass
/// and effective thrust for each sample.
#export_name("moonfly_rocket_trace")
pub fn rocket_trace_json(
  dt : Double,
  burn_steps : Int32,
  coast_steps : Int32,
) -> String {
  let rocket = @vehicle.Rocket6DoF::new()
  let plant = rocket.dynamics()
  let thrust = 400.0
  let u = @spec.vof([thrust])
  let mut s = @spec.vof([0.0, 0.0, 15.0])
  let mut alts = ""
  let mut vzs = ""
  let mut masses = ""
  let mut thrusts = ""
  let total = burn_steps + coast_steps
  let mut i = 0
  while i <= total {
    let has_prop = @spec.vget(s, 2) > 10.0
    let live = if i < burn_steps && has_prop { thrust } else { 0.0 }
    alts = alts + (if i == 0 { "" } else { "," }) + num(@spec.vget(s, 0))
    vzs = vzs + (if i == 0 { "" } else { "," }) + num(@spec.vget(s, 1))
    masses = masses + (if i == 0 { "" } else { "," }) + num(@spec.vget(s, 2))
    thrusts = thrusts + (if i == 0 { "" } else { "," }) + num(live)
    if i < total {
      s = plant.step(s, u, dt)
    }
    i = i + 1
  }
  "{\"dt\":" +
  num(dt) +
  ",\"burn\":" +
  burn_steps.to_string() +
  ",\"alts\":[" +
  alts +
  "],\"vz\":[" +
  vzs +
  "],\"mass\":[" +
  masses +
  "],\"thrust\":[" +
  thrusts +
  "]}"
}

///|
/// TECS controller command for an altitude and speed error.
#export_name("moonfly_tecs")
pub fn tecs_json(
  alt : Double,
  alt_ref : Double,
  speed : Double,
  speed_ref : Double,
  gravity : Double,
) -> String {
  let tecs = @guidance.TecsController::new()
  let (throttle, pitch) = tecs.compute(alt, alt_ref, speed, speed_ref, gravity)
  "{\"throttle\":" + num(throttle) + ",\"pitch\":" + num(pitch) + "}"
}

///|
/// L1 lateral acceleration command for a ground speed and track angle.
#export_name("moonfly_l1")
pub fn l1_accel(
  ground_speed : Double,
  eta_rad : Double,
  period : Double,
  damping : Double,
) -> Double {
  let l1 = @guidance.L1LateralGuidance::new(
    l1_period=period,
    l1_damping=damping,
  )
  l1.lateral_accel(ground_speed, eta_rad)
}

///|
/// Quaternion PD attitude controller torque for a state and target.
#export_name("moonfly_attitude")
pub fn attitude_json(
  qw : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  wx : Double,
  wy : Double,
  wz : Double,
  rw : Double,
  rx : Double,
  ry : Double,
  rz : Double,
  kp : Double,
  kd : Double,
  max_torque : Double,
) -> String {
  let ctrl = @guidance.QuatAttitudeController::new(kp~, kd~, max_torque~)
  let state = @spec.vof([qw, qx, qy, qz, wx, wy, wz])
  let target = @spec.vof([rw, rx, ry, rz])
  let tau = @moonfly.update_controller(ctrl, state, target, 0.01)
  "{\"tx\":" +
  num(@spec.vget(tau, 0)) +
  ",\"ty\":" +
  num(@spec.vget(tau, 1)) +
  ",\"tz\":" +
  num(@spec.vget(tau, 2)) +
  "}"
}
