///|
fn main {
  let atm = @moonfly.isa(0.0)
  println("ISA 0m rho=" + atm.density_kg_m3.to_string())
  let quad = @vehicle.Quadrotor6DoF::new()
  let mut s = @spec.vof([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let u = @spec.vof([@moonfly.hover_thrust(1.5) * 1.2, 0.0, 0.0, 0.0])
  for _i = 0; _i < 200; _i = _i + 1 {
    s = quad.step(s, u, 0.01)
  }
  println(
    "Quad 2s z=" +
    @spec.vget(s, 2).to_string() +
    " vz=" +
    @spec.vget(s, 5).to_string(),
  )
}
