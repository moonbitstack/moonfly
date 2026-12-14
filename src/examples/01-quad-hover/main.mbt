///|
fn main {
  let atm = @moonfly.isa(0.0)
  println("ISA 0m rho=" + atm.density_kg_m3.to_string())
  let quad = @vehicle.Quadrotor6DoF::new()
  let mut s = @linear.Vec::of([
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  ])
  let u = @linear.Vec::of([@moonfly.hover_thrust(1.5) * 1.2, 0.0, 0.0, 0.0])
  for _i = 0; _i < 200; _i = _i + 1 {
    s = quad.step(s, u, 0.01)
  }
  println("Quad 2s z=" + s.get(2).to_string() + " vz=" + s.get(5).to_string())
}
