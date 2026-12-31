name = "moonbitstack/moonfly"

version = "0.4.0"

readme = "README.md"

repository = "https://github.com/moonbitstack/moonfly"

license = "Apache-2.0"

keywords = [
  "flight-dynamics",
  "aerospace",
  "quadrotor",
  "fixed-wing",
  "vtol",
  "rocket",
  "auv",
  "marine",
  "isa-atmosphere",
  "dryden-turbulence",
  "control-allocation",
  "strapdown-ins",
  "es-ekf",
  "so3-control",
  "tecs",
  "l1-guidance",
  "proportional-navigation",
  "sil-simulation",
]

description = "Flight and marine 6-DoF dynamics, 1976 ISA atmosphere, wind turbulence, control allocation, strapdown INS ES-EKF, and geometric guidance over moonmcl."

source = "src"

import {
  "moonbitstack/moonmcl@0.3.3",
  "moonbitstack/moonmath@0.6.2",
  "moonbitstack/moonvec@0.4.0",
  "moonbitstack/moonopt@0.4.0",
  "moonbitstack/moonrand@0.5.0",
  "moonbitstack/moonpath@0.3.0",
  "moonbitstack/moonknob@0.5.1",
  "moonbitstack/moonvar@0.6.0",
  "moonbitstack/moonjson@0.8.1",
}
