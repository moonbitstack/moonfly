name = "moonbitstack/moonfly"

version = "0.2.2"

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
  "moonbitstack/moonmcl@0.2.2",
  "moonbitstack/moonmath@0.5.1",
  "moonbitstack/moonvec@0.2.7",
  "moonbitstack/moonopt@0.2.4",
  "moonbitstack/moonrand@0.4.0",
  "moonbitstack/moonpath@0.1.6",
}
