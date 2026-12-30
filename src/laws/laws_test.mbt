///|
test "substantive Z3 flight-control laws execute accurately" {
  assert_eq(@laws.law_clamp_bounds(-5, 0, 10), 0)
  assert_eq(@laws.law_clamp_bounds(5, 0, 10), 5)
  assert_eq(@laws.law_clamp_bounds(15, 0, 10), 10)
  assert_true(@laws.law_clamp_idempotent(99, 0, 10))
  assert_eq(@laws.law_canonical_quat_w(-42), 42)
  assert_eq(@laws.law_canonical_quat_w(17), 17)
  assert_eq(@laws.law_shortest_hemisphere_dot(-25), 25)
  assert_eq(@laws.law_desat_upper_shift(800, 400, 1000), 1000)
  assert_eq(@laws.law_desat_yaw_bounded(900, 300, 0, 1000), 1000)
  assert_eq(@laws.law_isa_tropo_temp_bounds(0), 288150)
  assert_eq(@laws.law_isa_tropo_temp_bounds(11000), 216650)
  assert_eq(@laws.law_isa_layer_continuity(11000), 216650)
  assert_true(@laws.law_chi2_gate_monotone(20, 50, 16))
  assert_eq(@laws.law_mav_trim_length(30, 12), 18)
  assert_eq(@laws.law_mav_pad_roundtrip(30, 12), 30)
  assert_true(@laws.law_slew_box_within_limits(50, 10, 0, 100))
}
