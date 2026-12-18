///|
test "laws accept inputs inside their stated hypotheses" {
  assert_true(@laws.law_isa_lapse_monotone(0, 1000, 288, 282))
  assert_false(@laws.law_isa_lapse_monotone(2000, 1000, 288, 282))
  assert_true(@laws.law_throttle_clamped(1, 0, 2))
  assert_true(@laws.law_throttle_clamped(0, 0, 0))
  assert_false(@laws.law_throttle_clamped(3, 0, 2))
  assert_true(@laws.law_quat_sign_canonical(0))
  assert_false(@laws.law_quat_sign_canonical(-1))
  assert_true(@laws.law_mixer_thrust_sum(1, 2, 3, 4))
  assert_false(@laws.law_mixer_thrust_sum(1, -10, 2, 3))
  assert_true(@laws.law_glide_energy_nonneg(10, 0))
  assert_false(@laws.law_glide_energy_nonneg(0, -1))
}
