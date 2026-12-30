// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Three-layer `@moonknob`-resolved flight, guidance, allocation, and EKF
// configuration types following `Preset < Config < Flat` precedence.

///|
/// Three-layer `@moonknob`-resolved top-level flight configuration.
#derive(Eq, @debug.Debug)
pub(all) struct FlightConfig {
  gravity : Double
  dt_s : Double
  max_torque_nm : Double
}

///|
/// Resolves `FlightConfig` using `Preset < Config < Flat` precedence.
pub fn FlightConfig::resolve(
  config? : FlightConfig,
  gravity? : Double,
  dt_s? : Double,
  max_torque_nm? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> FlightConfig {
  let m = @moonknob.Merge::new(wins)
  let base : FlightConfig = {
    gravity: 9.80665,
    dt_s: 0.01,
    max_torque_nm: 4.0,
  }
  let cfg = match config {
    Some(c) => c
    None => base
  }
  let g0 = m.pick("gravity", base.gravity, Some(cfg.gravity))
  let d0 = m.pick("dt_s", base.dt_s, Some(cfg.dt_s))
  let t0 = m.pick("max_torque_nm", base.max_torque_nm, Some(cfg.max_torque_nm))
  {
    gravity: m.pick("gravity", g0, gravity),
    dt_s: m.pick("dt_s", d0, dt_s),
    max_torque_nm: m.pick("max_torque_nm", t0, max_torque_nm),
  }
}

///|
/// Three-layer `@moonknob`-resolved TECS configuration.
#derive(Eq, @debug.Debug)
pub(all) struct TecsConfig {
  kp_e : Double
  kp_b : Double
}

///|
/// Resolves `TecsConfig` using `Preset < Config < Flat` precedence.
pub fn TecsConfig::resolve(
  config? : TecsConfig,
  kp_e? : Double,
  kp_b? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> TecsConfig {
  let m = @moonknob.Merge::new(wins)
  let cfg = match config {
    Some(c) => c
    None => { kp_e: 0.05, kp_b: 0.04, }
  }
  {
    kp_e: m.pick("kp_e", cfg.kp_e, kp_e),
    kp_b: m.pick("kp_b", cfg.kp_b, kp_b),
  }
}

///|
/// Three-layer `@moonknob`-resolved L1 lateral guidance configuration.
#derive(Eq, @debug.Debug)
pub(all) struct L1Config {
  period_s : Double
  damping : Double
}

///|
/// Resolves `L1Config` using `Preset < Config < Flat` precedence.
pub fn L1Config::resolve(
  config? : L1Config,
  period_s? : Double,
  damping? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> L1Config {
  let m = @moonknob.Merge::new(wins)
  let cfg = match config {
    Some(c) => c
    None => { period_s: 18.0, damping: 0.707, }
  }
  {
    period_s: m.pick("period_s", cfg.period_s, period_s),
    damping: m.pick("damping", cfg.damping, damping),
  }
}

///|
/// Three-layer `@moonknob`-resolved INDI controller configuration.
#derive(Eq, @debug.Debug)
pub(all) struct IndiConfig {
  kp : Double
  kd : Double
  cutoff_hz : Double
}

///|
/// Resolves `IndiConfig` using `Preset < Config < Flat` precedence.
pub fn IndiConfig::resolve(
  config? : IndiConfig,
  kp? : Double,
  kd? : Double,
  cutoff_hz? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> IndiConfig {
  let m = @moonknob.Merge::new(wins)
  let cfg = match config {
    Some(c) => c
    None => { kp: 12.0, kd: 4.0, cutoff_hz: 18.0, }
  }
  {
    kp: m.pick("kp", cfg.kp, kp),
    kd: m.pick("kd", cfg.kd, kd),
    cutoff_hz: m.pick("cutoff_hz", cfg.cutoff_hz, cutoff_hz),
  }
}

///|
/// Three-layer `@moonknob`-resolved control allocator configuration.
#derive(Eq, @debug.Debug)
pub(all) struct AllocatorConfig {
  reg : Double
  du_max : Double
}

///|
/// Resolves `AllocatorConfig` using `Preset < Config < Flat` precedence.
pub fn AllocatorConfig::resolve(
  config? : AllocatorConfig,
  reg? : Double,
  du_max? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> AllocatorConfig {
  let m = @moonknob.Merge::new(wins)
  let cfg = match config {
    Some(c) => c
    None => { reg: 1.0e-3, du_max: 0.0, }
  }
  {
    reg: m.pick("reg", cfg.reg, reg),
    du_max: m.pick("du_max", cfg.du_max, du_max),
  }
}

///|
/// Three-layer `@moonknob`-resolved ES-EKF configuration.
#derive(Eq, @debug.Debug)
pub(all) struct EkfConfig {
  q_proc : Double
  r_pos : Double
  chi2_gate : Double
}

///|
/// Resolves `EkfConfig` using `Preset < Config < Flat` precedence.
pub fn EkfConfig::resolve(
  config? : EkfConfig,
  q_proc? : Double,
  r_pos? : Double,
  chi2_gate? : Double,
  wins~ : @moonknob.Wins = @moonknob.Extra,
) -> EkfConfig {
  let m = @moonknob.Merge::new(wins)
  let cfg = match config {
    Some(c) => c
    None => { q_proc: 1.0e-3, r_pos: 0.05, chi2_gate: 16.27, }
  }
  {
    q_proc: m.pick("q_proc", cfg.q_proc, q_proc),
    r_pos: m.pick("r_pos", cfg.r_pos, r_pos),
    chi2_gate: m.pick("chi2_gate", cfg.chi2_gate, chi2_gate),
  }
}
