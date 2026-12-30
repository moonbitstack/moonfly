// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Strongly-typed PX4-style flight parameter registry (`FlightParams`) with
// physical bounds, units, armed reboot-required lock, JSON snapshots via
// `@moonjson`, and `@moonknob` three-layer config resolution.

///|
/// Errors raised when registering or mutating a `FlightParams` entry.
#derive(Eq, @debug.Debug)
pub(all) suberror ParamError {
  Refused(why~ : String, loc~ : String)
}

///|
/// Scalar value stored inside `FlightParams`.
#derive(Eq, @debug.Debug)
pub(all) enum ParamValue {
  IntVal(Int32)
  RealVal(Double)
}

///|
/// Parameter metadata mirroring MAVLink 16-byte `param_id` constraints.
#derive(Eq, @debug.Debug)
pub(all) struct ParamDef {
  name : String
  unit : String
  min_val : Double
  max_val : Double
  default_val : ParamValue
  reboot_required : Bool
}

///|
/// Builds a `ParamDef` descriptor.
pub fn ParamDef::new(
  name : String,
  unit~ : String = "",
  min_val~ : Double = -1.0e9,
  max_val~ : Double = 1.0e9,
  default_val~ : ParamValue = RealVal(0.0),
  reboot_required~ : Bool = false,
) -> ParamDef {
  { name, unit, min_val, max_val, default_val, reboot_required, }
}

///|
/// Strongly-typed flight parameter registry enforcing physical bounds and
/// in-flight `reboot_required` modification locks.
pub struct FlightParams {
  defs : Map[String, ParamDef]
  values : Map[String, ParamValue]
  mut armed : Bool
}

///|
/// Constructs an empty `FlightParams` registry.
pub fn FlightParams::new() -> FlightParams {
  { defs: {}, values: {}, armed: false, }
}

///|
/// Pre-populates standard multirotor, TECS, L1, INDI, and EKF parameters.
pub fn FlightParams::default_flight() -> FlightParams {
  let reg = FlightParams::new()
  let defaults : Array[ParamDef] = [
    ParamDef::new(
      "MC_ROLL_P",
      unit="nm/rad",
      min_val=0.0,
      max_val=50.0,
      default_val=RealVal(6.0),
    ),
    ParamDef::new(
      "MC_PITCH_P",
      unit="nm/rad",
      min_val=0.0,
      max_val=50.0,
      default_val=RealVal(6.0),
    ),
    ParamDef::new(
      "MC_YAW_P",
      unit="nm/rad",
      min_val=0.0,
      max_val=30.0,
      default_val=RealVal(2.8),
    ),
    ParamDef::new(
      "FW_L1_PERIOD",
      unit="s",
      min_val=1.0,
      max_val=60.0,
      default_val=RealVal(18.0),
    ),
    ParamDef::new(
      "VEH_MASS_KG",
      unit="kg",
      min_val=0.05,
      max_val=5000.0,
      default_val=RealVal(1.5),
      reboot_required=true,
    ),
    ParamDef::new(
      "EKF2_MAG_GATE",
      unit="sigma",
      min_val=1.0,
      max_val=100.0,
      default_val=RealVal(16.27),
    ),
    ParamDef::new(
      "MAV_SYS_ID",
      unit="id",
      min_val=1.0,
      max_val=250.0,
      default_val=IntVal(1),
      reboot_required=true,
    ),
  ]
  for d in defaults {
    reg.defs[d.name] = d
    reg.values[d.name] = d.default_val
  }
  reg
}

///|
/// Sets whether the vehicle is armed (blocking writes to `reboot_required` entries).
pub fn FlightParams::set_armed(self : FlightParams, armed : Bool) -> Unit {
  self.armed = armed
}

///|
/// Registers a new parameter definition (name length must be 1..16 bytes for
/// MAVLink `param_id` compatibility).
#callsite(autofill(loc))
pub fn FlightParams::register(
  self : FlightParams,
  def : ParamDef,
  loc~ : SourceLoc,
) -> Unit raise ParamError {
  if def.name.is_empty() || def.name.length() > 16 {
    raise Refused(
      why="param name must be 1..16 characters for MAVLink compatibility",
      loc=loc.to_string(),
    )
  }
  if def.min_val > def.max_val {
    raise Refused(why="param min_val exceeds max_val", loc=loc.to_string())
  }
  self.defs[def.name] = def
  self.values[def.name] = def.default_val
}

///|
/// Sets a parameter value enforcing bounds and armed reboot-required lock.
#callsite(autofill(loc))
pub fn FlightParams::set(
  self : FlightParams,
  name : String,
  value : ParamValue,
  loc~ : SourceLoc,
) -> Unit raise ParamError {
  let def = match self.defs.get(name) {
    Some(d) => d
    None => raise Refused(why="unknown parameter: " + name, loc=loc.to_string())
  }
  if self.armed && def.reboot_required {
    raise Refused(
      why="cannot modify reboot_required parameter while armed: " + name,
      loc=loc.to_string(),
    )
  }
  let num = match value {
    IntVal(v) => v.to_double()
    RealVal(v) => v
  }
  if num < def.min_val || num > def.max_val || num != num {
    raise Refused(
      why="parameter value out of bounds: " + name,
      loc=loc.to_string(),
    )
  }
  self.values[name] = value
}

///|
/// Looks up a parameter value by name.
pub fn FlightParams::get(self : FlightParams, name : String) -> ParamValue? {
  self.values.get(name)
}

///|
/// Indexer returning the parameter value for `name` (or `RealVal(0.0)` if missing).
#alias("_[_]")
pub fn FlightParams::at(self : FlightParams, name : String) -> ParamValue {
  match self.values.get(name) {
    Some(v) => v
    None => RealVal(0.0)
  }
}

///|
/// Exports all current parameters as a sorted JSON string via `@moonjson`.
pub fn FlightParams::to_json_string(self : FlightParams) -> String {
  let obj : Map[String, @json.Json] = Map([])
  self.values.each(fn(k, v) {
    obj[k] = match v {
      IntVal(iv) => @json.Json::number(iv.to_double())
      RealVal(rv) => @json.Json::number(rv)
    }
  })
  @moonjson.dumps(@json.Json::object(obj), sort=true)
}

///|
/// Restores parameter values from a JSON object string enforcing bounds & locks.
#callsite(autofill(loc))
pub fn FlightParams::load_json_string(
  self : FlightParams,
  text : String,
  loc~ : SourceLoc,
) -> Unit raise ParamError {
  let parsed = try @moonjson.loads(text[:]) catch {
    e => raise Refused(why=e.message(), loc=loc.to_string())
  } noraise {
    v => v
  }
  let obj = match @moonjson.as_object(parsed) {
    Some(m) => m
    None =>
      raise Refused(
        why="expected JSON object for FlightParams",
        loc=loc.to_string(),
      )
  }
  let mut err : ParamError? = None
  obj.each(fn(k, jv) {
    if err is Some(_) {
      return
    }
    match self.defs.get(k) {
      None => ()
      Some(def) =>
        match @moonjson.as_double(jv) {
          None => ()
          Some(num) => {
            let val = match def.default_val {
              IntVal(_) => IntVal(num.to_int())
              RealVal(_) => RealVal(num)
            }
            try self.set(k, val, loc~) catch {
              e => err = Some(e)
            } noraise {
              _ => ()
            }
          }
        }
    }
  })
  match err {
    Some(e) => raise e
    None => ()
  }
}
