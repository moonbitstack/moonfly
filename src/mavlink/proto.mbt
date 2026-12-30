// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Deterministic Sans-I/O MAVLink microservice state machine (Pattern P05):
// `(MavPeerState, MavEvent, now_us) -> (MavPeerState, Array[MavFrame])`.
// Covers HEARTBEAT + comms-loss RTL failsafe, COMMAND_LONG/COMMAND_ACK,
// MISSION_COUNT/REQUEST_INT/ITEM_INT/ACK upload handshake, and PARAM_VALUE sync.

///|
/// Standard MAVLink message IDs used by core flight-control microservices.
pub let msg_heartbeat : Int32 = 0

///|
pub let msg_param_set : Int32 = 23

///|
pub let msg_param_value : Int32 = 22

///|
pub let msg_mission_request_int : Int32 = 51

///|
pub let msg_mission_count : Int32 = 44

///|
pub let msg_mission_ack : Int32 = 47

///|
pub let msg_mission_item_int : Int32 = 73

///|
pub let msg_command_long : Int32 = 76

///|
pub let msg_command_ack : Int32 = 77

///|
/// Returns the official MAVLink `common.xml` `CRC_EXTRA` byte for core messages.
pub fn common_crc_extra(msg_id : Int32) -> Int32 {
  match msg_id {
    0 => 50 // HEARTBEAT
    22 => 220 // PARAM_VALUE
    23 => 168 // PARAM_SET
    44 => 221 // MISSION_COUNT
    47 => 153 // MISSION_ACK
    51 => 196 // MISSION_REQUEST_INT
    73 => 38 // MISSION_ITEM_INT
    76 => 152 // COMMAND_LONG
    77 => 143 // COMMAND_ACK
    _ => 0
  }
}

///|
/// Uploaded 3D mission item (integer degrees * 1e7, altitude in metres).
#derive(Eq, @debug.Debug)
pub(all) struct MissionItem {
  seq : Int32
  lat_e7 : Int32
  lon_e7 : Int32
  alt_m : Float
}

///|
/// Input events driving the pure `mav_step` microservice state machine.
#derive(Eq, @debug.Debug)
pub(all) enum MavEvent {
  Tick
  RxHeartbeat
  RxCommandLong(Int32)
  RxMissionCount(Int32)
  RxMissionItem(MissionItem)
  RxParamSet(name~ : String, value~ : Double)
}

///|
/// Immutable protocol peer state for deterministic Sans-I/O flight-control links.
pub struct MavPeerState {
  sys_id : Int32
  comp_id : Int32
  seq : Int32
  last_rx_hb_us : Int64
  hb_timeout_us : Int64
  failsafe_rtl : Bool
  expected_mission_count : Int32
  next_mission_seq : Int32
  mission_items : Array[MissionItem]
  params : Map[String, Double]
}

///|
/// Initializes a clean `MavPeerState` with default 3-second heartbeat timeout.
pub fn MavPeerState::new(
  sys_id~ : Int32 = 1,
  comp_id~ : Int32 = 1,
  hb_timeout_us~ : Int64 = 3_000_000L,
) -> MavPeerState {
  {
    sys_id,
    comp_id,
    seq: 0,
    last_rx_hb_us: 0L,
    hb_timeout_us,
    failsafe_rtl: false,
    expected_mission_count: 0,
    next_mission_seq: 0,
    mission_items: [],
    params: Map([]),
  }
}

///|
fn mk_frame(
  st : MavPeerState,
  seq : Int32,
  msg_id : Int32,
  payload : Bytes,
) -> MavFrame {
  {
    version: 2,
    incompat_flags: 0,
    compat_flags: 0,
    seq: seq & 0xFF,
    sys_id: st.sys_id,
    comp_id: st.comp_id,
    msg_id,
    payload,
    crc_extra: common_crc_extra(msg_id),
  }
}

///|
fn encode_mission_request_int(seq : Int32) -> Bytes {
  let buf = Buffer(capacity=5)
  @fixed.write_u16(buf, seq, order=@fixed.Little)
  @fixed.write_u8(buf, 255)
  @fixed.write_u8(buf, 190)
  @fixed.write_u8(buf, 0)
  buf.to_bytes()
}

///|
fn encode_mission_ack(result : Int32) -> Bytes {
  let buf = Buffer(capacity=4)
  @fixed.write_u8(buf, 255)
  @fixed.write_u8(buf, 190)
  @fixed.write_u8(buf, result)
  @fixed.write_u8(buf, 0)
  buf.to_bytes()
}

///|
fn encode_command_ack(cmd_id : Int32, result : Int32) -> Bytes {
  let buf = Buffer(capacity=3)
  @fixed.write_u16(buf, cmd_id, order=@fixed.Little)
  @fixed.write_u8(buf, result)
  buf.to_bytes()
}

///|
fn encode_param_value(name : String, value : Double) -> Bytes {
  let buf = Buffer(capacity=25)
  @fixed.write_f32(buf, Float::from_double(value), order=@fixed.Little)
  @fixed.write_u16(buf, 1, order=@fixed.Little)
  @fixed.write_u16(buf, 0, order=@fixed.Little)
  let n = if name.length() < 16 { name.length() } else { 16 }
  for i in 0..<n {
    @fixed.write_u8(buf, name[i].to_int() & 0xFF)
  }
  for _ in n..<16 {
    @fixed.write_u8(buf, 0)
  }
  @fixed.write_u8(buf, 9) // MAV_PARAM_TYPE_REAL32
  buf.to_bytes()
}

///|
/// Pure deterministic state transition for MAVLink core microservices.
/// Returns the updated `MavPeerState` and outgoing `MavFrame` list.
pub fn mav_step(
  state : MavPeerState,
  event : MavEvent,
  now_us : Int64,
) -> (MavPeerState, Array[MavFrame]) {
  let out : Array[MavFrame] = []
  let mut seq = state.seq
  let mut last_hb = state.last_rx_hb_us
  let mut failsafe = state.failsafe_rtl
  let mut exp_cnt = state.expected_mission_count
  let mut next_seq = state.next_mission_seq
  let items : Array[MissionItem] = []
  for it in state.mission_items {
    items.push(it)
  }
  let params : Map[String, Double] = Map([])
  state.params.each(fn(k, v) { params[k] = v })
  match event {
    Tick =>
      if state.last_rx_hb_us > 0L &&
        now_us - state.last_rx_hb_us > state.hb_timeout_us {
        failsafe = true
      }
    RxHeartbeat => {
      last_hb = now_us
      failsafe = false
    }
    RxCommandLong(cmd_id) => {
      out.push(
        mk_frame(state, seq, msg_command_ack, encode_command_ack(cmd_id, 0)),
      )
      seq = seq + 1
    }
    RxMissionCount(count) => {
      items.clear()
      exp_cnt = count
      next_seq = 0
      if count <= 0 {
        out.push(mk_frame(state, seq, msg_mission_ack, encode_mission_ack(0)))
        seq = seq + 1
      } else {
        out.push(
          mk_frame(
            state,
            seq,
            msg_mission_request_int,
            encode_mission_request_int(0),
          ),
        )
        seq = seq + 1
      }
    }
    RxMissionItem(item) =>
      if item.seq == next_seq {
        items.push(item)
        next_seq = next_seq + 1
        if next_seq >= exp_cnt {
          out.push(mk_frame(state, seq, msg_mission_ack, encode_mission_ack(0)))
          seq = seq + 1
        } else {
          out.push(
            mk_frame(
              state,
              seq,
              msg_mission_request_int,
              encode_mission_request_int(next_seq),
            ),
          )
          seq = seq + 1
        }
      } else {
        // Re-request missing expected sequence on out-of-order / dropped packet
        out.push(
          mk_frame(
            state,
            seq,
            msg_mission_request_int,
            encode_mission_request_int(next_seq),
          ),
        )
        seq = seq + 1
      }
    RxParamSet(name~, value~) => {
      params[name] = value
      out.push(
        mk_frame(state, seq, msg_param_value, encode_param_value(name, value)),
      )
      seq = seq + 1
    }
  }
  let next_state : MavPeerState = {
    sys_id: state.sys_id,
    comp_id: state.comp_id,
    seq,
    last_rx_hb_us: last_hb,
    hb_timeout_us: state.hb_timeout_us,
    failsafe_rtl: failsafe,
    expected_mission_count: exp_cnt,
    next_mission_seq: next_seq,
    mission_items: items,
    params,
  }
  (next_state, out)
}
