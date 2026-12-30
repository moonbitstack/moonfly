// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

// Pure Sans-I/O MAVLink v1/v2 binary framing, payload zero-trimming,
// CRC-16/MCRF4XX (X.25) with per-message `crc_extra`, optional link signing
// via open `MavSigner` trait, and bounded streaming `MavDecoder`.

///|
/// MAVLink v1 start-of-frame marker (`0xFE`).
pub let mav_stx_v1 : Int32 = 0xFE

///|
/// MAVLink v2 start-of-frame marker (`0xFD`).
pub let mav_stx_v2 : Int32 = 0xFD

///|
/// Incompatibility flag indicating a 13-byte signature trailer is appended.
pub let mav_iflag_signed : Int32 = 0x01

///|
/// Framing errors returned by `MavFrame::decode` and `MavDecoder::push`.
#derive(Eq, @debug.Debug)
pub(all) suberror MavError {
  Truncated
  BadMagic(Int32)
  BadChecksum(got~ : Int32, want~ : Int32)
  BadSignature
  Exceeded(Int32)
}

///|
/// Open link-authentication hook for MAVLink v2 13-byte signature trailers.
pub(open) trait MavSigner {
  fn link_id(Self) -> Int32
  fn sign(Self, BytesView, Int64) -> Bytes
  fn verify(Self, BytesView, BytesView) -> Bool
}

///|
/// Decoded or outgoing MAVLink v1/v2 frame.
#derive(Eq, @debug.Debug)
pub(all) struct MavFrame {
  version : Int32
  incompat_flags : Int32
  compat_flags : Int32
  seq : Int32
  sys_id : Int32
  comp_id : Int32
  msg_id : Int32
  payload : Bytes
  crc_extra : Int32
}

///|
/// Computes MAVLink CRC-16/MCRF4XX (X.25) over `data` optionally folding `crc_extra`.
pub fn crc16_mcrf4xx(data : BytesView, crc_extra~ : Int32 = -1) -> Int32 {
  let mut crc = 0xFFFF
  for i in 0..<data.length() {
    let b = data[i].to_int()
    let mut tmp = b ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
  }
  if crc_extra >= 0 {
    let mut tmp = (crc_extra & 0xFF) ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
  }
  crc & 0xFFFF
}

///|
/// Returns the trimmed payload length removing trailing zero bytes (MAVLink v2).
/// Always retains at least 1 byte when non-empty if `min_len == 1`, or 0.
pub fn trim_trailing_zeros(payload : BytesView) -> Int32 {
  let mut end = payload.length()
  while end > 0 && payload[end - 1].to_int() == 0 {
    end = end - 1
  }
  end
}

///|
/// Restores a zero-trimmed MAVLink v2 payload back to `full_len` bytes.
pub fn pad_payload_zeros(payload : BytesView, full_len : Int32) -> Bytes {
  let target = full_len.to_int()
  let buf = Buffer(capacity=target)
  let copy_n = if payload.length() < target { payload.length() } else { target }
  for i in 0..<copy_n {
    buf.write_byte(payload[i])
  }
  for _ in copy_n..<target {
    buf.write_byte(b'\x00')
  }
  buf.to_bytes()
}

///|
/// Encodes a `MavFrame` (v1 or v2) into wire bytes using `@moonvar/fixed` LE
/// primitives, optional v2 trailing-zero trimming, and optional `MavSigner`.
pub fn MavFrame::encode(
  self : MavFrame,
  signer? : &MavSigner,
  timestamp_48~ : Int64 = 0L,
) -> Bytes {
  let is_v2 = self.version == 2
  let pay_len = if is_v2 {
    trim_trailing_zeros(self.payload[:])
  } else {
    self.payload.length()
  }
  let mut iflags = self.incompat_flags
  match signer {
    Some(_) => if is_v2 { iflags = iflags | mav_iflag_signed }
    None => ()
  }
  let buf = Buffer(capacity=pay_len + 25)
  if is_v2 {
    @fixed.write_u8(buf, mav_stx_v2)
    @fixed.write_u8(buf, pay_len)
    @fixed.write_u8(buf, iflags)
    @fixed.write_u8(buf, self.compat_flags)
    @fixed.write_u8(buf, self.seq)
    @fixed.write_u8(buf, self.sys_id)
    @fixed.write_u8(buf, self.comp_id)
    @fixed.write_u24(buf, self.msg_id, order=@fixed.Little)
  } else {
    @fixed.write_u8(buf, mav_stx_v1)
    @fixed.write_u8(buf, pay_len)
    @fixed.write_u8(buf, self.seq)
    @fixed.write_u8(buf, self.sys_id)
    @fixed.write_u8(buf, self.comp_id)
    @fixed.write_u8(buf, self.msg_id & 0xFF)
  }
  for i in 0..<pay_len {
    buf.write_byte(self.payload[i])
  }
  let partial = buf.to_bytes()
  let crc = crc16_mcrf4xx(partial[1:], crc_extra=self.crc_extra)
  @fixed.write_u16(buf, crc, order=@fixed.Little)
  match signer {
    Some(s) =>
      if is_v2 {
        let with_crc = buf.to_bytes()
        @fixed.write_u8(buf, s.link_id())
        let ts = timestamp_48 & 0xFFFF_FFFF_FFFFL
        for sh in 0..<6 {
          @fixed.write_u8(buf, ((ts >> (sh * 8)) & 0xFFL).to_int())
        }
        let sig = s.sign(with_crc[:], ts)
        for i in 0..<6 {
          let b = if i < sig.length() { sig[i] } else { b'\x00' }
          buf.write_byte(b)
        }
      }
    None => ()
  }
  buf.to_bytes()
}

///|
/// Decodes one complete MAVLink v1 or v2 frame from `raw`, checking magic,
/// length bounds, `CRC-16/MCRF4XX` + `crc_extra`, and optional `MavSigner`.
/// Returns `(frame, bytes_consumed)`.
pub fn MavFrame::decode(
  raw : BytesView,
  crc_extra_lookup : (Int32) -> Int32,
  signer? : &MavSigner,
) -> (MavFrame, Int32) raise MavError {
  if raw.length() < 8 {
    raise Truncated
  }
  let magic = raw[0].to_int()
  if magic == mav_stx_v2 {
    if raw.length() < 12 {
      raise Truncated
    }
    let pay_len = raw[1].to_int()
    let iflags = raw[2].to_int()
    let cflags = raw[3].to_int()
    let seq = raw[4].to_int()
    let sys_id = raw[5].to_int()
    let comp_id = raw[6].to_int()
    let msg_id = match @fixed.read_u24(raw, at=7, order=@fixed.Little) {
      Some(v) => v
      None => raise Truncated
    }
    let signed = (iflags & mav_iflag_signed) != 0
    let sig_len = if signed { 13 } else { 0 }
    let total = 10 + pay_len + 2 + sig_len
    if raw.length() < total {
      raise Truncated
    }
    let crc_pos = 10 + pay_len
    let got_crc = match @fixed.read_u16(raw, at=crc_pos, order=@fixed.Little) {
      Some(v) => v
      None => raise Truncated
    }
    let extra = crc_extra_lookup(msg_id)
    let want_crc = crc16_mcrf4xx(raw[1:crc_pos], crc_extra=extra)
    if got_crc != want_crc {
      raise BadChecksum(got=got_crc, want=want_crc)
    }
    match signer {
      Some(s) =>
        if signed {
          let sig_view = raw[crc_pos + 2:total]
          if !s.verify(raw[:crc_pos + 2], sig_view) {
            raise BadSignature
          }
        }
      None => ()
    }
    let pbuf = Buffer(capacity=pay_len)
    for i in 0..<pay_len {
      pbuf.write_byte(raw[10 + i])
    }
    (
      {
        version: 2,
        incompat_flags: iflags,
        compat_flags: cflags,
        seq,
        sys_id,
        comp_id,
        msg_id,
        payload: pbuf.to_bytes(),
        crc_extra: extra,
      },
      total,
    )
  } else if magic == mav_stx_v1 {
    let pay_len = raw[1].to_int()
    let total = 6 + pay_len + 2
    if raw.length() < total {
      raise Truncated
    }
    let crc_pos = 6 + pay_len
    let got_crc = match @fixed.read_u16(raw, at=crc_pos, order=@fixed.Little) {
      Some(v) => v
      None => raise Truncated
    }
    let msg_id = raw[5].to_int()
    let extra = crc_extra_lookup(msg_id)
    let want_crc = crc16_mcrf4xx(raw[1:crc_pos], crc_extra=extra)
    if got_crc != want_crc {
      raise BadChecksum(got=got_crc, want=want_crc)
    }
    let pbuf = Buffer(capacity=pay_len)
    for i in 0..<pay_len {
      pbuf.write_byte(raw[6 + i])
    }
    (
      {
        version: 1,
        incompat_flags: 0,
        compat_flags: 0,
        seq: raw[2].to_int(),
        sys_id: raw[3].to_int(),
        comp_id: raw[4].to_int(),
        msg_id,
        payload: pbuf.to_bytes(),
        crc_extra: extra,
      },
      total,
    )
  } else {
    raise BadMagic(magic)
  }
}

///|
/// Bounded streaming MAVLink frame decoder preventing unbounded memory growth.
pub struct MavDecoder {
  buf : Array[Byte]
  max_buf : Int32
  crc_extra_lookup : (Int32) -> Int32
}

///|
/// Creates a `MavDecoder` with default `max_buf = 2048` bytes.
pub fn MavDecoder::new(
  crc_extra_lookup : (Int32) -> Int32,
  max_buf~ : Int32 = 2048,
) -> MavDecoder {
  { buf: [], max_buf, crc_extra_lookup, }
}

///|
/// Feeds bytes into the decoder buffer and extracts all valid complete frames,
/// resynchronizing past leading garbage bytes while enforcing `max_buf`.
pub fn MavDecoder::push(
  self : MavDecoder,
  chunk : BytesView,
) -> Array[MavFrame] raise MavError {
  if self.buf.length() + chunk.length() > self.max_buf.to_int() {
    raise Exceeded(self.buf.length() + chunk.length())
  }
  for i in 0..<chunk.length() {
    self.buf.push(chunk[i])
  }
  let out : Array[MavFrame] = []
  while !self.buf.is_empty() {
    let b0 = self.buf[0].to_int()
    if b0 != mav_stx_v1 && b0 != mav_stx_v2 {
      let _ = self.buf.remove(0)
      continue
    }
    let tmp = Buffer(capacity=self.buf.length())
    for b in self.buf {
      tmp.write_byte(b)
    }
    let bytes = tmp.to_bytes()
    try MavFrame::decode(bytes[:], self.crc_extra_lookup) catch {
      Truncated => break
      _ => {
        let _ = self.buf.remove(0)
      }
    } noraise {
      (frame, used) => {
        out.push(frame)
        let n_used = used.to_int()
        for _ in 0..<n_used {
          if !self.buf.is_empty() {
            let _ = self.buf.remove(0)
          }
        }
      }
    }
  }
  out
}
