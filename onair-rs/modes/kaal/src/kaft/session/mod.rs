// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receive side of the KAFT session layer (`core/src/kaft/kaft_session.cpp`): the control messages a one-way sender uses (OPEN, START, FINISH,
//! ABORT), their framing in control frames, BLAKE2s-256 (RFC 7693) and SHA-256 for the whole-file check, and byte-range bookkeeping.

use super::frame::{self, CTRL_MAX_BLOCKS, CTRL_PROFILE, FrameHeader, FrameSpec, FrameType};

pub type Hash32 = [u8; 32];

pub const MSG_OPEN: u8 = 1;
pub const MSG_START: u8 = 3;
pub const MSG_FINISH: u8 = 4;
pub const MSG_ABORT: u8 = 7;

// ---------------------------------------------------------------- byte ranges

#[derive(Clone, Debug, Default)]
pub struct RangeSet {
    r: Vec<(u64, u64)>,
}

impl RangeSet {
    pub fn add(&mut self, mut a: u64, mut b: u64) {
        if a >= b {
            return;
        }
        let mut out = Vec::with_capacity(self.r.len() + 1);
        let mut placed = false;
        for &(s, e) in &self.r {
            if e < a {
                out.push((s, e));
            } else if s > b {
                if !placed {
                    out.push((a, b));
                    placed = true;
                }
                out.push((s, e));
            } else {
                a = a.min(s);
                b = b.max(e);
            }
        }
        if !placed {
            out.push((a, b));
        }
        self.r = out;
    }
    pub fn covers(&self, a: u64, b: u64) -> bool {
        a >= b || self.r.iter().any(|&(s, e)| s <= a && e >= b)
    }
    pub fn total(&self) -> u64 {
        self.r.iter().map(|(s, e)| e - s).sum()
    }
    pub fn clear(&mut self) {
        self.r.clear();
    }
}

// ---------------------------------------------------------------- messages

struct Wr(Vec<u8>);

impl Wr {
    fn u8(&mut self, x: u8) {
        self.0.push(x);
    }
    fn u16(&mut self, x: u16) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u32(&mut self, x: u32) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u64(&mut self, x: u64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn str(&mut self, s: &str, max: usize) {
        let b = &s.as_bytes()[..s.len().min(max)];
        self.u8(b.len() as u8);
        self.0.extend_from_slice(b);
    }
}

struct Rd<'a> {
    p: &'a [u8],
    pos: usize,
    ok: bool,
}

impl<'a> Rd<'a> {
    fn new(p: &'a [u8]) -> Self {
        Rd {
            p,
            pos: 0,
            ok: true,
        }
    }
    fn take(&mut self, n: usize) -> &'a [u8] {
        if self.pos + n > self.p.len() {
            self.ok = false;
            return &[];
        }
        let s = &self.p[self.pos..self.pos + n];
        self.pos += n;
        s
    }
    fn u8(&mut self) -> u8 {
        self.take(1).first().copied().unwrap_or(0)
    }
    fn u16(&mut self) -> u16 {
        let b = self.take(2);
        if b.len() == 2 {
            u16::from_le_bytes([b[0], b[1]])
        } else {
            0
        }
    }
    fn u32(&mut self) -> u32 {
        let b = self.take(4);
        if b.len() == 4 {
            u32::from_le_bytes([b[0], b[1], b[2], b[3]])
        } else {
            0
        }
    }
    fn u64(&mut self) -> u64 {
        u64::from(self.u32()) | (u64::from(self.u32()) << 32)
    }
    fn str(&mut self) -> String {
        let n = usize::from(self.u8());
        String::from_utf8_lossy(self.take(n)).into_owned()
    }
    fn hash(&mut self) -> Hash32 {
        let mut h = [0u8; 32];
        let b = self.take(32);
        if b.len() == 32 {
            h.copy_from_slice(b);
        }
        h
    }
}

fn base_name(s: &str) -> &str {
    s.rsplit(['/', '\\']).next().unwrap_or(s)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct OpenMsg {
    pub session: u16,
    pub call_tx: String,
    pub call_rx: String,
    pub width: u8,
    pub file_name: String,
    pub payload_size: u64,
    pub orig_size: u64,
    pub hash_code: u8,
    pub hash: Hash32,
    pub compression: u8,
    pub start_profile: u8,
    pub resume_offset: u32,
    pub block_size: u16,
}

pub fn encode_open(m: &OpenMsg) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_OPEN);
    w.u16(m.session);
    w.str(&m.call_tx, 12);
    w.str(&m.call_rx, 12);
    w.u8(m.width);
    w.str(base_name(&m.file_name), 96);
    w.u64(m.payload_size);
    w.u64(m.orig_size);
    w.u8(m.hash_code);
    w.0.extend_from_slice(&m.hash);
    w.u8(m.compression);
    w.u8(m.start_profile);
    w.u32(m.resume_offset);
    w.u16(m.block_size);
    w.0
}

pub fn decode_open(b: &[u8]) -> Option<OpenMsg> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_OPEN {
        return None;
    }
    let m = OpenMsg {
        session: r.u16(),
        call_tx: r.str(),
        call_rx: r.str(),
        width: r.u8(),
        file_name: r.str(),
        payload_size: r.u64(),
        orig_size: r.u64(),
        hash_code: r.u8(),
        hash: r.hash(),
        compression: r.u8(),
        start_profile: r.u8(),
        resume_offset: r.u32(),
        block_size: r.u16(),
    };
    r.ok.then_some(m)
}

pub fn encode_start(session: u16, profile: u8) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_START);
    w.u16(session);
    w.u8(profile);
    w.0
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FinishMsg {
    pub session: u16,
    pub payload_size: u64,
    pub hash_code: u8,
    pub hash: Hash32,
    pub orig_hash: Hash32,
}

pub fn encode_finish(m: &FinishMsg) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_FINISH);
    w.u16(m.session);
    w.u64(m.payload_size);
    w.u8(m.hash_code);
    w.0.extend_from_slice(&m.hash);
    w.0.extend_from_slice(&m.orig_hash);
    w.0
}

pub fn decode_finish(b: &[u8]) -> Option<FinishMsg> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_FINISH {
        return None;
    }
    let m = FinishMsg {
        session: r.u16(),
        payload_size: r.u64(),
        hash_code: r.u8(),
        hash: r.hash(),
        orig_hash: r.hash(),
    };
    r.ok.then_some(m)
}

/// Session id of an ABORT.
pub fn decode_abort(b: &[u8]) -> Option<u16> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_ABORT {
        return None;
    }
    let s = r.u16();
    r.ok.then_some(s)
}

/// A control message in a control frame (P1 blocks, a 2-byte length in front).
pub fn frame_for_ctrl(
    msg: &[u8],
    session: u16,
    frame_no: u16,
    width: usize,
    callsign: &str,
) -> FrameSpec {
    let mut fs = FrameSpec {
        header: FrameHeader {
            width,
            profile: CTRL_PROFILE,
            kind: FrameType::Ctrl,
            session,
            frame_no,
            last_in_burst: true,
            callsign: callsign.into(),
            ..FrameHeader::default()
        },
        blocks: Vec::new(),
    };
    let mut data = (msg.len() as u16).to_le_bytes().to_vec();
    data.extend_from_slice(msg);
    let per = frame::payload_bytes(CTRL_PROFILE);
    if data.len().div_ceil(per) > CTRL_MAX_BLOCKS {
        return fs;
    }
    fs.blocks = data.chunks(per).map(|c| c.to_vec()).collect();
    fs
}

/// The message of a control frame whose blocks all passed.
pub fn msg_from_blocks(blocks: &[Option<Vec<u8>>]) -> Option<Vec<u8>> {
    let mut data = Vec::new();
    for b in blocks {
        data.extend_from_slice(b.as_ref()?);
    }
    if data.len() < 2 {
        return None;
    }
    let len = usize::from(u16::from_le_bytes([data[0], data[1]]));
    (len <= data.len() - 2).then(|| data[2..2 + len].to_vec())
}

/// A file name from the air made safe (no path, no leading dot, a small character set, at most 100 characters, no reserved device name).
pub fn safe_name(input: &str) -> String {
    let s = base_name(input);
    let mut o: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || ".-_()+ ".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    o = o
        .trim_start_matches(['.', ' '])
        .trim_end_matches(['.', ' '])
        .to_string();
    if o.len() > 100 {
        let ext = o
            .rfind('.')
            .filter(|&d| o.len() - d <= 12)
            .map(|d| o[d..].to_string())
            .unwrap_or_default();
        o = format!("{}{}", &o[..100 - ext.len()], ext);
    }
    if o.is_empty() {
        o = "received.bin".into();
    }
    let stem = o.split('.').next().unwrap_or("").to_ascii_uppercase();
    if [
        "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "LPT1", "LPT2", "LPT3",
    ]
    .contains(&stem.as_str())
    {
        o = format!("_{o}");
    }
    o
}

mod hash;
#[cfg(test)]
mod tests;

pub use hash::{blake2s256, hash_bytes, sha256};
