// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRAPOL data blocks, HDLC, TPDU and the signalling messages (a port of `tetrapol_link.cpp`, written there from the public
//! PAS 0001-3-3 v2.0.6, 0001-3-2 v2.3.9 and 0001-3-4 v1.3.0). Key references are only read to tell a clear call from an encrypted
//! one: an encrypted call is never decoded and no key is ever used.

use super::codec::{DataFrame, PAYLOAD_BITS};
use std::fmt::Write;

const BLOCK_FRAMES_MAX: usize = 16;

fn fn_of(f: &DataFrame) -> i32 {
    i32::from(f.payload[0] & 1) | (i32::from(f.payload[1] & 1) << 1)
}

/// MSB-first field of a byte string (missing bytes read as zero).
pub fn field(t: &[u8], off: usize, n: usize) -> i32 {
    let mut v = 0;
    for i in 0..n {
        let b = off + i;
        let byte = t.get(b / 8).copied().unwrap_or(0);
        v = (v << 1) | i32::from((byte >> (7 - b % 8)) & 1);
    }
    v
}

/// Gathers data frames into data blocks.
#[derive(Default)]
pub struct BlockAssembler {
    fr: Vec<DataFrame>,
    ok: Vec<bool>,
    fns: Vec<i32>,
    bad: u32,
    pub repaired: u64,
}

impl BlockAssembler {
    pub fn reset(&mut self) {
        self.fr.clear();
        self.ok.clear();
        self.fns.clear();
        self.bad = 0;
    }
    fn finish(&mut self, data_frames: usize) -> Option<Vec<u8>> {
        let n = self.fr.len();
        if self.bad > 0 {
            if n < 3 || self.bad > 1 {
                self.reset();
                return None;
            }
            if let Some(k) = (0..n).rev().find(|&i| !self.ok[i])
                && k != n - 1
            {
                for b in 2..PAYLOAD_BITS {
                    let mut v = 0;
                    for i in 0..n {
                        if i != k {
                            v ^= self.fr[i].payload[b];
                        }
                    }
                    self.fr[k].payload[b] = v;
                }
                self.repaired += 1;
            }
        }
        let mut bytes = vec![0u8; data_frames * 8];
        for i in 0..data_frames.min(n) {
            for b in 0..64 {
                if self.fr[i].payload[2 + b] & 1 == 1 {
                    bytes[i * 8 + b / 8] |= 1 << (b % 8);
                }
            }
        }
        self.reset();
        Some(bytes)
    }
    fn add(&mut self, f: &DataFrame, ok: bool, fnv: i32) {
        self.fr.push(*f);
        self.ok.push(ok);
        self.fns.push(fnv);
    }
    /// A data frame (`ok`: it passed its checks); returns a whole block when one is complete.
    pub fn push(&mut self, f: &DataFrame, ok: bool) -> Option<Vec<u8>> {
        self.push_depth(f, ok, 0)
    }
    fn push_depth(&mut self, f: &DataFrame, ok: bool, depth: u32) -> Option<Vec<u8>> {
        if self.fr.len() > BLOCK_FRAMES_MAX {
            self.reset();
        }
        let fnv = if ok { fn_of(f) } else { -1 };
        if self.fr.is_empty() {
            if !ok {
                return None;
            }
            if fnv == 0 {
                self.add(f, true, 0);
                return self.finish(1);
            }
            if fnv == 1 {
                self.add(f, true, 1);
            }
            return None;
        }
        self.add(f, ok, fnv);
        let n = self.fr.len();
        if !ok {
            self.bad += 1;
            if self.bad > 1 {
                self.reset();
            }
            return None;
        }
        let retry = |s: &mut Self| {
            if depth == 0 {
                s.push_depth(f, true, 1)
            } else {
                None
            }
        };
        if n == 2 {
            if fnv == 3 {
                return self.finish(2);
            }
            if fnv == 2 {
                return None;
            }
            self.reset();
            return if fnv == 0 || fnv == 1 {
                retry(self)
            } else {
                None
            };
        }
        if fnv == 1 {
            let prev = self.fns[n - 2];
            if n > 3 && (prev == 2 || prev == -1) {
                return self.finish(n - 1);
            }
            self.reset();
            return retry(self);
        }
        if fnv == 0 {
            self.reset();
            return retry(self);
        }
        None
    }
}

/// A data block (a multiple of 8 bytes) as data frames (with the parity frame of a block of three or more).
pub fn block_frames(bytes: &[u8], scramble: i32, asb0: u8) -> Vec<DataFrame> {
    let n = bytes.len() / 8;
    let mut out = vec![DataFrame::default(); if n >= 3 { n + 1 } else { n }];
    for i in 0..n {
        for b in 0..64 {
            out[i].payload[2 + b] = (bytes[i * 8 + b / 8] >> (b % 8)) & 1;
        }
    }
    let set = |f: &mut DataFrame, v: u8| {
        f.payload[0] = v & 1;
        f.payload[1] = (v >> 1) & 1;
    };
    if n == 1 {
        set(&mut out[0], 0);
    } else if n == 2 {
        set(&mut out[0], 1);
        set(&mut out[1], 3);
    } else if n >= 3 {
        set(&mut out[0], 1);
        set(&mut out[1], 2);
        for f in out.iter_mut().take(n - 1).skip(2) {
            set(f, 3);
        }
        set(&mut out[n - 1], 2);
        set(&mut out[n], 1);
        for b in 2..PAYLOAD_BITS {
            let v = out[..n].iter().fold(0, |v, f| v ^ f.payload[b]);
            out[n].payload[b] = v;
        }
    }
    for f in out.iter_mut() {
        f.scramble = scramble;
        f.asb[0] = asb0 & 1;
    }
    out
}

fn fcs_run(bytes: &[u8], nbits: usize, zeros: usize) -> u32 {
    let mut r = 0u32;
    for i in 0..nbits + zeros {
        let mut bit = if i < nbits {
            u32::from((bytes[i / 8] >> (i % 8)) & 1)
        } else {
            0
        };
        if i < 16 {
            bit ^= 1;
        }
        r = (r << 1) | bit;
        if r & 0x10000 != 0 {
            r ^= 0x11021;
        }
    }
    r & 0xffff
}

pub fn fcs_ok(bytes: &[u8]) -> bool {
    bytes.len() >= 3 && fcs_run(bytes, bytes.len() * 8, 0) == 0xffff
}

fn put_fcs(b: &mut [u8], n: usize) {
    let f = fcs_run(b, n * 8, 16) ^ 0xffff;
    for i in 0..16 {
        let pos = n * 8 + i;
        if (f >> (15 - i)) & 1 == 1 {
            b[pos / 8] |= 1 << (pos % 8);
        }
    }
}

pub fn append_fcs(b: &mut Vec<u8>) {
    let n = b.len();
    b.extend([0, 0]);
    put_fcs(b, n);
}

#[derive(Clone, Debug, Default)]
pub struct Hdlc {
    pub z: i32,
    pub y: i32,
    pub x: i32,
    pub cmd: u8,
    pub info: Vec<u8>,
}

pub fn parse_hdlc(b: &[u8]) -> Option<Hdlc> {
    if b.len() < 5 || !fcs_ok(b) {
        return None;
    }
    Some(Hdlc {
        z: field(b, 0, 1),
        y: field(b, 1, 3),
        x: field(b, 4, 12),
        cmd: b[2],
        info: b[3..b.len() - 2].to_vec(),
    })
}

pub fn build_hdlc(z: i32, y: i32, x: i32, cmd: u8, info: &[u8], nbytes: usize) -> Vec<u8> {
    let mut b = vec![0u8; nbytes.max(5)];
    let nbytes = b.len();
    b[0] = (((z & 1) << 7) | ((y & 7) << 4) | ((x >> 8) & 15)) as u8;
    b[1] = (x & 255) as u8;
    b[2] = cmd;
    for (i, &v) in info.iter().enumerate().take(nbytes - 5) {
        b[3 + i] = v;
    }
    put_fcs(&mut b, nbytes - 2);
    b
}

pub const CMD_UI: u8 = 0x03;
pub const CMD_UI_VCH: u8 = 0xc3;
pub const CMD_UI_CD: u8 = 0xa3;

/// The TSDU of an HDLC frame (UI, or an unsegmented connection-oriented DT / DTE).
pub fn tsdu_of(h: &Hdlc) -> Option<Vec<u8>> {
    let d = &h.info;
    let n = d.len();
    if n == 0 || h.cmd == CMD_UI_VCH || h.cmd == CMD_UI_CD {
        return None;
    }
    let ext = (d[0] >> 7) & 1 == 1;
    let seg = (d[0] >> 6) & 1 == 1;
    if (h.cmd & 0xef) == CMD_UI || (h.cmd & 0xef) == 0x07 {
        if ext || seg {
            return None;
        }
        let t = if n > 3 {
            let len = usize::from(d[1]);
            if len < 1 || len > n - 2 {
                return None;
            }
            d[2..2 + len].to_vec()
        } else {
            d[1..].to_vec()
        };
        return (!t.is_empty()).then_some(t);
    }
    if h.cmd & 1 == 0 {
        let has = (d[0] >> 5) & 1 == 1;
        let code = d[0] & 0x1f;
        if ext || seg || !has || n < 3 || (code != 0x1b && code != 0x1c) {
            return None;
        }
        let len = usize::from(d[2]);
        if len < 1 || len > n - 3 {
            return None;
        }
        return Some(d[3..3 + len].to_vec());
    }
    None
}

pub fn ui_info(tsdu: &[u8], nbytes: usize) -> Vec<u8> {
    let mut v = vec![0u8];
    if nbytes > 8 {
        v.push(tsdu.len() as u8);
    }
    v.extend_from_slice(tsdu);
    v
}

pub fn ui_block_bytes(len: usize) -> usize {
    if len <= 2 {
        return 8;
    }
    let mut n = 16;
    while n - 7 < len {
        n += 8;
    }
    n
}

mod msg;
pub use msg::*;

mod text;
pub use text::*;

mod describe;
pub use describe::*;

#[cfg(test)]
mod tests;
