// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Viterbi {
    pub fn push(&mut self, a: f32, b: f32) {
        let (a, b) = (
            if a.is_finite() {
                a.clamp(-1e6, 1e6)
            } else {
                0.0
            },
            if b.is_finite() {
                b.clamp(-1e6, 1e6)
            } else {
                0.0
            },
        );
        let mut n = [-1e30f32; 64];
        let mut d = 0u64;
        for s in 0..64u32 {
            for bit in 0..2u32 {
                let reg = (bit << 6) | s;
                let t1 = par(reg & 0b1011011);
                let t2 = par(reg & 0b1111001);
                let add = (if t1 != 0 { -a } else { a }) + (if t2 != 0 { -b } else { b });
                let v = self.m[s as usize] + add;
                let ns = (reg >> 1) as usize;
                if v > n[ns] {
                    n[ns] = v;
                    if s & 1 != 0 {
                        d |= 1 << ns;
                    } else {
                        d &= !(1 << ns);
                    }
                }
            }
        }
        let best = n.iter().cloned().fold(-1e30f32, f32::max);
        for i in 0..64 {
            self.m[i] = n[i] - best;
        }
        self.dec.push(d);
    }

    pub(super) fn best_state(&self) -> usize {
        let mut b = 0;
        for i in 1..64 {
            if self.m[i] > self.m[b] {
                b = i;
            }
        }
        b
    }

    pub(super) fn trace(&mut self, keep: usize, out: &mut Vec<u8>) {
        let end = self.dec.len();
        let mut tmp = vec![0u8; end - self.emitted];
        let mut s = self.best_state();
        for step in (self.emitted + 1..=end).rev() {
            tmp[step - 1 - self.emitted] = ((s >> 5) & 1) as u8;
            let bit0 = ((self.dec[step - 1] >> s) & 1) as usize;
            s = ((s << 1) & 63) | bit0;
        }
        out.extend_from_slice(&tmp[..keep]);
        self.emitted += keep;
    }

    /// The bits that are decided (decision depth 96 steps).
    pub fn take(&mut self, out: &mut Vec<u8>) {
        while self.dec.len() - self.emitted > 96 + 48 {
            self.trace(48, out);
            if self.emitted > 4096 {
                self.dec.drain(..self.emitted);
                self.emitted = 0;
            }
        }
    }

    /// Everything left, from the best end state.
    pub fn flush(&mut self, out: &mut Vec<u8>) {
        if self.dec.len() > self.emitted {
            let n = self.dec.len() - self.emitted;
            self.trace(n, out);
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Enc(pub(super) u32);
impl Enc {
    pub(super) fn bit(&mut self, b: u8) -> (u8, u8) {
        self.0 = (self.0 >> 1) | ((b as u32) << 6);
        (par(self.0 & 0b1011011) as u8, par(self.0 & 0b1111001) as u8)
    }
}

// ---- STANAG 5066 D_PDU ----
#[derive(Clone, Debug, PartialEq)]
pub struct D5066 {
    pub typ: i32,
    pub type_name: &'static str,
    pub eot: i32,
    pub src: String,
    pub dst: String,
    pub header_bytes: usize,
    pub payload: usize,
    pub data_crc_ok: bool,
    /// The first bytes of a C_PDU segment, hex.
    pub hex: String,
}

pub fn d5066_type_name(t: i32) -> &'static str {
    match t {
        0 => "DATA_ONLY",
        1 => "ACK_ONLY",
        2 => "DATA_ACK",
        3 => "RESET_WIN_RESYNC",
        4 => "EXP_DATA_ONLY",
        5 => "EXP_ACK_ONLY",
        6 => "MANAGEMENT",
        7 => "NON_ARQ_DATA",
        8 => "EXP_NON_ARQ_DATA",
        15 => "WARNING",
        _ => "reserved",
    }
}

pub fn crc5066_header(p: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in p {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x9299
            } else {
                c >> 1
            };
        }
    }
    c
}

pub fn crc5066_data(p: &[u8]) -> u32 {
    let mut c: u32 = 0;
    for &b in p {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xF3A4_E550
            } else {
                c >> 1
            };
        }
    }
    c
}

/// Finds D_PDUs in a stream of bits (each byte sent least significant bit first).
#[derive(Default, Clone)]
pub struct Parser5066 {
    pub(super) buf: Vec<u8>,
    pub(super) window: u32,
    pub(super) want: i32,
    pub(super) started: bool,
}

impl Parser5066 {
    pub fn push_bit(&mut self, b: u8, out: &mut Vec<D5066>) {
        self.window = (self.window >> 1) | (((b & 1) as u32) << 15);
        if !self.started {
            self.want = -1;
            self.started = true;
        }
        if self.want < 0 {
            if self.window & 0xFFFF == 0xEB90 {
                self.want = 8;
                self.buf.clear();
                self.buf.extend_from_slice(&[0x90, 0xEB]);
            }
            return;
        }
        self.want -= 1;
        if self.want == 0 {
            self.buf.push(((self.window >> 8) & 0xFF) as u8);
            self.want = 8;
            if self.buf.len() > 1200 {
                self.buf.clear();
                self.want = -1;
                return;
            }
            self.try_parse(out);
        }
    }

    pub(super) fn try_parse(&mut self, out: &mut Vec<D5066>) {
        let b = &self.buf;
        if b.len() < 6 {
            return;
        }
        let hs = (b[5] & 0x1F) as usize;
        let asz = (b[5] >> 5) as usize;
        let hdr_end = hs + asz + 2;
        if hs < 4 {
            self.want = -1;
            return;
        }
        if hdr_end > b.len() {
            return;
        }
        let c = crc5066_header(&b[2..hs + asz]);
        let got = b[hs + asz] as u16 | ((b[hs + asz + 1] as u16) << 8);
        if c != got {
            self.want = -1;
            self.buf.clear();
            return;
        }
        let typ = (b[2] >> 4) as i32;
        let addr = crate::common::hex(&b[6..6 + asz]);
        let half = addr.len() / 2;
        let mut seg = 0usize;
        if matches!(typ, 0 | 2 | 4 | 7 | 8) {
            if 6 + asz + 1 >= b.len() {
                return;
            }
            seg = (((b[6 + asz] & 3) as usize) << 8) | b[7 + asz] as usize;
        }
        let total = hdr_end + if seg > 0 { seg + 4 } else { 0 };
        if b.len() < total {
            return;
        }
        let mut d = D5066 {
            typ,
            type_name: d5066_type_name(typ),
            eot: b[4] as i32,
            src: addr[half..].to_string(),
            dst: addr[..half].to_string(),
            header_bytes: hdr_end,
            payload: seg,
            data_crc_ok: false,
            hex: String::new(),
        };
        if seg > 0 {
            let p = &b[hdr_end..hdr_end + seg];
            let got32 = u32::from_le_bytes([
                b[hdr_end + seg],
                b[hdr_end + seg + 1],
                b[hdr_end + seg + 2],
                b[hdr_end + seg + 3],
            ]);
            d.data_crc_ok = crc5066_data(p) == got32;
            d.hex = crate::common::hex(&p[..seg.min(32)]);
        }
        out.push(d);
        self.want = -1;
        self.buf.clear();
    }
}

/// Payload bytes as a STANAG 5066 NON_ARQ_DATA D_PDU (for tests).
pub fn make_5066_non_arq(payload: &[u8], src: u16, dst: u16) -> Vec<u8> {
    let (asz, hs) = (4usize, 12usize);
    let mut o = vec![0x90, 0xEB, 7 << 4, 0, 60, ((asz << 5) | hs) as u8];
    o.extend_from_slice(&[(dst >> 8) as u8, dst as u8, (src >> 8) as u8, src as u8]);
    let seg = payload.len().min(1023);
    o.push(((seg >> 8) & 3) as u8);
    o.push(seg as u8);
    while o.len() < hs + asz {
        o.push(0);
    }
    let c = crc5066_header(&o[2..hs + asz]);
    o.push(c as u8);
    o.push((c >> 8) as u8);
    o.extend_from_slice(&payload[..seg]);
    o.extend_from_slice(&crc5066_data(&payload[..seg]).to_le_bytes());
    o
}

// ---- Generator ----
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SerialStd {
    Mil110,
    Stanag4285,
}

#[derive(Clone, Debug)]
pub struct SerialGenCfg {
    pub std: SerialStd,
    /// 110: 75 .. 4800; 4285: 75 .. 3600 (see `coded`).
    pub bps: i32,
    pub long_intl: bool,
    /// 4285 only: false = the uncoded 1200 / 2400 / 3600 formats.
    pub coded: bool,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl SerialGenCfg {
    pub fn new(std: SerialStd, bps: i32) -> Self {
        SerialGenCfg {
            std,
            bps,
            long_intl: false,
            coded: true,
            lead_sec: 0.05,
            tail_sec: 0.05,
        }
    }
}

pub(super) fn bits_to_sym110(ch: &[u8], m: &Mil110Mode) -> Vec<i32> {
    const G8: [i32; 8] = [0, 1, 3, 2, 7, 6, 4, 5];
    const G4: [i32; 4] = [0, 1, 3, 2];
    ch.chunks_exact(m.bits_per_sym)
        .map(|c| match m.bits_per_sym {
            3 => G8[(c[0] * 4 + c[1] * 2 + c[2]) as usize],
            2 => G4[(c[0] * 2 + c[1]) as usize] * 2,
            _ => c[0] as i32 * 4,
        })
        .collect()
}

/// 75 bit/s: channel symbol (0 .. 3) to 32 tribits, normal or exceptional set.
pub(super) fn sym75(val: usize, excep: bool) -> [i32; 32] {
    const N: [[i32; 4]; 4] = [[0, 0, 0, 0], [0, 4, 0, 4], [0, 0, 4, 4], [0, 4, 4, 0]];
    const E: [[i32; 8]; 4] = [
        [0, 0, 0, 0, 4, 4, 4, 4],
        [0, 4, 0, 4, 4, 0, 4, 0],
        [0, 0, 4, 4, 4, 4, 0, 0],
        [0, 4, 4, 0, 4, 0, 0, 4],
    ];
    let mut o = [0; 32];
    for (i, v) in o.iter_mut().enumerate() {
        *v = if excep {
            E[val & 3][i & 7]
        } else {
            N[val & 3][i & 3]
        };
    }
    o
}

pub(super) fn interleave_110(coded: &[u8], rows: usize, cols: usize, bps: i32) -> Vec<u8> {
    let block = rows * cols;
    let (row_step, col_dec) = if bps == 75 { (7, 7) } else { (9, 17) };
    let mut ch = vec![0u8; coded.len()];
    for b in 0..coded.len() / block {
        let mut mat = vec![0u8; block];
        let (mut row, mut col, mut cnt) = (0, 0, 0);
        for i in 0..block {
            mat[row * cols + col] = coded[b * block + i];
            row = (row + row_step) % rows;
            cnt += 1;
            if cnt == rows {
                cnt = 0;
                row = 0;
                col += 1;
            }
        }
        let (mut row, mut col, mut col_start) = (0, 0, 0);
        for i in 0..block {
            ch[b * block + i] = mat[row * cols + col];
            row += 1;
            col = (col + cols - (col_dec % cols)) % cols;
            if row == rows {
                row = 0;
                col_start += 1;
                col = col_start % cols;
            }
        }
    }
    ch
}

pub(super) fn deinterleave_110(soft: &[f32], rows: usize, cols: usize, bps: i32) -> Vec<f32> {
    let block = rows * cols;
    let (row_step, col_dec) = if bps == 75 { (7, 7) } else { (9, 17) };
    let mut mat = vec![0f32; block];
    let (mut row, mut col, mut col_start) = (0, 0, 0);
    for &v in soft.iter().take(block) {
        mat[row * cols + col] = v;
        row += 1;
        col = (col + cols - (col_dec % cols)) % cols;
        if row == rows {
            row = 0;
            col_start += 1;
            col = col_start % cols;
        }
    }
    let mut coded = vec![0f32; block];
    let (mut row, mut col, mut cnt) = (0, 0, 0);
    for c in coded.iter_mut() {
        *c = mat[row * cols + col];
        row = (row + row_step) % rows;
        cnt += 1;
        if cnt == rows {
            cnt = 0;
            row = 0;
            col += 1;
        }
    }
    coded
}

/// The 15 x 32 symbol preamble segments of a 110 transmission, `count` down to 0.
pub(super) fn preamble110(d1: i32, d2: i32, segs: usize) -> Vec<i32> {
    let mut syms = Vec::new();
    for s in (0..segs).rev() {
        let seq = [
            0,
            1,
            3,
            0,
            1,
            3,
            1,
            2,
            0,
            d1,
            d2,
            count_sym(s >> 4),
            count_sym(s >> 2),
            count_sym(s),
            0,
        ];
        let mut idx = 0;
        for &q in &seq {
            for k in 0..32 {
                syms.push((pre_tribit(q, k) + SYNC_SCR[idx % 32]) % 8);
                idx += 1;
            }
        }
    }
    syms
}
