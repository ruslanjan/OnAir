// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-S (BS satellite television, ARIB STD-B20) frame, TMCC and coding (port of `core/src/isdbs/isdbs.cpp` and
//! `isdbs_fec.cpp`). Written there from ITU-R BO.1408-1, ARIB TR-B15 and STD-B21; `docs/ISDBS.md` of the C++ tree
//! lists what comes from which document and what is that code's own reading (the bit order inside some TMCC
//! fields, where the dummy slots sit, the burst PN sequence, the 2 super-frame TMCC lead). Nothing has been tried
//! on a real BS transponder.
//!
//! 28.86 Msymbol/s, roll-off 0.35; a frame of 39936 symbols: a 192 symbol BPSK header (W1, 64 TMCC bits, W2 / W3
//! through the rate 1/2 code) and 38976 data symbols with a 4 symbol BPSK burst after every 203; 48 slots of one
//! 204 byte packet each (203 bytes sent); 8 frames a super-frame; RS(204,188), energy dispersal over the
//! super-frame, byte interleaving across its 8 frames; one K = 7 code through the frame with the DVB-S puncturing
//! restarted at each group of slots; TC8PSK 2/3 as the rate 1/2 code on one bit of each pair and one uncoded bit.
use crate::isdbt::fec::RS;
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

pub const SYMBOL_RATE: f64 = 28.860e6;
pub const ROLL_OFF: f64 = 0.35;
pub const FRAME_SYMS: usize = 39936;
pub const HEADER_SYMS: usize = 192;
pub const HEADER_BITS: usize = 96;
pub const DATA_SYMS: usize = 38976;
pub const BLOCKS: usize = 192;
pub const BLOCK_DATA: usize = 203;
pub const BURST_SYMS: usize = 4;
pub const BLOCK_SYMS: usize = BLOCK_DATA + BURST_SYMS;
pub const SLOTS: usize = 48;
pub const SLOT_BYTES: usize = 203;
pub const SLOT_SYMS: usize = DATA_SYMS / SLOTS;
pub const FRAMES_PER_SUPER: usize = 8;
pub const MAX_STREAMS: usize = 8;
pub const MAX_GROUPS: usize = 4;
pub const TMCC_BITS: usize = 384;
pub const TMCC_CODED: usize = 512;
pub const W1: u16 = 0x1B95;
pub const W2: u16 = 0xA340;
pub const W3: u16 = 0x5CBF;
pub const FRAME_SECONDS: f64 = FRAME_SYMS as f64 / SYMBOL_RATE;
pub const W1_TAIL_POS: usize = 12;
pub const W2_TAIL_POS: usize = 172;

pub const UNUSED: u8 = 0;
pub const BPSK12: u8 = 1;
pub const QPSK12: u8 = 2;
pub const QPSK23: u8 = 3;
pub const QPSK34: u8 = 4;
pub const QPSK56: u8 = 5;
pub const QPSK78: u8 = 6;
pub const TC8PSK23: u8 = 7;
pub const DUMMY_WORD: u8 = 15;

pub fn mod_name(m: u8) -> &'static str {
    match m {
        BPSK12 => "BPSK 1/2",
        QPSK12 => "QPSK 1/2",
        QPSK23 => "QPSK 2/3",
        QPSK34 => "QPSK 3/4",
        QPSK56 => "QPSK 5/6",
        QPSK78 => "QPSK 7/8",
        TC8PSK23 => "TC8PSK 2/3",
        _ => "unused",
    }
}
pub fn is_mod(m: u8) -> bool {
    (BPSK12..=TC8PSK23).contains(&m)
}
pub fn efficiency_rank(m: u8) -> u8 {
    if is_mod(m) { TC8PSK23 - m } else { 99 }
}
pub fn slot_unit(m: u8) -> usize {
    match m {
        BPSK12 => 4,
        QPSK12 => 2,
        QPSK23 => 3,
        QPSK34 => 4,
        QPSK56 => 6,
        QPSK78 => 8,
        _ => 1,
    }
}
pub fn slot_active(m: u8) -> usize {
    match m {
        QPSK23 => 2,
        QPSK34 => 3,
        QPSK56 => 5,
        QPSK78 => 7,
        _ => 1,
    }
}
/// Trellis steps of a group of `count` slots.
pub fn group_steps(m: u8, count: usize) -> usize {
    if !is_mod(m) {
        return 0;
    }
    let packets = count / slot_unit(m) * slot_active(m);
    if m == TC8PSK23 {
        packets * SLOT_SYMS
    } else {
        packets * SLOT_BYTES * 8
    }
}
/// Transport stream bit rate of one assigned slot.
pub fn slot_ts_bitrate(m: u8) -> f64 {
    if !is_mod(m) {
        return 0.0;
    }
    slot_active(m) as f64 / slot_unit(m) as f64 * 188.0 * 8.0 / FRAME_SECONDS
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tmcc {
    pub valid: bool,
    pub change: u8,
    pub mode: [u8; MAX_GROUPS],
    pub count: [usize; MAX_GROUPS],
    pub slot_ts: [u8; SLOTS],
    pub ts_id: [u16; MAX_STREAMS],
    pub ews: bool,
    pub uplink: u8,
}

impl Default for Tmcc {
    fn default() -> Self {
        Tmcc {
            valid: false,
            change: 0,
            mode: [0; MAX_GROUPS],
            count: [0; MAX_GROUPS],
            slot_ts: [0; SLOTS],
            ts_id: [0xFFFF; MAX_STREAMS],
            ews: false,
            uplink: 0,
        }
    }
}

fn put(o: &mut Vec<u8>, v: u32, n: usize) {
    for i in (0..n).rev() {
        o.push(((v >> i) & 1) as u8);
    }
}
fn get(b: &[u8], p: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | (b.get(*p).copied().unwrap_or(0) & 1) as u32;
        *p += 1;
    }
    v
}

pub fn tmcc_pack(t: &Tmcc) -> [u8; TMCC_BITS] {
    let mut o = Vec::with_capacity(TMCC_BITS);
    put(&mut o, (t.change & 31) as u32, 5);
    for g in 0..MAX_GROUPS {
        let used = is_mod(t.mode[g]) && t.count[g] > 0;
        put(
            &mut o,
            if used {
                t.mode[g] as u32
            } else {
                DUMMY_WORD as u32
            },
            4,
        );
        put(&mut o, if used { t.count[g] as u32 } else { 0 }, 6);
    }
    for s in 0..SLOTS {
        put(&mut o, (t.slot_ts[s] & 7) as u32, 3);
    }
    for r in 0..MAX_STREAMS {
        put(&mut o, t.ts_id[r] as u32, 16);
    }
    put(&mut o, t.ews as u32, 1);
    put(&mut o, (t.uplink & 15) as u32, 4);
    o.resize(TMCC_BITS, 0);
    let mut a = [0u8; TMCC_BITS];
    a.copy_from_slice(&o);
    a
}

fn to_bytes(bits: &[u8], out: &mut [u8]) {
    for (i, o) in out.iter_mut().enumerate() {
        *o = bits[i * 8..i * 8 + 8]
            .iter()
            .fold(0u8, |v, &b| (v << 1) | (b & 1));
    }
}

/// RS(64,48) over the 48 bytes: 512 bits.
pub fn tmcc_encode(bits: &[u8; TMCC_BITS]) -> [u8; TMCC_CODED] {
    let mut d = [0u8; 48];
    to_bytes(bits, &mut d);
    let mut cw = [0u8; 64];
    RS.encode(&d, &mut cw);
    let mut o = [0u8; TMCC_CODED];
    for i in 0..64 {
        for k in 0..8 {
            o[i * 8 + k] = (cw[i] >> (7 - k)) & 1;
        }
    }
    o
}

/// Corrects and checks; the 384 information bits, or None.
pub fn tmcc_decode(bits: &[u8]) -> Option<[u8; TMCC_BITS]> {
    if bits.len() < TMCC_CODED {
        return None;
    }
    let mut cw = [0u8; 64];
    to_bytes(&bits[..TMCC_CODED], &mut cw);
    if RS.decode(&mut cw, false) < 0 {
        return None;
    }
    let mut o = [0u8; TMCC_BITS];
    for i in 0..48 {
        for k in 0..8 {
            o[i * 8 + k] = (cw[i] >> (7 - k)) & 1;
        }
    }
    Some(o)
}

/// 1 + x^14 + x^15 loaded with 100101010000000: the first n output bits.
pub fn prbs15(n: usize) -> Vec<u8> {
    let mut x = [0u8, 1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0];
    (0..n)
        .map(|_| {
            let o = x[14] ^ x[15];
            for k in (2..16).rev() {
                x[k] = x[k - 1];
            }
            x[1] = o;
            o
        })
        .collect()
}

fn main_prbs() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| {
        let nb = FRAMES_PER_SUPER * SLOTS * 204;
        let bits = prbs15(nb * 8);
        let mut by = vec![0u8; nb];
        to_bytes(&bits, &mut by);
        by
    })
}

/// Energy dispersal byte of byte b (1..203) of slot s in frame f.
pub fn prbs_byte(f: usize, s: usize, b: usize) -> u8 {
    main_prbs()[(f * SLOTS + s) * 204 + b - 1]
}

pub fn tmcc_prbs() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| prbs15(TMCC_CODED))
}

/// Interleaving of a slot across the 8 frames: byte j of frame f goes to byte k of frame F.
pub fn interleave_pos(f: usize, j: usize) -> (usize, usize) {
    let n = j * FRAMES_PER_SUPER + f;
    (n / SLOT_BYTES, n % SLOT_BYTES)
}

/// Position of data symbol d in the frame.
pub fn data_pos(d: usize) -> usize {
    HEADER_SYMS + (d / BLOCK_DATA) * BLOCK_SYMS + d % BLOCK_DATA
}

/// The burst sequence (768 values +-1 of one frame): 1 + x^5 + x^9, all ones at every frame (this code's choice).
pub fn burst_sequence() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut reg = 0x1FFu32;
        (0..BLOCKS * BURST_SYMS)
            .map(|_| {
                let o = ((reg >> 8) ^ (reg >> 4)) & 1;
                reg = ((reg << 1) | o) & 0x1FF;
                if o != 0 { -1.0 } else { 1.0 }
            })
            .collect()
    })
}

// ---- the convolutional code

/// (x << 1) | y of a step.
pub fn conv_out(state: u32, input: u32) -> u32 {
    let w = (input << 6) | (state & 63);
    (((w & 0o171).count_ones() & 1) << 1) | ((w & 0o133).count_ones() & 1)
}
pub fn conv_next(state: u32, input: u32) -> u32 {
    ((state >> 1) | (input << 5)) & 63
}
pub fn w1_state() -> u32 {
    (0..6).fold(0, |s, i| conv_next(s, ((W1 >> (15 - i)) & 1) as u32))
}

fn word_tail(w: u16) -> [f32; 20] {
    let mut s = 0;
    for i in 0..6 {
        s = conv_next(s, ((w >> (15 - i)) & 1) as u32);
    }
    let mut a = [0f32; 20];
    for i in 6..16 {
        let inp = ((w >> (15 - i)) & 1) as u32;
        let o = conv_out(s, inp);
        s = conv_next(s, inp);
        a[2 * (i - 6)] = if o >> 1 != 0 { -1.0 } else { 1.0 };
        a[2 * (i - 6) + 1] = if o & 1 != 0 { -1.0 } else { 1.0 };
    }
    a
}
pub fn w1_tail() -> &'static [f32; 20] {
    static T: OnceLock<[f32; 20]> = OnceLock::new();
    T.get_or_init(|| word_tail(W1))
}
pub fn w2_tail() -> &'static [f32; 20] {
    static T: OnceLock<[f32; 20]> = OnceLock::new();
    T.get_or_init(|| word_tail(W2))
}

/// 8PSK point of the label (W, Y, X) = bits 2, 1, 0.
pub fn psk8_point(label: u32) -> Complex32 {
    const GRAY: [u32; 4] = [0, 1, 3, 2];
    let idx = ((label >> 2) & 1) * 4 + GRAY[(label & 3) as usize];
    let a = std::f64::consts::FRAC_PI_4 * idx as f64;
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

struct Punct {
    k: usize,
    x: &'static [u8],
    y: &'static [u8],
}
fn punct(m: u8) -> Punct {
    match m {
        QPSK23 => Punct {
            k: 2,
            x: b"10",
            y: b"11",
        },
        QPSK34 => Punct {
            k: 3,
            x: b"101",
            y: b"110",
        },
        QPSK56 => Punct {
            k: 5,
            x: b"10101",
            y: b"11010",
        },
        QPSK78 => Punct {
            k: 7,
            x: b"1000101",
            y: b"1111010",
        },
        _ => Punct {
            k: 1,
            x: b"1",
            y: b"1",
        },
    }
}

/// Where everything of one TMCC layout sits in a frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Group {
    pub modulation: u8,
    pub first_slot: usize,
    pub count: usize,
    pub step0: usize,
    pub steps: usize,
    pub sym0: usize,
}

#[derive(Clone, Debug)]
pub struct Layout {
    pub groups: Vec<Group>,
    pub total_steps: usize,
    pub group: [Option<usize>; SLOTS],
    pub ordinal: [Option<usize>; SLOTS],
    pub ok: bool,
}

/// Header bits of frame f: W1, 64 TMCC bits (energy dispersed), W2 (first frame) or W3.
pub fn header_bits(tmcc512: &[u8; TMCC_CODED], f: usize) -> [u8; HEADER_BITS] {
    let pr = tmcc_prbs();
    let end = if f == 0 { W2 } else { W3 };
    let mut o = [0u8; HEADER_BITS];
    for i in 0..16 {
        o[i] = ((W1 >> (15 - i)) & 1) as u8;
        o[80 + i] = ((end >> (15 - i)) & 1) as u8;
    }
    for i in 0..64 {
        o[16 + i] = (tmcc512[f * 64 + i] ^ pr[f * 64 + i]) & 1;
    }
    o
}

/// The encoder: keeps the code's state across frames.
#[derive(Default)]
pub struct FrameEncoder {
    state: u32,
}

// ---- decoder

/// Branch metrics of a trellis step: m[(x << 1) | y], larger is better.
#[derive(Clone, Copy, Default, Debug)]
pub struct Branch {
    pub m: [f32; 4],
}

impl Branch {
    fn xy(x: f32, y: f32) -> Branch {
        Branch {
            m: [x + y, x - y, -x + y, -x - y],
        }
    }
}

/// Branches of the header (or its first `nbits`).
pub fn header_branches(frame: &[Complex32], out: &mut [Branch], nbits: usize) {
    for i in 0..nbits.min(out.len()) {
        let x = 2.0 * frame.get(2 * i).map_or(0.0, |v| v.re);
        let y = 2.0 * frame.get(2 * i + 1).map_or(0.0, |v| v.re);
        out[i] = Branch::xy(x, y);
    }
}

/// TC8PSK: the uncoded bit of each symbol from..to (group-relative) once the coded path is known.
pub fn tc8_uncoded(
    l: &Layout,
    g: usize,
    frame: &[Complex32],
    states: &[u8],
    bits: &[u8],
    from: usize,
    to: usize,
    w: &mut [u8],
) {
    let gr = l.groups[g];
    for i in from..to {
        let o = conv_out(states[i - from] as u32, bits[i - from] as u32);
        let p = psk8_point(((o & 1) << 1) | (o >> 1));
        let r = frame
            .get(data_pos(gr.sym0 + i))
            .copied()
            .unwrap_or_default();
        w[i - from] = ((r * p.conj()).re < 0.0) as u8;
    }
}

/// One stream of a test signal.
#[derive(Clone, Copy, Debug)]
pub struct StreamCfg {
    pub modulation: u8,
    pub slots: usize,
    pub ts_id: u16,
}

mod frame_encoder;
pub use frame_encoder::*;

#[cfg(test)]
mod tests;
