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
use onair_core::Complex32;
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

impl Tmcc {
    pub fn slot_mod(&self, slot: usize) -> u8 {
        let mut first = 0;
        for g in 0..MAX_GROUPS {
            if !is_mod(self.mode[g]) {
                continue;
            }
            if slot >= first && slot < first + self.count[g] {
                return self.mode[g];
            }
            first += self.count[g];
        }
        UNUSED
    }
    pub fn slot_carries(&self, slot: usize) -> bool {
        let mut first = 0;
        for g in 0..MAX_GROUPS {
            let m = self.mode[g];
            if !is_mod(m) {
                continue;
            }
            if slot >= first && slot < first + self.count[g] {
                return (slot - first) % slot_unit(m) < slot_active(m);
            }
            first += self.count[g];
        }
        false
    }
    pub fn slots_of(&self, rel: u8) -> usize {
        (0..SLOTS)
            .filter(|&s| self.slot_ts[s] == rel && self.slot_mod(s) != UNUSED)
            .count()
    }
    pub fn packets_of(&self, rel: u8) -> usize {
        (0..SLOTS)
            .filter(|&s| self.slot_ts[s] == rel && self.slot_carries(s))
            .count()
    }
    pub fn mod_of(&self, rel: u8) -> Option<u8> {
        (0..SLOTS)
            .find(|&s| self.slot_ts[s] == rel && self.slot_mod(s) != UNUSED)
            .map(|s| self.slot_mod(s))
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

pub fn tmcc_unpack(b: &[u8]) -> Option<Tmcc> {
    let mut r = Tmcc::default();
    let mut p = 0;
    r.change = get(b, &mut p, 5) as u8;
    let mut total = 0;
    for g in 0..MAX_GROUPS {
        let w = get(b, &mut p, 4) as u8;
        let c = get(b, &mut p, 6) as usize;
        if w == DUMMY_WORD {
            if c != 0 {
                return None;
            }
            continue;
        }
        if !is_mod(w) || !c.is_multiple_of(slot_unit(w)) {
            return None;
        }
        r.mode[g] = w;
        r.count[g] = c;
        total += c;
    }
    if total > SLOTS {
        return None;
    }
    for s in 0..SLOTS {
        r.slot_ts[s] = get(b, &mut p, 3) as u8;
    }
    for q in 0..MAX_STREAMS {
        r.ts_id[q] = get(b, &mut p, 16) as u16;
    }
    r.ews = get(b, &mut p, 1) != 0;
    r.uplink = get(b, &mut p, 4) as u8;
    r.valid = true;
    Some(r)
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

impl Layout {
    pub fn build(t: &Tmcc) -> Layout {
        let mut l = Layout {
            groups: Vec::new(),
            total_steps: HEADER_BITS,
            group: [None; SLOTS],
            ordinal: [None; SLOTS],
            ok: false,
        };
        let (mut slot, mut step) = (0, HEADER_BITS);
        for g in 0..MAX_GROUPS {
            let m = t.mode[g];
            if !is_mod(m) || t.count[g] == 0 {
                continue;
            }
            let c = t.count[g];
            if slot + c > SLOTS || !c.is_multiple_of(slot_unit(m)) {
                return l;
            }
            let gr = Group {
                modulation: m,
                first_slot: slot,
                count: c,
                step0: step,
                steps: group_steps(m, c),
                sym0: slot * SLOT_SYMS,
            };
            let (u, a) = (slot_unit(m), slot_active(m));
            for q in 0..c {
                l.group[slot + q] = Some(l.groups.len());
                let pos = q % u;
                l.ordinal[slot + q] = (pos < a).then_some((q / u) * a + pos);
            }
            l.groups.push(gr);
            slot += c;
            step += gr.steps;
        }
        l.total_steps = step;
        l.ok = true;
        l
    }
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

impl FrameEncoder {
    /// header (96 bits) and the bytes of each group's packet-carrying slots; writes 39936 symbols.
    pub fn encode(
        &mut self,
        l: &Layout,
        header: &[u8; HEADER_BITS],
        group_bytes: &[Vec<u8>],
        frame: &mut [Complex32],
        burst: &[f32],
    ) {
        let s2 = std::f32::consts::FRAC_1_SQRT_2;
        let mut data = vec![Complex32::new(0.0, 0.0); DATA_SYMS + HEADER_SYMS];
        let mut ns = 0;
        for &h in header.iter() {
            let o = conv_out(self.state, h as u32);
            self.state = conv_next(self.state, h as u32);
            for b in [o >> 1, o & 1] {
                data[ns] = Complex32::new(if b != 0 { -1.0 } else { 1.0 }, 0.0);
                ns += 1;
            }
        }
        for (g, gr) in l.groups.iter().enumerate() {
            let by = &group_bytes[g];
            let nbits = by.len() * 8;
            let bit = |i: usize| ((by[i >> 3] >> (7 - (i & 7))) & 1) as u32;
            ns = HEADER_SYMS + gr.sym0;
            let sym_end = ns + gr.count * SLOT_SYMS;
            if gr.modulation == TC8PSK23 {
                let mut i = 0;
                while i + 1 < nbits && ns < sym_end {
                    let (b1, b0) = (bit(i), bit(i + 1));
                    let o = conv_out(self.state, b0);
                    self.state = conv_next(self.state, b0);
                    data[ns] = psk8_point((b1 << 2) | ((o & 1) << 1) | (o >> 1));
                    ns += 1;
                    i += 2;
                }
            } else {
                let p = punct(gr.modulation);
                let mut ser = Vec::with_capacity(nbits * 2);
                for i in 0..nbits {
                    let o = conv_out(self.state, bit(i));
                    self.state = conv_next(self.state, bit(i));
                    let ph = i % p.k;
                    if p.x[ph] == b'1' {
                        ser.push(o >> 1);
                    }
                    if p.y[ph] == b'1' {
                        ser.push(o & 1);
                    }
                }
                let lv = |b: u32| if b != 0 { -s2 } else { s2 };
                if gr.modulation == BPSK12 {
                    for c in ser {
                        if ns < data.len() {
                            data[ns] = Complex32::new(if c != 0 { -1.0 } else { 1.0 }, 0.0);
                            ns += 1;
                        }
                    }
                } else {
                    for c in ser.chunks_exact(2) {
                        if ns < data.len() {
                            data[ns] = Complex32::new(lv(c[0]), lv(c[1]));
                            ns += 1;
                        }
                    }
                }
            }
        }
        frame[..HEADER_SYMS].copy_from_slice(&data[..HEADER_SYMS]);
        for j in 0..BLOCKS {
            let b = HEADER_SYMS + j * BLOCK_SYMS;
            frame[b..b + BLOCK_DATA].copy_from_slice(
                &data[HEADER_SYMS + j * BLOCK_DATA..HEADER_SYMS + (j + 1) * BLOCK_DATA],
            );
            for i in 0..BURST_SYMS {
                frame[b + BLOCK_DATA + i] =
                    Complex32::new(burst.get(j * BURST_SYMS + i).copied().unwrap_or(1.0), 0.0);
            }
        }
    }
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

/// Max-log Viterbi over the steps of `b`; start / end state when known; `forced[i]` 0 / 1 forces the input of
/// step i. Writes the decided inputs and (when given) the state before each step (n + 1 values). Returns the metric.
pub fn viterbi(
    b: &[Branch],
    start: Option<u32>,
    end: Option<u32>,
    forced: &[i8],
    bits: &mut [u8],
    states: Option<&mut [u8]>,
) -> f32 {
    const NEG: f32 = -1e30;
    let n = b.len().min(bits.len());
    let mut pm = [0f32; 64];
    for (s, p) in pm.iter_mut().enumerate() {
        *p = if start.is_none_or(|st| st as usize == s) {
            0.0
        } else {
            NEG
        };
    }
    let out_a: [u8; 32] = std::array::from_fn(|j| conv_out((j << 1) as u32, 0) as u8);
    thread_local! {
        static DEC: std::cell::RefCell<Vec<[u8; 64]>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    DEC.with(|d| {
        let mut d = d.borrow_mut();
        if d.len() < n {
            d.resize(n, [0u8; 64]);
        }
        viterbi_in(
            b,
            n,
            &mut pm,
            &out_a,
            forced,
            end,
            bits,
            states,
            &mut d[..n],
        )
    })
}

#[allow(clippy::too_many_arguments)]
fn viterbi_in(
    b: &[Branch],
    n: usize,
    pm: &mut [f32; 64],
    out_a: &[u8; 32],
    forced: &[i8],
    end: Option<u32>,
    bits: &mut [u8],
    mut states: Option<&mut [u8]>,
    dec: &mut [[u8; 64]],
) -> f32 {
    const NEG: f32 = -1e30;
    let mut acc = 0f64;
    for t in 0..n {
        let m = &b[t].m;
        let mut ba = [0f32; 32];
        let mut bb = [0f32; 32];
        let mut pe = [0f32; 32];
        let mut po = [0f32; 32];
        for j in 0..32 {
            let a = out_a[j] as usize;
            ba[j] = m[a];
            bb[j] = m[a ^ 3];
            pe[j] = pm[2 * j];
            po[j] = pm[2 * j + 1];
        }
        let d = &mut dec[t];
        let (d0, d1) = d.split_at_mut(32);
        let (n0, n1) = pm.split_at_mut(32);
        for j in 0..32 {
            let (c0, c1, c2, c3) = (pe[j] + ba[j], po[j] + bb[j], pe[j] + bb[j], po[j] + ba[j]);
            d0[j] = (c1 > c0) as u8;
            n0[j] = if c1 > c0 { c1 } else { c0 };
            d1[j] = (c3 > c2) as u8;
            n1[j] = if c3 > c2 { c3 } else { c2 };
        }
        match forced.get(t).copied().unwrap_or(-1) {
            0 => n1.fill(NEG),
            1 => n0.fill(NEG),
            _ => {}
        }
        if t % 8 == 7 || t + 1 == n {
            let hi = pm.iter().fold(NEG, |a, &v| if v > a { v } else { a });
            for v in pm.iter_mut() {
                *v = (*v - hi).max(NEG);
            }
            acc += hi as f64;
        }
    }
    let mut s = match end {
        Some(e) => e as usize & 63,
        None => (0..64).fold(0, |a, q| if pm[q] > pm[a] { q } else { a }),
    };
    let metric = (acc + pm[s] as f64) as f32;
    if let Some(st) = states.as_deref_mut()
        && st.len() > n
    {
        st[n] = s as u8;
    }
    for t in (0..n).rev() {
        bits[t] = (s >> 5) as u8;
        s = ((s & 31) << 1) | dec[t][s] as usize;
        if let Some(st) = states.as_deref_mut()
            && st.len() > t
        {
            st[t] = s as u8;
        }
    }
    metric
}

/// Branches of the header (or its first `nbits`).
pub fn header_branches(frame: &[Complex32], out: &mut [Branch], nbits: usize) {
    for i in 0..nbits.min(out.len()) {
        let x = 2.0 * frame.get(2 * i).map_or(0.0, |v| v.re);
        let y = 2.0 * frame.get(2 * i + 1).map_or(0.0, |v| v.re);
        out[i] = Branch::xy(x, y);
    }
}

/// Branches of group g from the frame's symbols (carrier removed, unit power).
pub fn group_branches(l: &Layout, g: usize, frame: &[Complex32], out: &mut [Branch]) {
    let gr = l.groups[g];
    let nsym = gr.count * SLOT_SYMS;
    let at = |i: usize| {
        frame
            .get(data_pos(gr.sym0 + i))
            .copied()
            .unwrap_or_default()
    };
    if gr.modulation == TC8PSK23 {
        let p0: [Complex32; 4] =
            std::array::from_fn(|xy| psk8_point((((xy & 1) << 1) | (xy >> 1)) as u32).conj());
        for i in 0..nsym.min(out.len()) {
            let r = at(i);
            for xy in 0..4 {
                out[i].m[xy] = 2.0 * (r * p0[xy]).re.abs();
            }
        }
        return;
    }
    let s2 = std::f32::consts::FRAC_1_SQRT_2;
    let mut ser = Vec::with_capacity(nsym * 2);
    if gr.modulation == BPSK12 {
        for i in 0..nsym {
            ser.push(2.0 * at(i).re);
        }
    } else {
        for i in 0..nsym {
            let r = at(i);
            ser.push(2.0 * s2 * r.re);
            ser.push(2.0 * s2 * r.im);
        }
    }
    let p = punct(gr.modulation);
    let mut k = 0;
    for t in 0..gr.steps.min(out.len()) {
        let ph = t % p.k;
        let (mut x, mut y) = (0.0, 0.0);
        if p.x[ph] == b'1' && k < ser.len() {
            x = ser[k];
            k += 1;
        }
        if p.y[ph] == b'1' && k < ser.len() {
            y = ser[k];
            k += 1;
        }
        out[t] = Branch::xy(x, y);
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

/// The TMCC of a list of streams (sorted most efficient first, stable); the order of the streams as sent.
pub fn tmcc_from_streams(
    input: &[StreamCfg],
    change: u8,
) -> Result<(Tmcc, Vec<usize>), &'static str> {
    if input.is_empty() || input.len() > MAX_STREAMS {
        return Err("1 to 8 streams");
    }
    let mut order: Vec<usize> = (0..input.len()).collect();
    order.sort_by_key(|&i| efficiency_rank(input[i].modulation));
    let mut r = Tmcc {
        change: change & 31,
        ..Tmcc::default()
    };
    let (mut slot, mut groups) = (0usize, 0usize);
    for (i, &oi) in order.iter().enumerate() {
        let c = input[oi];
        if !is_mod(c.modulation) {
            return Err("a stream needs a modulation");
        }
        if c.slots < 1 || !c.slots.is_multiple_of(slot_unit(c.modulation)) {
            return Err("the slots of a stream must be a whole number of units of its modulation");
        }
        if slot + c.slots > SLOTS {
            return Err("more than 48 slots");
        }
        if c.ts_id == 0xFFFF {
            return Err("TS id 0xFFFF marks an unused relative number");
        }
        if groups > 0 && r.mode[groups - 1] == c.modulation {
            r.count[groups - 1] += c.slots;
        } else {
            if groups >= MAX_GROUPS {
                return Err("more than four modulations");
            }
            r.mode[groups] = c.modulation;
            r.count[groups] = c.slots;
            groups += 1;
        }
        for k in 0..c.slots {
            r.slot_ts[slot + k] = i as u8;
        }
        r.ts_id[i] = c.ts_id;
        slot += c.slots;
    }
    if slot != SLOTS {
        return Err("the streams must take all 48 slots");
    }
    r.valid = true;
    Ok((r, order))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tmcc_round_trip_and_rs() {
        let s = [
            StreamCfg {
                modulation: TC8PSK23,
                slots: 36,
                ts_id: 0x4010,
            },
            StreamCfg {
                modulation: QPSK34,
                slots: 8,
                ts_id: 0x4011,
            },
            StreamCfg {
                modulation: BPSK12,
                slots: 4,
                ts_id: 0x4012,
            },
        ];
        let (t, _) = tmcc_from_streams(&s, 0).unwrap();
        let bits = tmcc_pack(&t);
        assert_eq!(tmcc_unpack(&bits), Some(t));
        let mut c = tmcc_encode(&bits);
        for k in [3, 77, 200, 333, 480] {
            c[k] ^= 1;
        }
        assert_eq!(tmcc_decode(&c), Some(bits));
    }

    #[test]
    fn frame_code_round_trip() {
        let s = [
            StreamCfg {
                modulation: TC8PSK23,
                slots: 40,
                ts_id: 1,
            },
            StreamCfg {
                modulation: QPSK34,
                slots: 4,
                ts_id: 2,
            },
            StreamCfg {
                modulation: BPSK12,
                slots: 4,
                ts_id: 3,
            },
        ];
        let (t, _) = tmcc_from_streams(&s, 0).unwrap();
        let l = Layout::build(&t);
        assert!(l.ok);
        let gb: Vec<Vec<u8>> = l
            .groups
            .iter()
            .map(|g| {
                let n = g.count / slot_unit(g.modulation) * slot_active(g.modulation) * SLOT_BYTES;
                (0..n).map(|i| (i * 37 + g.first_slot) as u8).collect()
            })
            .collect();
        let tm = tmcc_encode(&tmcc_pack(&t));
        let mut enc = FrameEncoder::default();
        let mut fr = vec![Complex32::new(0.0, 0.0); FRAME_SYMS];
        enc.encode(&l, &header_bits(&tm, 0), &gb, &mut fr, burst_sequence());
        let mut br = vec![Branch::default(); l.total_steps];
        header_branches(&fr, &mut br, HEADER_BITS);
        for g in 0..l.groups.len() {
            let s0 = l.groups[g].step0;
            group_branches(&l, g, &fr, &mut br[s0..]);
        }
        let mut bits = vec![0u8; l.total_steps];
        let mut st = vec![0u8; l.total_steps + 1];
        viterbi(&br, Some(0), None, &[], &mut bits, Some(&mut st));
        // QPSK group bytes
        let g = 1;
        let s0 = l.groups[g].step0;
        let by: Vec<u8> = (0..20)
            .map(|k| {
                bits[s0 + 8 * k..s0 + 8 * k + 8]
                    .iter()
                    .fold(0, |v, &b| (v << 1) | b)
            })
            .collect();
        assert_eq!(&by[..], &gb[g][..20]);
        // TC8PSK: coded bits and the uncoded ones
        let s0 = l.groups[0].step0;
        let mut w = vec![0u8; 40];
        tc8_uncoded(&l, 0, &fr, &st[s0..], &bits[s0..], 0, 40, &mut w);
        for k in 0..10 {
            let mut v = 0u32;
            for q in 0..4 {
                v = (v << 2) | ((w[4 * k + q] as u32) << 1) | bits[s0 + 4 * k + q] as u32;
            }
            assert_eq!(v as u8, gb[0][k], "byte {k}");
        }
    }
}
