// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ERMES paging, ETS 300 133-4: 4-level FM, 3125 baud, one batch of 154 (or, for the last batch of a subsequence, 190)
//! codewords of 30 bits at a time. Written from the published specification. No public ERMES recording was found and no
//! networks are known to be on the air: simulated signals only.

use super::{Dec, Facts, Sink};
use crate::util::lowpass;
use onair_core::Complex32;
use onair_dsp::ComplexFir;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const BAUD: f64 = 3125.0;
pub const SPS: usize = 8;
/// The work rate.
pub const RATE: f64 = BAUD * SPS as f64;
const WORD_SYMS: u32 = 15;
const BATCH: i32 = 154;
const BATCH_LAST: i32 = 190;
const OUTER: f32 = 4687.5;
const INNER: f32 = 1562.5;
const TRACK: f32 = 120.0; // hertz of mean early-late difference that moves the symbol clock by one sample

pub const PREAMBLE: u32 = 0b001000100010001000100010001000;
pub const SYNC: u32 = 0b100010100010000010100000101010;
pub const APT: u32 = 0b100100111000011000100011100100;
pub const DELIM: u32 = 0b110101011110011111101110111011;

const GEN: u32 = 0b1101011001101; // x^12 + x^11 + x^9 + x^7 + x^6 + x^3 + x^2 + 1

fn rem30(mut w: u32) -> u32 {
    for i in (12..=29).rev() {
        if (w >> i) & 1 != 0 {
            w ^= GEN << (i - 12);
        }
    }
    w & 0xFFF
}

/// The 30 bit codeword of 18 information bits.
pub fn ermes_encode(m: u32) -> u32 {
    let w = (m & 0x3FFFF) << 12;
    w | rem30(w)
}

static TABLE: LazyLock<HashMap<u32, u32>> = LazyLock::new(|| {
    let mut t = HashMap::new();
    for i in 0..30 {
        t.insert(rem30(1 << i), 1u32 << i);
        for j in i + 1..30 {
            t.insert(rem30((1 << i) | (1 << j)), (1u32 << i) | (1 << j));
        }
    }
    t
});

/// Decodes a codeword, repairing up to two errors: (information, bits repaired).
pub fn ermes_decode(mut w: u32) -> Option<(u32, u32)> {
    w &= 0x3FFF_FFFF;
    let s = rem30(w);
    let mut fixed = 0;
    if s != 0 {
        let e = *TABLE.get(&s)?;
        w ^= e;
        fixed = e.count_ones();
    }
    Some((w >> 12, fixed))
}

/// The system information of a batch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ErmesSystem {
    pub country: u32,
    pub oper: u32,
    pub area: u32,
    pub eti: u32,
    pub bai: u32,
    pub fsi: u32,
    pub cycle: u32,
    pub subseq: u32,
    pub batch: u32,
    pub ssit: u32,
    pub ssif: u32,
}

pub fn ermes_system(a: u32, b: u32, c: u32) -> ErmesSystem {
    ErmesSystem {
        country: (a >> 11) & 0x7F,
        oper: (a >> 8) & 7,
        area: (a >> 2) & 0x3F,
        eti: (a >> 1) & 1,
        bai: a & 1,
        fsi: (b >> 13) & 0x1F,
        cycle: (b >> 7) & 0x3F,
        subseq: (b >> 4) & 7,
        batch: b & 0xF,
        ssit: (c >> 14) & 0xF,
        ssif: c & 0x3FFF,
    }
}

pub fn ermes_system_text(s: &ErmesSystem) -> String {
    let mut t = format!(
        "country {} operator {} area {}, cycle {} subsequence {} batch {}",
        s.country,
        s.oper,
        s.area,
        s.cycle,
        s.subseq,
        (b'A' + s.batch as u8) as char
    );
    if s.ssit == 0 {
        t += &format!(
            ", zone {} hour {} day {}",
            s.ssif >> 11,
            (s.ssif >> 6) & 0x1F,
            (s.ssif >> 1) & 0x1F
        );
    }
    t
}

/// The text of a message: category 0 tone, 1 numeric, 2 alphanumeric, 3 transparent.
pub fn ermes_message_text(cat: u32, d: &[u32]) -> String {
    if cat == 0 {
        return "tone".into();
    }
    let bits: Vec<u8> = d
        .iter()
        .flat_map(|&w| (0..18).rev().map(move |i| ((w >> i) & 1) as u8))
        .collect();
    let mut s = String::new();
    match cat {
        1 => {
            for c in bits.chunks_exact(4) {
                let v = (c[0] << 3) | (c[1] << 2) | (c[2] << 1) | c[3];
                // the codes above 9 (ETS 300 133-2 annex B) are shown as hexadecimal digits
                s.push(if v < 10 {
                    (b'0' + v) as char
                } else {
                    (b'A' + v - 10) as char
                });
            }
            while s.ends_with('C') || s.ends_with('F') {
                s.pop();
            }
        }
        2 => {
            for c in bits.chunks_exact(7) {
                let v = c.iter().fold(0u8, |a, &b| (a << 1) | b);
                if v == 0x11 {
                    break; // EOM
                }
                s.push(if (32..127).contains(&v) {
                    v as char
                } else {
                    '.'
                });
            }
        }
        _ => {
            for w in d {
                s += &format!("{w:05X} ");
            }
        }
    }
    s
}

/// Gray: +4687 -> 10, +1562 -> 11, -1562 -> 01, -4687 -> 00
fn sym2bits(v: f32) -> u32 {
    if v > 0.0 {
        if v > (OUTER + INNER) / 2.0 { 2 } else { 3 }
    } else if v < -(OUTER + INNER) / 2.0 {
        0
    } else {
        1
    }
}

#[derive(Clone, Default)]
struct Ph {
    hist: [f32; 30],
    hi: usize,
    active: bool,
    dc: f32,
    nsym: u32,
    words_done: i32,
    cur: u32,
    stage: u8,
    apt_seen: u32,
    blocks_left: i32,
    total: i32,
    si: [u32; 3],
    addrs: Vec<u32>,
    block: Vec<u32>,
    bad_in_block: u32,
    mstate: u8,
    hdr0: u32,
    cat: u32,
    aii: u32,
    addr: u32,
    mdata: Vec<u32>,
    sys: ErmesSystem,
}

pub struct Ermes {
    lp: ComplexFir,
    prev: Complex32,
    n: u64,
    integ: f32,
    buf: [f32; SPS],
    hist: [f32; 5],
    ph: Vec<Ph>,
    act: Option<usize>,
    wait: i32,
    terr: f32,
    tn: u32,
    batches: u64,
    addresses: u64,
    messages: u64,
    repaired: u64,
    syncs: u64,
    net: String,
}

impl Default for Ermes {
    fn default() -> Self {
        Self::new()
    }
}

impl Ermes {
    pub fn new() -> Ermes {
        Ermes {
            lp: lowpass(RATE, 6500.0, 9500.0),
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            integ: 0.0,
            buf: [0.0; SPS],
            hist: [0.0; 5],
            ph: vec![Ph::default(); SPS],
            act: None,
            wait: 0,
            terr: 0.0,
            tn: 0,
            batches: 0,
            addresses: 0,
            messages: 0,
            repaired: 0,
            syncs: 0,
            net: String::new(),
        }
    }

    fn tracked(&mut self, s: &mut Sink) {
        let (mid, early, late) = (self.hist[2], self.hist[4], self.hist[0]);
        let Some(a) = self.act else { return };
        self.symbol(a, mid, s);
        // the symbol integrator peaks at the centre: late above early means the peak is yet to come
        let dc = self.ph[a].dc;
        let e = (late - early) * if mid - dc > 0.0 { 1.0 } else { -1.0 };
        self.terr += e;
        self.tn += 1;
        if self.tn >= 16 {
            let m = self.terr / self.tn as f32;
            self.tn = 0;
            self.terr = 0.0;
            if m > TRACK {
                self.wait += 1;
            } else if m < -TRACK {
                self.wait -= 1;
            }
        }
        if !self.ph[a].active {
            self.act = None;
        }
    }

    fn symbol(&mut self, pi: usize, v: f32, s: &mut Sink) {
        if self.ph[pi].active {
            let p = &mut self.ph[pi];
            p.cur = (p.cur << 2) | sym2bits(v - p.dc);
            p.nsym += 1;
            if p.nsym == WORD_SYMS {
                p.nsym = 0;
                let w = p.cur & 0x3FFF_FFFF;
                p.cur = 0;
                self.word(pi, w, s);
            }
            return;
        }
        let p = &mut self.ph[pi];
        p.hist[p.hi % 30] = v;
        p.hi += 1;
        if p.hi < 30 {
            return;
        }
        // the preamble (eight -4687 and seven +4687 Hz symbols) measures the carrier offset, then the 30 symbols are compared
        let m: f32 = (0..15).map(|i| p.hist[(p.hi + i) % 30]).sum();
        let dc = m / 15.0 + 312.5;
        let want_all = ((PREAMBLE as u64) << 30) | SYNC as u64;
        let mut errs = 0;
        let mut rd = 0.0f32;
        for i in 0..30 {
            if errs > 2 {
                break;
            }
            let want = ((want_all >> (2 * (29 - i))) & 3) as u32;
            let v = p.hist[(p.hi + i) % 30] - dc;
            rd += v.abs();
            if sym2bits(v) != want {
                errs += 1;
            }
        }
        if errs <= 2 && rd / 30.0 > 1800.0 {
            self.begin(pi, dc, s);
        }
    }

    fn begin(&mut self, pi: usize, dc: f32, s: &mut Sink) {
        self.act = Some(pi);
        self.wait = SPS as i32;
        self.terr = 0.0;
        self.tn = 0;
        for (i, q) in self.ph.iter_mut().enumerate() {
            if i != pi {
                q.hi = 0;
            }
        }
        let p = &mut self.ph[pi];
        p.dc = dc;
        p.active = true;
        p.stage = 0;
        p.nsym = 0;
        p.cur = 0;
        p.words_done = 2;
        p.addrs.clear();
        p.apt_seen = 0;
        p.bad_in_block = 0;
        p.block.clear();
        p.mstate = 0;
        p.mdata.clear();
        s.energy();
        self.syncs += 1;
    }

    fn word(&mut self, pi: usize, w: u32, s: &mut Sink) {
        self.ph[pi].words_done += 1;
        let dec = ermes_decode(w);
        if let Some((_, f)) = dec {
            if f > 0 {
                self.repaired += 1;
            }
        }
        let p = &mut self.ph[pi];
        if p.stage == 0 {
            // SI, SI, SSI
            let i = (p.words_done - 3).clamp(0, 2) as usize;
            let Some((info, _)) = dec else {
                self.fail(pi, s);
                return;
            };
            p.si[i] = info;
            if i == 2 {
                p.sys = ermes_system(p.si[0], p.si[1], p.si[2]);
                p.stage = 1;
                p.total = if p.sys.batch == 15 { BATCH_LAST } else { BATCH };
            }
            return;
        }
        if p.stage == 1 {
            // addresses, then terminators up to the codeblock boundary
            if (w ^ APT).count_ones() <= 2 {
                p.apt_seen += 1;
            }
            if p.apt_seen > 0 {
                if (p.words_done - 1) % 9 == 0 {
                    self.start_messages(pi, s); // 5 + I + J - 1 is a multiple of 9 (Table 1)
                }
                return;
            }
            match dec {
                None => {
                    p.bad_in_block += 1;
                    if p.bad_in_block > 4 {
                        self.fail(pi, s);
                    }
                }
                Some((info, _)) => {
                    p.addrs.push(info);
                    if p.words_done >= 145 {
                        self.finish(pi);
                    }
                }
            }
            return;
        }
        // stage 2: codeblocks, nine by thirty, column by column: collect then undo
        p.block.push(w);
        if p.block.len() == 9 {
            self.codeblock(pi, s);
            let p = &mut self.ph[pi];
            p.block.clear();
            p.blocks_left -= 1;
            if p.blocks_left <= 0 {
                self.finish(pi);
            }
        }
    }

    fn start_messages(&mut self, pi: usize, s: &mut Sink) {
        let p = &mut self.ph[pi];
        p.stage = 2;
        p.blocks_left = (p.total - p.words_done) / 9;
        p.block.clear();
        self.batches += 1;
        self.net = ermes_system_text(&p.sys);
        if !p.addrs.is_empty() {
            self.addresses += p.addrs.len() as u64;
            let a: String = p.addrs.iter().map(|v| format!("{v} ")).collect();
            let id = format!("batch {}", (b'A' + p.sys.batch as u8) as char);
            s.row("Addresses", &id, &a, 0.0, None);
        }
        s.good(0.0, 0.0);
        if self.ph[pi].blocks_left <= 0 {
            self.finish(pi);
        }
    }

    fn codeblock(&mut self, pi: usize, s: &mut Sink) {
        let mut w = [0u32; 9];
        // 270 received bits in transmit order, column by column; "block" holds them in received 30 bit groups
        let mut bit = 0usize;
        for &rx in &self.ph[pi].block {
            for i in (0..30).rev() {
                let (col, row) = (bit / 9, bit % 9);
                w[row] |= ((rx >> i) & 1) << (29 - col);
                bit += 1;
            }
        }
        for c in w {
            if (c ^ DELIM).count_ones() <= 2 {
                self.end_message(pi, s);
                continue;
            }
            let Some((info, fx)) = ermes_decode(c) else {
                self.ph[pi].mstate = 3; // a damaged word: the rest of this message is skipped
                continue;
            };
            if fx > 0 {
                self.repaired += 1;
            }
            let p = &mut self.ph[pi];
            match p.mstate {
                0 => {
                    p.hdr0 = info;
                    p.mstate = 1;
                }
                1 => {
                    // 22 bit local address, then number, external, AII, VIF
                    p.addr = ((p.hdr0 << 4) | (info >> 14)) & 0x3FFFFF;
                    p.aii = (info >> 7) & 1;
                    p.cat = (info >> 3) & 3;
                    p.mstate = 2;
                    p.mdata.clear();
                }
                2 => {
                    if p.mdata.len() < 64 {
                        p.mdata.push(info);
                    }
                }
                _ => {}
            }
        }
    }

    fn end_message(&mut self, pi: usize, s: &mut Sink) {
        let p = &mut self.ph[pi];
        if p.mstate == 1 || p.mstate == 2 {
            self.messages += 1;
            let txt = if p.aii != 0 {
                "(additional information, not read)".to_owned()
            } else {
                ermes_message_text(p.cat, &p.mdata)
            };
            s.row("Message", &p.addr.to_string(), &txt, 0.0, None);
        }
        p.mstate = 0;
        p.mdata.clear();
    }

    fn fail(&mut self, pi: usize, s: &mut Sink) {
        self.ph[pi].active = false;
        self.ph[pi].hi = 0;
        s.bad();
    }
    fn finish(&mut self, pi: usize) {
        self.ph[pi].active = false;
        self.ph[pi].hi = 0;
    }
}

impl Dec for Ermes {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        let scale = (RATE / (2.0 * PI)) as f32;
        for &v in x {
            let v = self.lp.process_sample(v);
            let mut f = (v * self.prev.conj()).arg() * scale;
            if !f.is_finite() {
                f = 0.0;
            }
            self.prev = v;
            let k = (self.n % SPS as u64) as usize;
            self.integ += f - self.buf[k];
            self.buf[k] = f;
            self.n += 1;
            for i in (1..5).rev() {
                self.hist[i] = self.hist[i - 1];
            }
            self.hist[0] = self.integ / SPS as f32;
            if self.act.is_some() {
                self.wait -= 1;
                if self.wait <= 0 {
                    self.wait = SPS as i32;
                    self.tracked(s);
                }
            } else {
                let h = self.hist[2];
                self.symbol((self.n % SPS as u64) as usize, h, s);
            }
        }
    }
    fn reset(&mut self) {
        let keep = (
            self.batches,
            self.addresses,
            self.messages,
            self.repaired,
            self.syncs,
            std::mem::take(&mut self.net),
        );
        *self = Ermes::new();
        (
            self.batches,
            self.addresses,
            self.messages,
            self.repaired,
            self.syncs,
            self.net,
        ) = keep;
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.batches > 0 {
            format!(
                "{} batches, {} addresses, {} messages",
                self.batches, self.addresses, self.messages
            )
        } else {
            "listening for ERMES batches".into()
        };
        t.fact(
            "network",
            if self.net.is_empty() {
                "-".to_owned()
            } else {
                self.net.clone()
            },
        );
        t.fact("codewords repaired", self.repaired.to_string());
        t.fact(
            "channels",
            "169.425 to 169.800 MHz, 25 kHz steps; tune one channel",
        );
    }
}

// ---------------------------------------------------------------- test signal

/// One message of a generated batch.
pub struct ErmesMsg {
    pub addr: u32,
    pub cat: u32,
    pub data: Vec<u32>,
}

/// The codewords of one batch.
pub fn ermes_batch(s: &ErmesSystem, addrs: &[u32], msgs: &[ErmesMsg]) -> Vec<u32> {
    let mut w = vec![PREAMBLE, SYNC];
    let si0 = (s.country << 11) | (s.oper << 8) | (s.area << 2) | (s.eti << 1) | s.bai;
    let si1 = (s.fsi << 13) | (s.cycle << 7) | (s.subseq << 4) | s.batch;
    let ssi = (s.ssit << 14) | s.ssif;
    w.extend([ermes_encode(si0), ermes_encode(si1), ermes_encode(ssi)]);
    w.extend(addrs.iter().map(|&a| ermes_encode(a)));
    let j = 9 - (4 + addrs.len()) % 9;
    w.extend(std::iter::repeat_n(APT, j));
    let mut m = vec![DELIM];
    for g in msgs {
        m.push(ermes_encode(g.addr >> 4));
        m.push(ermes_encode(
            ((g.addr & 0xF) << 14) | (1 << 9) | (g.cat << 3),
        ));
        m.extend(g.data.iter().map(|&d| ermes_encode(d)));
        m.push(DELIM);
    }
    let total = if s.batch == 15 { 190 } else { 154 };
    while w.len() + m.len() < total {
        m.push(DELIM);
    }
    while w.len() + m.len() > total {
        m.pop();
    }
    for b in m.chunks_exact(9) {
        let mut tx = [0u32; 9];
        let mut k = 0;
        for col in 0..30 {
            for row in b {
                if (row >> (29 - col)) & 1 != 0 {
                    tx[k / 30] |= 1 << (29 - k % 30);
                }
                k += 1;
            }
        }
        w.extend(tx);
    }
    w
}

/// 7 bit text in 18 bit words, padded with EOM.
pub fn ermes_alpha(t: &str) -> Vec<u32> {
    let mut b = Vec::new();
    let put = |v: u8, b: &mut Vec<u8>| {
        for i in (0..7).rev() {
            b.push((v >> i) & 1);
        }
    };
    for c in t.bytes() {
        put(c, &mut b);
    }
    while b.len() % 18 != 0 {
        put(0x11, &mut b);
    }
    b.chunks_exact(18)
        .map(|c| c.iter().fold(0u32, |v, &x| (v << 1) | x as u32))
        .collect()
}

/// Numeric digits in 18 bit words.
pub fn ermes_digits(t: &str) -> Vec<u32> {
    let mut b = Vec::new();
    for c in t.bytes() {
        let v = c.wrapping_sub(b'0');
        for i in (0..4).rev() {
            b.push((v >> i) & 1);
        }
    }
    while b.len() % 18 != 0 {
        let n = b.len() % 4;
        b.push(if n == 1 || n == 0 { 1 } else { 0 });
    }
    b.chunks_exact(18)
        .map(|c| c.iter().fold(0u32, |v, &x| (v << 1) | x as u32))
        .collect()
}

const LEVEL: [f32; 4] = [-4687.5, -1562.5, 4687.5, 1562.5];

/// Appends codewords as 4-level FM (a 3 kHz one-pole shaping filter).
pub fn ermes_fm(x: &mut Vec<Complex32>, w: &[u32], fs: f64, phase: &mut f64, ppm: f64) {
    let sps = fs / BAUD * (1.0 + ppm * 1e-6);
    let (mut acc, mut wi, mut bi) = (0.0, 0usize, 28i32);
    let mut lp = 0.0f32;
    let a = (1.0 - (-2.0 * PI * 3000.0 / fs).exp()) as f32;
    while wi < w.len() {
        let cur = ((w[wi] >> bi) & 3) as usize;
        lp += a * (LEVEL[cur] - lp);
        *phase += 2.0 * PI * lp as f64 / fs;
        x.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        acc += 1.0;
        if acc >= sps {
            acc -= sps;
            bi -= 2;
            if bi < 0 {
                bi = 28;
                wi += 1;
            }
        }
    }
}

/// The test scene: one batch with three addresses and two messages.
pub fn test_system() -> ErmesSystem {
    ErmesSystem {
        country: 40,
        oper: 2,
        area: 5,
        cycle: 12,
        subseq: 3,
        batch: 4,
        ssit: 0,
        ssif: (3 << 11) | (18 << 6) | (21 << 1),
        ..ErmesSystem::default()
    }
}
pub fn test_scene(fs: f64, ppm: f64) -> Vec<Complex32> {
    let msgs = [
        ErmesMsg {
            addr: 0x2ABCD5,
            cat: 2,
            data: ermes_alpha("HELLO WORLD"),
        },
        ErmesMsg {
            addr: 0x123454,
            cat: 1,
            data: ermes_digits("1234567890"),
        },
    ];
    let mut x = vec![Complex32::default(); (fs * 0.05) as usize];
    let mut p = 0.0;
    ermes_fm(
        &mut x,
        &ermes_batch(&test_system(), &[1000, 200, 30], &msgs),
        fs,
        &mut p,
        ppm,
    );
    x.resize(x.len() + (fs * 0.1) as usize, Complex32::default());
    x
}
