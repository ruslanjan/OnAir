// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLEX test signal (after `flexPhaseBits` in core/src/pager/pager_proto.cpp and the FLEX part of core/src/pager/pager_gen.cpp): one frame at
//! each speed in turn (1600/2, 3200/2, 3200/4, 6400/4), each with alphanumeric, numeric and tone pages and one long address, with a pause
//! between frames. Symbol levels -3, -1, 1, 3 are the frequency shift in thirds of the full deviation (4.8 kHz); the frequency changes over
//! 30 % of a symbol either side of a boundary.
//!
//! Frame: sync 1 at 1600 baud (dotting, bit sync, the speed's sync code A, the marker, the complement of code A, the complement of the
//! marker's first half) and the frame information word; then sync 2 (dotting at the data rate) and the 11 blocks of each phase. The sync
//! code and marker are in the sense of the table (a 1 is the lower frequency); the FIW and the phase data go out complemented (a data 1 is
//! the higher frequency), as in real recordings.

use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_pager::bch::{encode_word, rev21};
use rusty_air_sdr_pager::flex::{MODES as SPEEDS, PHASE_BITS, PHASE_WORDS, fiw_data, mode_for_speed};
use rusty_air_sdr_pager::text::NUM_FLEX;

/// The middle of sync 1.
pub const MARKER: u32 = 0xA6C6_AAAA;
/// Capcodes above this go out as a long address.
pub const LONG_CAP_BASE: u32 = 0x1F_9000;
/// Full deviation, Hz.
pub const DEVIATION_HZ: f64 = 4800.0;
const RATE: f64 = 48_000.0;
const EDGE: f64 = 0.3;
const GAP_S: f64 = 0.5;
const AMP: f32 = 0.5;

/// The four speeds as `PagerSpeed` values (3 = 1600/2, 4 = 3200/2, 5 = 3200/4, 6 = 6400/4).
pub const SPEED_IDS: [i32; 4] = [3, 4, 5, 6];

/// Speed name ("1600/2").
pub fn speed_name(speed: i32) -> &'static str {
    match speed {
        3 => "1600/2",
        4 => "3200/2",
        5 => "3200/4",
        6 => "6400/4",
        _ => "?",
    }
}

/// Phases of a speed.
pub fn phases(speed: i32) -> usize {
    match speed {
        3 => 1,
        6 => 4,
        _ => 2,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageKind {
    Tone,
    Numeric,
    Alpha,
}

#[derive(Debug, Clone)]
pub struct Page {
    pub cap: u32,
    pub kind: PageKind,
    pub text: String,
}

/// The pages of the test frame at a speed.
pub fn test_pages(speed: i32) -> Vec<Page> {
    let n = speed_name(speed);
    let p = |cap, kind, text: String| Page { cap, kind, text };
    vec![
        p(1_234_567, PageKind::Alpha, format!("RustyAirSDR test {n}: hello")),
        p(1_234_568, PageKind::Numeric, "555-0123 U 45".into()),
        p(1_234_569, PageKind::Tone, String::new()),
        p(1_234_570, PageKind::Alpha, format!("Second page {n}")),
        p(2_101_234, PageKind::Alpha, format!("Long address {n}")),
    ]
}

/// The FIW / BIW / vector check nibble set into bits 0-3.
fn with_check(f: u32) -> u32 {
    let f = f & 0x1F_FFF0;
    let mut s = 0u32;
    for i in (4..20).step_by(4) {
        s += (f >> i) & 0xF;
    }
    s += (f >> 20) & 1;
    f | (0xFu32.wrapping_sub(s) & 0xF)
}

fn long_cap(cap: u32) -> bool {
    cap > LONG_CAP_BASE
}

/// The inverse of the decoder's cap = w1 + ((w2 ^ 0x1FFFFF) << 15) + 0x1F9000, with w1 from 1 to 0x8000.
fn long_words(cap: u32) -> (u32, u32) {
    let mut v = cap.wrapping_sub(LONG_CAP_BASE);
    let mut a = v & 0x7FFF;
    if a == 0 {
        a = 0x8000;
        v = v.wrapping_sub(0x8000);
    }
    (a, ((v >> 15) ^ 0x1F_FFFF) & 0x1F_FFFF)
}

/// The 2816 transmitted bits of one phase carrying `pages` (pages that do not fit are left out).
pub fn phase_bits(pages: &[Page]) -> Vec<u8> {
    let mut f = [0u32; PHASE_WORDS];
    if !pages.is_empty() {
        let naw: usize = pages
            .iter()
            .map(|p| if long_cap(p.cap) { 2 } else { 1 })
            .sum();
        let aoff = 1usize;
        let voff = 1 + naw;
        f[0] = with_check(((voff as u32) << 10) | (((aoff - 1) as u32) << 8));
        let mut next = voff + naw;
        let mut ai = aoff;
        for pg in pages {
            let lng = long_cap(pg.cap);
            let slot = ai;
            if lng {
                let (w1, w2) = long_words(pg.cap);
                f[ai] = w1;
                f[ai + 1] = w2;
                ai += 2;
            } else {
                f[ai] = pg.cap + 0x8000;
                ai += 1;
            }
            let vi = voff + (slot - aoff);
            let vec;
            match pg.kind {
                PageKind::Numeric => {
                    let mut bits: Vec<u8> = vec![0, 0];
                    for ch in pg.text.bytes() {
                        let d = NUM_FLEX.iter().position(|&c| c == ch).unwrap_or(10) as u32;
                        for i in 0..4 {
                            bits.push(((d >> i) & 1) as u8);
                        }
                    }
                    let words = bits.len().div_ceil(21).min(8);
                    while bits.len() + 4 <= words * 21 {
                        for i in 0..4 {
                            bits.push(((12 >> i) & 1) as u8);
                        }
                    }
                    let in_field = if lng { words - 1 } else { words };
                    if next + in_field > PHASE_WORDS {
                        continue;
                    }
                    let mut mw = [0u32; 8];
                    for (w, m) in mw.iter_mut().enumerate().take(words) {
                        for i in 0..21 {
                            if bits.get(w * 21 + i).copied().unwrap_or(0) != 0 {
                                *m |= 1 << i;
                            }
                        }
                    }
                    for (w, &m) in mw.iter().enumerate().take(words) {
                        if lng && w == 0 {
                            f[vi + 1] = m;
                        } else {
                            f[next + w - usize::from(lng)] = m;
                        }
                    }
                    vec = (3u32 << 4) | ((next as u32) << 7) | (((words - 1) as u32) << 14);
                    next += in_field;
                }
                PageKind::Alpha => {
                    let ch: Vec<u32> = pg.text.bytes().map(|c| u32::from(c & 0x7F)).collect();
                    let nc = ch.len();
                    let words = 1 + nc.saturating_sub(2).div_ceil(3);
                    let len = 1 + words;
                    let in_field = if lng { words } else { len };
                    if next + in_field > PHASE_WORDS {
                        continue;
                    }
                    let at = |i: usize| ch.get(i).copied().unwrap_or(3);
                    let hdr = 3u32 << 11;
                    let t0 = if lng { next } else { next + 1 };
                    if lng {
                        f[vi + 1] = hdr;
                    } else {
                        f[next] = hdr;
                    }
                    f[t0] = (at(0) << 7) | (at(1) << 14);
                    for w in 1..words {
                        let c0 = 2 + 3 * (w - 1);
                        f[t0 + w] = at(c0) | (at(c0 + 1) << 7) | (at(c0 + 2) << 14);
                    }
                    vec = (5u32 << 4) | ((next as u32) << 7) | ((len as u32) << 14);
                    next += in_field;
                }
                PageKind::Tone => vec = (2u32 << 4) | (1u32 << 7),
            }
            f[vi] = with_check(vec);
        }
    }
    let mut bits = vec![0u8; PHASE_BITS];
    for blk in 0..11 {
        for w in 0..8 {
            let word = encode_word(rev21(f[blk * 8 + w]));
            for j in 0..32 {
                bits[blk * 256 + j * 8 + w] = ((word >> (31 - j)) & 1) as u8;
            }
        }
    }
    bits
}

/// One stretch of a transmission at one symbol rate.
#[derive(Debug, Clone)]
struct Run {
    baud: f64,
    sym: Vec<i8>,
}

/// The runs of one FLEX frame at `speed` carrying `per[p]` in phase p.
fn frame_runs(speed: i32, cycle: i32, frame: i32, per: &[Vec<Page>; 4]) -> Vec<Run> {
    let m = SPEEDS[mode_for_speed(speed).unwrap_or(0)];
    let mut a = Run {
        baud: 1600.0,
        sym: Vec::new(),
    };
    let mut bit2 = |b: u32| a.sym.push(if b & 1 != 0 { -3 } else { 3 });
    for i in 0..96 {
        bit2(!i & 1); // dotting for the AGC (64), then bit sync 1 (32)
    }
    let code = u32::from(m.code);
    for i in (0..16).rev() {
        bit2(code >> i);
    }
    for i in (0..32).rev() {
        bit2(MARKER >> i);
    }
    for i in (0..16).rev() {
        bit2(!code >> i);
    }
    for i in (0..16).rev() {
        bit2(!(MARKER >> 16) >> i);
    }
    let fiw = encode_word(rev21(fiw_data(cycle, frame)));
    for i in (0..32).rev() {
        bit2(!(fiw >> i));
    }
    let mut d = Run {
        baud: f64::from(m.baud),
        sym: Vec::new(),
    };
    for i in 0..m.baud * 25 / 1000 {
        d.sym.push(if i & 1 != 0 { 3 } else { -3 });
    }
    let nph = phases(speed);
    let ph: Vec<Vec<u8>> = (0..nph).map(|p| phase_bits(&per[p])).collect();
    let lev2 = |b: u8| -> i8 { if b != 0 { 3 } else { -3 } };
    let lev4 = |a1: u8, b1: u8| -> i8 {
        match (a1 != 0, b1 != 0) {
            (true, true) => 1,
            (true, false) => 3,
            (false, true) => -1,
            (false, false) => -3,
        }
    };
    #[allow(clippy::needless_range_loop)] // four phases side by side
    for i in 0..PHASE_BITS {
        match speed {
            3 => d.sym.push(lev2(ph[0][i])),
            4 => {
                d.sym.push(lev2(ph[0][i]));
                d.sym.push(lev2(ph[1][i]));
            }
            5 => d.sym.push(lev4(ph[0][i], ph[1][i])),
            _ => {
                d.sym.push(lev4(ph[0][i], ph[1][i]));
                d.sym.push(lev4(ph[2][i], ph[3][i]));
            }
        }
    }
    vec![a, d]
}

/// The test pages spread over the phases (page k in phase k mod phases).
pub fn pages_per_phase(speed: i32, pages: &[Page]) -> [Vec<Page>; 4] {
    let nph = phases(speed);
    let mut per: [Vec<Page>; 4] = Default::default();
    for (k, p) in pages.iter().enumerate() {
        per[k % nph].push(p.clone());
    }
    per
}

/// Generator options (the tests set them).
#[derive(Debug, Clone)]
pub struct GenOptions {
    /// The speeds sent in turn.
    pub speeds: Vec<i32>,
    /// Carrier offset, Hz.
    pub cfo_hz: f64,
    /// Symbol clock error, parts per million.
    pub ppm: f64,
    /// Inverted FM (a receiver with the spectrum the other way round).
    pub invert: bool,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            speeds: SPEED_IDS.to_vec(),
            cfo_hz: 0.0,
            ppm: 0.0,
            invert: false,
        }
    }
}

struct Tx {
    speed: i32,
    runs: Vec<Run>,
    seconds: f64,
}

pub struct FlexGen {
    id: ModeId,
    opt: GenOptions,
    tx: Vec<Tx>,
    idx: usize,
    /// Sample index within the transmission (and the gap after it).
    pos: u64,
    phase: f64,
    /// (start time in seconds, speed) of each frame started.
    pub sent: Vec<(f64, i32)>,
    t: u64,
}

impl FlexGen {
    pub fn new(id: ModeId, opt: GenOptions) -> Self {
        let mut frame = 3;
        let mut tx = Vec::new();
        for &s in &opt.speeds {
            if !SPEED_IDS.contains(&s) {
                continue;
            }
            let per = pages_per_phase(s, &test_pages(s));
            let runs = frame_runs(s, 0, frame, &per);
            frame = (frame + 37) & 127;
            let seconds = runs
                .iter()
                .map(|r| r.sym.len() as f64 / r.baud)
                .sum::<f64>()
                / (1.0 + opt.ppm * 1e-6);
            tx.push(Tx {
                speed: s,
                runs,
                seconds,
            });
        }
        FlexGen {
            id,
            opt,
            tx,
            idx: 0,
            pos: 0,
            phase: 0.0,
            sent: Vec::new(),
            t: 0,
        }
    }
    /// Signal power of the output.
    pub fn power() -> f64 {
        f64::from(AMP * AMP)
    }

    fn level(&self, ts: f64) -> Option<f64> {
        let tx = self.tx.get(self.idx)?;
        let mut t0 = 0.0;
        let k = 1.0 + self.opt.ppm * 1e-6;
        for r in &tx.runs {
            let baud = r.baud * k;
            let dur = r.sym.len() as f64 / baud;
            if ts < t0 + dur {
                let u = (ts - t0) * baud;
                let n = r.sym.len();
                let ki = (u as usize).min(n - 1);
                let fr = u - ki as f64;
                let s = |i: usize| f64::from(r.sym[i]);
                let mut lev = s(ki);
                if fr < EDGE && ki > 0 {
                    let w = 0.5 + 0.5 * (std::f64::consts::FRAC_PI_2 * fr / EDGE).sin();
                    lev = s(ki - 1) + (lev - s(ki - 1)) * w;
                } else if fr > 1.0 - EDGE && ki + 1 < n {
                    let w = 0.5 - 0.5 * (std::f64::consts::FRAC_PI_2 * (1.0 - fr) / EDGE).sin();
                    lev += (s(ki + 1) - lev) * w;
                }
                return Some(lev);
            }
            t0 += dur;
        }
        None
    }
}

impl Generator for FlexGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let tau = std::f64::consts::TAU;
        for o in out.iter_mut() {
            *o = Complex32::default();
            self.t += 1;
            let Some(tx) = self.tx.get(self.idx) else {
                continue;
            };
            let (secs, speed) = (tx.seconds, tx.speed);
            if self.pos == 0 {
                self.sent.push((self.t as f64 / RATE, speed));
            }
            let ts = self.pos as f64 / RATE;
            if ts < secs
                && let Some(lev) = self.level(ts)
            {
                let sign = if self.opt.invert { -1.0 } else { 1.0 };
                let f = sign * lev / 3.0 * DEVIATION_HZ + self.opt.cfo_hz;
                self.phase = (self.phase + tau * f / RATE) % tau;
                let ramp = (ts / 0.001).min((secs - ts) / 0.001).clamp(0.0, 1.0) as f32;
                *o = Complex32::new(
                    AMP * ramp * self.phase.cos() as f32,
                    AMP * ramp * self.phase.sin() as f32,
                );
            }
            self.pos += 1;
            if self.pos as f64 >= (secs + GAP_S) * RATE {
                self.pos = 0;
                self.idx = (self.idx + 1) % self.tx.len();
            }
        }
    }
}
