// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF utility FSK / MFSK text modes, receive only, and their test generators (port of core/src/hfutil/hfu_fsk.cpp).
//! Written from public descriptions; each decoder reads only what those describe:
//! ARQ-E and ARQ-N (ITA2-P, 7 bit words), AUTOSPEC and SPREAD 11/21/51 (10 bit Bauer code), G-TOR (Golay, interleaver,
//! CRC), DCF49 / DCF39 EFR teleswitch (200 Bd, DIN 19244 frames; the Semagyr-TOP and Versacom content stays hex),
//! Piccolo Mk VI and Coquelet-8 (tone pairs).
//!
//! Input: complex baseband at 24 kHz, the audio frequency f at +f Hz (upper sideband of the dial). It is filtered and
//! decimated to 8 kHz; the work runs every 50 ms of input, so the output does not depend on how the input is cut.

use crate::common::{FftC, clean};
use onair_core::Complex32;
use onair_dsp::FirDecimator;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const FS: f64 = 8000.0;
const DECIM: usize = 3;
/// Decimated samples between two runs of the decoder.
const HOP: usize = 400;
/// Gain of the symbol clock tracking (fraction of the measured timing error applied per transition).
const CLOCK_GAIN: f64 = 0.06;

type C = Complex32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FskKind {
    ArqE,
    ArqN,
    Autospec,
    Spread,
    GTor,
    Efr,
    Piccolo6,
    Coquelet8,
}

impl FskKind {
    pub fn name(self) -> &'static str {
        match self {
            FskKind::ArqE => "ARQ-E",
            FskKind::ArqN => "ARQ-N",
            FskKind::Autospec => "AUTOSPEC",
            FskKind::Spread => "SPREAD",
            FskKind::GTor => "G-TOR",
            FskKind::Efr => "EFR teleswitch",
            FskKind::Piccolo6 => "Piccolo Mk VI",
            FskKind::Coquelet8 => "Coquelet-8",
        }
    }
    fn mfsk(self) -> bool {
        matches!(self, FskKind::Piccolo6 | FskKind::Coquelet8)
    }
}

// ---- ITA2 (LSB = first element) ----
const LTR: &[u8; 32] = b"\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\x0fMXV\x0e";
const FIG: &[u8; 32] = b"\x003\n- \x0787\r$4',!:(5\")2#6019?&\x0f./;\x0e";

#[derive(Default, Clone)]
struct Ita2 {
    fig: bool,
}

impl Ita2 {
    fn put(&mut self, c: i32) -> String {
        let c = (c & 31) as usize;
        if c == 31 {
            self.fig = false;
            return String::new();
        }
        if c == 27 {
            self.fig = true;
            return String::new();
        }
        if c == 0 {
            return String::new();
        }
        let ch = if self.fig { FIG[c] } else { LTR[c] };
        if ch == 0x0f || ch == 0x0e || ch == 0x07 {
            return String::new();
        }
        (ch as char).to_string()
    }
}

fn encode_ita(ch: u8, fig: &mut bool, out: &mut Vec<i32>) {
    let ch = ch.to_ascii_uppercase();
    for v in 1..32 {
        if v == 27 || v == 31 {
            continue;
        }
        if LTR[v] == ch {
            if *fig {
                out.push(31);
                *fig = false;
            }
            out.push(v as i32);
            return;
        }
    }
    for v in 1..32 {
        if v == 27 || v == 31 {
            continue;
        }
        if FIG[v] == ch {
            if !*fig {
                out.push(27);
                *fig = true;
            }
            out.push(v as i32);
            return;
        }
    }
}

fn weight5(v: i32) -> u32 {
    ((v & 31) as u32).count_ones()
}
/// Bauer code word: 5 bits, then their repetition, inverted when the five have even parity.
fn bauer_check(d: i32) -> i32 {
    if weight5(d) % 2 == 0 { !d & 31 } else { d & 31 }
}

/// Piccolo tone pair matrix [tone1 A..F][tone2 A..F]; LTR is E/F, FIG is F/F; SYNC is D/E and E/D, MI is E/E.
const PICC: [[&str; 6]; 6] = [
    ["", "E", "\n", " ", "S", "A"],
    ["\r", "D", "R", "N", "F", "J"],
    ["T", "Z", "L", "H", "Y", "W"],
    ["I", "U", "P", "", "", "Q"],
    ["C", "K", "V", "", "", ""],
    ["O", "B", "G", "M", "X", ""],
];
/// Coquelet: tone 1..8 of group 1 carries bits 3, 4, 5; tone 5..8 of group 2 carries bits 1, 2.
const COQ1: [i32; 8] = [7, 3, 1, 4, 5, 6, 2, 0];
const COQ2: [i32; 4] = [3, 2, 1, 0];
fn bits_from_coq(t1: usize, t2: usize) -> i32 {
    (COQ2[t2 & 3] * 8) | COQ1[t1 & 7]
}
fn coq_to_ita(v: i32) -> i32 {
    let mut r = 0;
    for i in 0..5 {
        if v & (1 << (4 - i)) != 0 {
            r |= 1 << i;
        }
    }
    r
}

// ---- G-TOR ----
/// The Golay (24, 12) parity table of G-TOR: check bits of every 12-bit value.
pub fn gtor_golay_table() -> Vec<u16> {
    const B: [u32; 12] = [
        0xDC5, 0xB8B, 0x717, 0xE2D, 0xC5B, 0x8B7, 0x16F, 0x2DD, 0x5B9, 0xB71, 0x6E3, 0xFFE,
    ];
    (0..4096u32)
        .map(|i| {
            let mut v = 0;
            for (j, b) in B.iter().enumerate() {
                if i & (0x800 >> j) != 0 {
                    v ^= b;
                }
            }
            v as u16
        })
        .collect()
}

/// CRC-16 (CCITT reflected, 0x8408, preset 0xFFFF, inverted) of a G-TOR frame.
pub fn gtor_crc(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    !c
}

// ---- Generator ----
/// Test signal options (`hfu::FskGenCfg`).
#[derive(Clone, Debug)]
pub struct FskGenCfg {
    pub kind: FskKind,
    pub baud: f64,
    pub shift: f64,
    pub centre: f64,
    /// ARQ-E: every 4th or 8th character inverted.
    pub cycle: usize,
    /// SPREAD 11, 21, 51.
    pub depth: usize,
    pub gtor_baud: i32,
    /// The Golay form of the G-TOR data frame.
    pub gtor_golay: bool,
    /// Piccolo, Coquelet tone length.
    pub tone_ms: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
    pub idle_chars: usize,
}

impl FskGenCfg {
    pub fn new(kind: FskKind) -> Self {
        FskGenCfg {
            kind,
            baud: 96.0,
            shift: 400.0,
            centre: 1500.0,
            cycle: 8,
            depth: 11,
            gtor_baud: 300,
            gtor_golay: false,
            tone_ms: 50.0,
            lead_sec: 0.3,
            tail_sec: 0.2,
            idle_chars: 60,
        }
    }
}

fn tone_burst(f0: f64, freq: &[f64], sym_sec: f64, out: &mut Vec<C>) {
    let fs = 24_000.0;
    let mut ph = 0.0f64;
    for &f in freq {
        let n = (sym_sec * fs).round() as usize;
        let dp = 2.0 * PI * (f0 + f) / fs;
        for _ in 0..n {
            out.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
            ph += dp;
            if ph > 2.0 * PI {
                ph -= 2.0 * PI;
            }
        }
    }
}

/// The test signal of an FSK mode: ITA2 text in upper case (letters and figures with shift codes); G-TOR and EFR
/// carry the text as bytes. 24 kHz complex, no noise.
pub fn gen_fsk(c: &FskGenCfg, text: &str) -> Vec<C> {
    let fs = 24_000.0;
    let mut ita = vec![31];
    {
        let mut fig = false;
        for ch in text.bytes() {
            encode_ita(ch, &mut fig, &mut ita);
        }
    }
    let mut bits: Vec<i32> = Vec::new();
    let mut baud = c.baud;
    let mut shift = c.shift;
    let centre = c.centre;
    let push_word = |bits: &mut Vec<i32>, w: i32, n: usize| {
        for i in 0..n {
            bits.push((w >> i) & 1);
        }
    };
    match c.kind {
        FskKind::ArqE | FskKind::ArqN => {
            let mut words: Vec<i32> = vec![-1; c.idle_chars];
            words.extend(&ita);
            words.extend(std::iter::repeat_n(-1, c.idle_chars));
            for (i, &wd) in words.iter().enumerate() {
                let mut w = if wd < 0 {
                    1 | (0x15 << 1)
                } else {
                    (wd & 31) << 1
                };
                if (w & 0x3F).count_ones() % 2 == 0 {
                    w |= 1 << 6;
                }
                if c.kind == FskKind::ArqE && c.cycle > 0 && i % c.cycle == c.cycle - 1 {
                    w = !w & 0x7F;
                }
                push_word(&mut bits, w, 7);
            }
        }
        FskKind::Autospec | FskKind::Spread => {
            let s = if c.kind == FskKind::Autospec {
                1
            } else {
                c.depth.max(1)
            };
            let mut chars: Vec<i32> = vec![21; c.idle_chars];
            chars.extend(&ita);
            chars.extend(std::iter::repeat_n(21, c.idle_chars));
            let n = chars.len();
            let mut stream = vec![0; n * 10 + 9 * s + 1];
            for (ch, &d) in chars.iter().enumerate() {
                let w = d | (bauer_check(d) << 5);
                for k in 0..10 {
                    stream[10 * ch + k * s] = (w >> k) & 1;
                }
            }
            bits = stream;
        }
        FskKind::GTor => {
            baud = c.gtor_baud as f64;
            shift = 170.0;
            let n_bytes = (baud * 0.24) as usize;
            let g = gtor_golay_table();
            let data = text.as_bytes();
            let payload = n_bytes.saturating_sub(3);
            let mut pos = 0;
            let mut seq: Vec<f64> = Vec::new();
            let mut fr = 0;
            while pos < data.len() || fr < 2 {
                let mut f: Vec<u8> = Vec::new();
                for _ in 0..payload {
                    f.push(if pos < data.len() { data[pos] } else { 0x1E });
                    pos += 1;
                }
                f.push((fr & 3) as u8);
                let crc = gtor_crc(&f);
                f.push((crc >> 8) as u8);
                f.push(crc as u8);
                let mut tri: Vec<i32> = Vec::new();
                for i in (0..f.len().saturating_sub(2)).step_by(3) {
                    tri.push(((f[i] as i32) << 4) | (f[i + 1] as i32 >> 4));
                    tri.push(((f[i + 1] as i32 & 15) << 8) | f[i + 2] as i32);
                }
                if c.gtor_golay {
                    for t in tri.iter_mut() {
                        *t = g[*t as usize & 0xFFF] as i32;
                    }
                }
                for b in (0..12).rev() {
                    for t in &tri {
                        seq.push(if (t >> b) & 1 != 0 { 1.0 } else { 0.0 });
                    }
                }
                for _ in 0..(baud * 0.48) as usize {
                    seq.push(-1.0);
                }
                fr += 1;
            }
            let n_sym = (fs / baud) as usize;
            let mut ph = 0.0f64;
            let mut sig = vec![C::default(); (c.lead_sec * fs) as usize];
            for &v in &seq {
                for _ in 0..n_sym {
                    if v < 0.0 {
                        sig.push(C::default());
                        continue;
                    }
                    let f = centre + if v > 0.5 { shift / 2.0 } else { -shift / 2.0 };
                    ph += 2.0 * PI * f / fs;
                    if ph > 2.0 * PI {
                        ph -= 2.0 * PI;
                    }
                    sig.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
                }
            }
            sig.extend(std::iter::repeat_n(
                C::default(),
                (c.tail_sec * fs) as usize,
            ));
            return sig;
        }
        FskKind::Efr => {
            baud = 200.0;
            shift = 340.0;
            let add_byte = |bits: &mut Vec<i32>, b: i32| {
                let p = (b as u32).count_ones() as i32 & 1;
                bits.push(0);
                for i in 0..8 {
                    bits.push((b >> i) & 1);
                }
                bits.push(p);
                bits.push(1);
            };
            let msg = text.as_bytes();
            for _ in 0..2 {
                let mut payload: Vec<u8> = vec![37, 12, 34];
                payload.extend(&msg[..msg.len().min(16)]);
                bits.extend(std::iter::repeat_n(1, 30));
                add_byte(&mut bits, 0x68);
                add_byte(&mut bits, payload.len() as i32);
                add_byte(&mut bits, payload.len() as i32);
                add_byte(&mut bits, 0x68);
                let mut sum = 0i32;
                for &b in &payload {
                    add_byte(&mut bits, b as i32);
                    sum = (sum + b as i32) & 255;
                }
                add_byte(&mut bits, sum);
                add_byte(&mut bits, 0x16);
                bits.extend(std::iter::repeat_n(1, 120));
            }
        }
        FskKind::Piccolo6 | FskKind::Coquelet8 => {
            let picc = c.kind == FskKind::Piccolo6;
            let (base, sp) = if picc { (460.0, 20.0) } else { (773.0, 26.67) };
            let mut tones: Vec<f64> = Vec::new();
            let mut tone = |n: usize, t: &mut Vec<f64>| t.push(base + n as f64 * sp - centre);
            let idle = |i: usize, t: &mut Vec<f64>, tone: &mut dyn FnMut(usize, &mut Vec<f64>)| {
                if picc {
                    if i % 2 == 0 {
                        tone(3, t);
                        tone(4, t);
                    } else {
                        tone(4, t);
                        tone(3, t);
                    }
                } else {
                    tone(0, t);
                    tone(7, t);
                }
            };
            for i in 0..c.idle_chars {
                idle(i, &mut tones, &mut tone);
            }
            for &v in &ita {
                if picc {
                    let (mut a, mut b) = (usize::MAX, 0);
                    if v == 31 {
                        (a, b) = (4, 5);
                    } else if v == 27 {
                        (a, b) = (5, 5);
                    } else {
                        let ch = (LTR[v as usize & 31] as char).to_string();
                        'f: for t1 in 0..6 {
                            for t2 in 0..6 {
                                if !PICC[t1][t2].is_empty() && PICC[t1][t2] == ch {
                                    (a, b) = (t1, t2);
                                    break 'f;
                                }
                            }
                        }
                    }
                    if a != usize::MAX {
                        tone(a, &mut tones);
                        tone(b, &mut tones);
                    }
                } else {
                    let mut wire = 0;
                    for i in 0..5 {
                        if v & (1 << i) != 0 {
                            wire |= 1 << (4 - i);
                        }
                    }
                    let t1 = (0..8).filter(|&i| COQ1[i] == wire & 7).last().unwrap_or(0);
                    let t2 = (0..4)
                        .filter(|&i| COQ2[i] == (wire >> 3) & 3)
                        .last()
                        .unwrap_or(0);
                    tone(t1, &mut tones);
                    tone(4 + t2, &mut tones);
                }
            }
            for i in 0..c.idle_chars {
                idle(i, &mut tones, &mut tone);
            }
            let mut o = vec![C::default(); (c.lead_sec * fs) as usize];
            tone_burst(centre, &tones, c.tone_ms * 1e-3, &mut o);
            o.extend(std::iter::repeat_n(
                C::default(),
                (c.tail_sec * fs) as usize,
            ));
            return o;
        }
    }
    let ns = fs / baud;
    let mut o = vec![C::default(); (c.lead_sec * fs) as usize];
    let mut ph = 0.0f64;
    let mut acc = 0.0f64;
    for &v in &bits {
        let f = centre + if v != 0 { shift / 2.0 } else { -shift / 2.0 };
        acc += ns;
        let n = acc.floor();
        acc -= n;
        for _ in 0..n as usize {
            ph += 2.0 * PI * f / fs;
            if ph > 2.0 * PI {
                ph -= 2.0 * PI;
            }
            o.push(C::new(ph.cos() as f32, ph.sin() as f32) * 0.3);
        }
    }
    o.extend(std::iter::repeat_n(
        C::default(),
        (c.tail_sec * fs) as usize,
    ));
    o
}

// ---- Receiver ----
#[derive(Clone, Debug, Default)]
pub struct FskStatus {
    /// 0 searching, 1 tones found, 2 characters decoded.
    pub state: i32,
    pub centre_hz: f64,
    pub shift_hz: f64,
    pub baud: f64,
    /// For example "cycle 8", "SPREAD 21", "200 Bd".
    pub detail: String,
    pub good: u64,
    pub bad: u64,
}

/// One EFR telegram (DIN 19244 frame) with a good checksum.
#[derive(Clone, Debug, PartialEq)]
pub struct EfrTelegram {
    pub message: u8,
    pub addr1: u8,
    pub addr2: u8,
    pub data: Vec<u8>,
}

/// A G-TOR frame with a good CRC.
#[derive(Clone, Debug, PartialEq)]
pub struct GtorFrame {
    pub baud: f64,
    pub command: &'static str,
    pub block: u8,
    pub golay: bool,
    pub inverted: bool,
    pub text: String,
}

/// What the decoder found since the last `take`.
#[derive(Default, Debug)]
pub struct FskEvents {
    pub text: String,
    pub events: Vec<String>,
    pub efr: Vec<EfrTelegram>,
    pub gtor: Vec<GtorFrame>,
}

/// Energies of the tones `f0` and `f1` (Hz) over `y[a..b]`.
fn energies(y: &[C], a: usize, b: usize, f0: f64, f1: f64) -> (f64, f64) {
    let b = b.min(y.len());
    if a >= b {
        return (0.0, 0.0);
    }
    let w0 = C::new(
        (-2.0 * PI * f0 / FS).cos() as f32,
        (-2.0 * PI * f0 / FS).sin() as f32,
    );
    let w1 = C::new(
        (-2.0 * PI * f1 / FS).cos() as f32,
        (-2.0 * PI * f1 / FS).sin() as f32,
    );
    let (mut r0, mut r1) = (C::new(1.0, 0.0), C::new(1.0, 0.0));
    let (mut e0, mut e1) = (C::default(), C::default());
    for (i, &v) in y[a..b].iter().enumerate() {
        e0 += v * r0;
        e1 += v * r1;
        r0 *= w0;
        r1 *= w1;
        if i & 127 == 127 {
            r0 /= r0.norm();
            r1 /= r1.norm();
        }
    }
    (e0.norm_sqr() as f64, e1.norm_sqr() as f64)
}

pub struct FskRx {
    kind: FskKind,
    forced_baud: f64,
    forced_shift: f64,
    st: FskStatus,
    dec: FirDecimator<C>,
    dtmp: Vec<C>,
    y: Vec<C>,
    since_pump: usize,
    consumed: usize,
    fft: Option<FftC>,
    // tone search
    f0: f64,
    f1: f64,
    baud: f64,
    have_tones: bool,
    have_mfsk: bool,
    refined: bool,
    mf_base: f64,
    // symbols
    t_next: f64,
    prev_soft: f64,
    mbits: Vec<u8>,
    // words
    ita: Ita2,
    lock_off: i64,
    lock_pol: u8,
    lock_cycle: usize,
    lock_phase: usize,
    lock_depth: usize,
    word_index: u64,
    lock_err: f64,
    golay: Vec<u16>,
    efr_bytes: Vec<u8>,
    // MFSK
    slot_tones: Vec<usize>,
    slot_pos: usize,
    mf_ts: f64,
    mf_next: f64,
    mf_ready: bool,
    pair_phase: i32,
    idle_run: usize,
    ev: FskEvents,
}

impl FskRx {
    pub fn new(kind: FskKind) -> Self {
        FskRx::bare(kind)
    }

    pub fn kind(&self) -> FskKind {
        self.kind
    }

    pub fn reset(&mut self) {
        let (k, b, s) = (self.kind, self.forced_baud, self.forced_shift);
        let fft = self.fft.take();
        let golay = std::mem::take(&mut self.golay);
        *self = FskRx {
            fft,
            golay,
            ..FskRx::bare(k)
        };
        self.forced_baud = b;
        self.forced_shift = s;
    }

    fn bare(kind: FskKind) -> Self {
        FskRx {
            kind,
            forced_baud: 0.0,
            forced_shift: 0.0,
            st: FskStatus::default(),
            dec: FirDecimator::new(DECIM, 0.95),
            dtmp: Vec::new(),
            y: Vec::new(),
            since_pump: 0,
            consumed: 0,
            fft: None,
            f0: 0.0,
            f1: 0.0,
            baud: 0.0,
            have_tones: false,
            have_mfsk: false,
            refined: false,
            mf_base: 0.0,
            t_next: 0.0,
            prev_soft: 0.0,
            mbits: Vec::new(),
            ita: Ita2::default(),
            lock_off: -1,
            lock_pol: 0,
            lock_cycle: 0,
            lock_phase: 0,
            lock_depth: 1,
            word_index: 0,
            lock_err: 0.0,
            golay: Vec::new(),
            efr_bytes: Vec::new(),
            slot_tones: Vec::new(),
            slot_pos: 0,
            mf_ts: 0.0,
            mf_next: 0.0,
            mf_ready: false,
            pair_phase: -1,
            idle_run: 0,
            ev: FskEvents::default(),
        }
    }

    /// 0: automatic.
    pub fn set_baud(&mut self, b: f64) {
        self.forced_baud = if b.is_finite() && b > 0.0 { b } else { 0.0 };
        self.baud = 0.0;
    }
    /// 0: automatic.
    pub fn set_shift(&mut self, hz: f64) {
        self.forced_shift = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
        self.have_tones = false;
    }
    pub fn forced(&self) -> (f64, f64) {
        (self.forced_baud, self.forced_shift)
    }

    pub fn status(&self) -> &FskStatus {
        &self.st
    }

    pub fn take(&mut self) -> FskEvents {
        std::mem::take(&mut self.ev)
    }

    pub fn push(&mut self, x: &[C]) {
        let mut tmp = std::mem::take(&mut self.dtmp);
        for chunk in x.chunks(4096) {
            let c: Vec<C> = chunk.iter().map(|v| clean(*v)).collect();
            self.dec.process(&c, &mut tmp);
            for &v in &tmp {
                self.y.push(v);
                self.since_pump += 1;
                if self.since_pump >= HOP {
                    self.since_pump = 0;
                    self.pump();
                }
            }
        }
        self.dtmp = tmp;
    }

    fn out(&mut self, s: &str) {
        if !s.is_empty() {
            self.ev.text.push_str(s);
            self.st.state = 2;
            self.st.good += s.len() as u64;
        }
    }
    fn event(&mut self, s: String) {
        if self.ev.events.len() < 200 {
            self.ev.events.push(s);
        }
    }

    /// Power spectrum (positive frequencies) of the last `n` samples, Hann window.
    fn power(&mut self, n: usize) -> Vec<f64> {
        if self.fft.as_ref().map(|f| f.len()) != Some(n) {
            self.fft = Some(FftC::new(n));
        }
        let s = self.y.len() - n;
        let mut b: Vec<C> = (0..n)
            .map(|i| {
                let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos();
                self.y[s + i] * w as f32
            })
            .collect();
        if let Some(f) = self.fft.as_mut() {
            f.forward(&mut b);
        }
        b[..n / 2].iter().map(|v| v.norm_sqr() as f64).collect()
    }

    fn find_fsk_tones(&mut self) -> bool {
        const N: usize = 8192;
        if self.y.len() < N {
            return false;
        }
        let p = self.power(N);
        let bin = FS / N as f64;
        let mut peaks: Vec<usize> = (2..p.len() - 2)
            .filter(|&i| p[i] > p[i - 1] && p[i] >= p[i + 1])
            .collect();
        peaks.sort_by(|&a, &b| p[b].total_cmp(&p[a]));
        let mean = p.iter().sum::<f64>() / p.len() as f64;
        let want_s = if self.forced_shift > 0.0 {
            self.forced_shift
        } else if self.kind == FskKind::Efr {
            340.0
        } else {
            0.0
        };
        let m = peaks.len().min(12);
        for a in 0..m {
            for b in a + 1..m {
                let hz_a = peaks[a] as f64 * bin;
                let hz_b = peaks[b] as f64 * bin;
                let sh = (hz_a - hz_b).abs();
                if !(60.0..=1100.0).contains(&sh) {
                    continue;
                }
                if want_s > 0.0 && (sh - want_s).abs() > 40.0 {
                    continue;
                }
                if p[peaks[b]] < 0.015 * p[peaks[a]] || p[peaks[b]] < 12.0 * mean {
                    continue;
                }
                if hz_a < 100.0 || hz_b < 100.0 || hz_a > 3900.0 || hz_b > 3900.0 {
                    continue;
                }
                self.f0 = hz_a.min(hz_b);
                self.f1 = hz_a.max(hz_b);
                self.have_tones = true;
                self.st.state = self.st.state.max(1);
                self.st.shift_hz = self.f1 - self.f0;
                self.st.centre_hz = (self.f0 + self.f1) / 2.0;
                return true;
            }
        }
        false
    }

    fn bauds(&self) -> Vec<f64> {
        if self.forced_baud > 0.0 {
            return vec![self.forced_baud];
        }
        match self.kind {
            FskKind::ArqE => vec![
                46.2, 48.0, 50.0, 64.0, 72.0, 86.0, 96.0, 144.0, 184.6, 192.0, 288.0,
            ],
            FskKind::ArqN => vec![48.0, 64.0, 72.0, 86.0, 96.0, 192.0],
            FskKind::Autospec => vec![62.3, 68.5, 102.63, 137.0],
            FskKind::Spread => vec![68.5, 102.7, 137.0, 218.0],
            FskKind::GTor => vec![100.0, 200.0, 300.0],
            FskKind::Efr => vec![200.0],
            _ => vec![],
        }
    }

    /// The tone signals of the last `n` samples mixed to 0 Hz.
    fn mixed(&self, n: usize) -> (Vec<C>, Vec<C>) {
        let st0 = self.y.len() - n;
        let w0 = C::new(
            (-2.0 * PI * self.f0 / FS).cos() as f32,
            (-2.0 * PI * self.f0 / FS).sin() as f32,
        );
        let w1 = C::new(
            (-2.0 * PI * self.f1 / FS).cos() as f32,
            (-2.0 * PI * self.f1 / FS).sin() as f32,
        );
        let (mut r0, mut r1) = (C::new(1.0, 0.0), C::new(1.0, 0.0));
        let mut m0 = Vec::with_capacity(n);
        let mut m1 = Vec::with_capacity(n);
        for i in 0..n {
            m0.push(self.y[st0 + i] * r0);
            m1.push(self.y[st0 + i] * r1);
            r0 *= w0;
            r1 *= w1;
            if i & 255 == 0 {
                r0 /= r0.norm();
                r1 /= r1.norm();
            }
        }
        (m0, m1)
    }

    /// The baud from the eye: for each candidate the decisions are sampled at 12 clock phases; at the right baud the
    /// best phase gives decisions far sharper than the worst. The lowest candidate within 15 % of the best wins.
    fn find_baud_eye(&mut self) -> bool {
        const EYE_MIN: f64 = 1.6;
        let cand = self.bauds();
        let n = self.y.len().min(32768);
        if n < 8192 {
            return false;
        }
        let (m0, m1) = self.mixed(n);
        let mut eye = vec![0.0; cand.len()];
        let mut d = vec![0.0f64; n];
        for (c, &bd) in cand.iter().enumerate() {
            let ts = FS / bd;
            let l = (ts.round() as usize).max(2);
            if l * 40 > n {
                continue;
            }
            let (mut a0, mut a1) = (C::default(), C::default());
            for i in 0..n {
                a0 += m0[i];
                a1 += m1[i];
                if i >= l {
                    a0 -= m0[i - l];
                    a1 -= m1[i - l];
                }
                d[i] = a1.norm_sqr() as f64 - a0.norm_sqr() as f64;
            }
            let (mut hi, mut lo) = (0.0f64, f64::INFINITY);
            for k in 0..12 {
                let (mut sum, mut cnt) = (0.0, 0);
                let mut t = l as f64 + ts * k as f64 / 12.0;
                while t < n as f64 {
                    sum += d[t as usize].abs();
                    cnt += 1;
                    t += ts;
                }
                if cnt == 0 {
                    continue;
                }
                sum /= cnt as f64;
                hi = hi.max(sum);
                lo = lo.min(sum);
            }
            eye[c] = if lo > 0.0 && lo.is_finite() {
                hi / lo
            } else {
                0.0
            };
        }
        let best = eye.iter().cloned().fold(0.0, f64::max);
        if best < EYE_MIN {
            return false;
        }
        for (c, &e) in eye.iter().enumerate() {
            if e >= 0.85 * best {
                self.baud = cand[c];
                self.st.baud = self.baud;
                return true;
            }
        }
        false
    }

    fn find_baud(&mut self) -> bool {
        if self.forced_baud <= 0.0 && self.find_baud_eye() {
            return true;
        }
        // the transition signal of the demodulated bits: power at the baud against nearby frequencies
        let cand = self.bauds();
        let n = self.y.len().min(32768);
        if n < 64 {
            return false;
        }
        let (m0, m1) = self.mixed(n);
        let win = 16;
        let mut disc = vec![0.0f64; n];
        let (mut a0, mut a1) = (C::default(), C::default());
        let mut p0 = 0.0;
        for i in 0..n {
            a0 += m0[i];
            a1 += m1[i];
            if i >= win {
                a0 -= m0[i - win];
                a1 -= m1[i - win];
            }
            disc[i] = a1.norm_sqr() as f64 - a0.norm_sqr() as f64;
            p0 += disc[i].abs();
        }
        let mean = p0 / n as f64;
        let mut trans = vec![false; n];
        let mut last = 0;
        for i in 1..n {
            let cur = if disc[i] > 0.6 * mean {
                1
            } else if disc[i] < -0.6 * mean {
                -1
            } else {
                last
            };
            if last != 0 && cur != last {
                trans[i] = true;
            }
            if cur != 0 {
                last = cur;
            }
        }
        let total = trans.iter().filter(|&&t| t).count() as f64;
        let mut vals = Vec::new();
        let mut best_v = 0.0f64;
        for &b in &cand {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (i, &t) in trans.iter().enumerate() {
                if t {
                    let a = -2.0 * PI * b * i as f64 / FS;
                    re += a.cos();
                    im += a.sin();
                }
            }
            let v = re.hypot(im);
            vals.push((b, v));
            best_v = best_v.max(v);
        }
        let best_b = vals
            .iter()
            .find(|kv| kv.1 >= 0.7 * best_v)
            .map(|kv| kv.0)
            .unwrap_or(0.0);
        if best_b <= 0.0 || total < 20.0 || best_v < 0.25 * total {
            return false;
        }
        self.baud = best_b;
        self.st.baud = best_b;
        true
    }

    /// Decide symbols from the stored 8 kHz signal (integrate over a symbol, noncoherent), with a Gardner-style clock
    /// tracker at the transitions (the C++ kept the first clock forever).
    fn slice(&mut self) {
        let ts = FS / self.baud;
        while self.t_next + ts + 2.0 < (self.y.len() + self.consumed) as f64 {
            let start = self.t_next - self.consumed as f64;
            if start < 0.0 {
                self.t_next += ts;
                continue;
            }
            let a = start as usize;
            let b = (start + ts) as usize;
            let (e0, e1) = energies(&self.y, a, b, self.f0, self.f1);
            let d = e1 - e0;
            let prev = self.prev_soft;
            if prev * d < 0.0 && start - ts / 2.0 >= 0.0 {
                let m = start - ts / 2.0;
                let (m0, m1) = energies(&self.y, m as usize, (m + ts) as usize, self.f0, self.f1);
                let dm = m1 - m0;
                let den = prev * prev + d * d;
                if den > 0.0 {
                    let en = (dm * (prev - d) / den).clamp(-1.0, 1.0);
                    self.t_next += CLOCK_GAIN * 0.5 * en * ts;
                }
            }
            self.prev_soft = d;
            self.mbits.push(if d > 0.0 { 1 } else { 0 });
            self.t_next += ts;
        }
    }

    /// Symbol clock: over the last 160 symbols pick the sub-symbol offset with the sharpest decisions.
    fn timing(&mut self) -> bool {
        let ts = FS / self.baud;
        let want = (160.0 * ts) as usize;
        if self.y.len() < want + (ts as usize) * 2 {
            return false;
        }
        let a = self.y.len() - want;
        let metric_at = |y: &[C], i0: f64, fa: f64, fb: f64| {
            let mut total = 0.0;
            let mut t = i0;
            while t + ts < want as f64 {
                let (e0, e1) = energies(y, a + t as usize, a + (t + ts) as usize, fa, fb);
                total += (e1 - e0).abs();
                t += ts;
            }
            total
        };
        let mut best_s = -1.0;
        let mut best_ph = 0.0;
        for k in 0..12 {
            let off = ts * k as f64 / 12.0;
            let m = metric_at(&self.y, off, self.f0, self.f1);
            if m > best_s {
                best_s = m;
                best_ph = off;
            }
        }
        if !self.refined {
            // the spectrum peaks of keyed tones sit near but not on the tones: search the pair around them
            self.refined = true;
            let (mut best_m, mut bf0, mut bf1) = (-1.0, self.f0, self.f1);
            let i0 = best_ph.floor();
            for d0 in (-36..=36).step_by(6) {
                for d1 in (-36..=36).step_by(6) {
                    let m = metric_at(&self.y, i0, self.f0 + d0 as f64, self.f1 + d1 as f64);
                    if m > best_m {
                        best_m = m;
                        bf0 = self.f0 + d0 as f64;
                        bf1 = self.f1 + d1 as f64;
                    }
                }
            }
            self.f0 = bf0;
            self.f1 = bf1;
            self.st.shift_hz = bf1 - bf0;
            self.st.centre_hz = (bf0 + bf1) / 2.0;
            return self.timing();
        }
        let abs = a as f64 + best_ph;
        let rel = abs - ts * (abs / ts).floor();
        self.t_next = self.consumed as f64 + rel;
        self.prev_soft = 0.0;
        true
    }

    // ---- ARQ-E / ARQ-N words ----
    fn words_arq(&mut self) {
        const W: usize = 7;
        const N: usize = 120;
        while self.lock_off < 0 && self.mbits.len() >= (N + 2) * W {
            // every alignment, polarity and inversion cycle whose words pass the parity check
            let mut cands: Vec<(f64, usize, u8, usize, usize)> = Vec::new();
            for pol in 0..2u8 {
                for off in 0..7 {
                    let passes: Vec<bool> = (0..N)
                        .map(|w| {
                            let ones: u32 = (0..W)
                                .map(|i| (self.mbits[off + w * W + i] ^ pol) as u32)
                                .sum();
                            ones % 2 == 1
                        })
                        .collect();
                    for cyc in [0usize, 4, 8] {
                        if self.kind == FskKind::ArqN && cyc != 0 {
                            continue;
                        }
                        for phi in 0..cyc.max(1) {
                            let ok = (0..N)
                                .filter(|&w| {
                                    let inv = cyc != 0 && w % cyc == phi;
                                    if inv { !passes[w] } else { passes[w] }
                                })
                                .count();
                            let mut s = ok as f64 / N as f64;
                            if cyc == 0 {
                                s -= 0.02;
                            }
                            if s >= 0.93 {
                                cands.push((s, off, pol, cyc, phi));
                            }
                        }
                    }
                }
            }
            // A word read one element late also passes the parity check whenever the next word is traffic (the
            // identification element is 0 in both): among the hypotheses that fit about as well as the best, take
            // the one with the most traffic words (the C++ took the first best and could lock one element off).
            let top = cands.iter().map(|c| c.0).fold(0.0, f64::max);
            let (mut bo, mut bp, mut bc, mut bph) = (-1i64, 0u8, 0usize, 0usize);
            let (mut best_traffic, mut best_seen) = (0usize, 0usize);
            for &(s, off, pol, cyc, phi) in &cands {
                if s < top - 0.04 {
                    continue;
                }
                let mut seen: BTreeMap<i32, i32> = BTreeMap::new();
                let mut traffic = 0;
                for w in 0..N {
                    let mut v = 0i32;
                    for i in 0..W {
                        v |= ((self.mbits[off + w * W + i] ^ pol) as i32) << i;
                    }
                    if cyc != 0 && w % cyc == phi {
                        v = !v & 0x7F;
                    }
                    if v & 1 == 0 {
                        traffic += 1;
                        *seen.entry(v).or_default() += 1;
                    }
                }
                if bo < 0 || traffic > best_traffic {
                    (bo, bp, bc, bph) = (off as i64, pol, cyc, phi);
                    best_traffic = traffic;
                    best_seen = seen.len();
                }
            }
            // an idle pattern passes the parity check at any rotation: only lock on varied traffic words
            if bo >= 0 && (best_seen < 10 || best_traffic < N / 5) {
                bo = -1;
            }
            if bo < 0 {
                self.mbits.drain(..7);
                continue;
            }
            self.lock_pol = bp;
            self.lock_cycle = bc;
            self.lock_phase = bph;
            self.st.detail = if bc != 0 {
                format!("cycle {bc}")
            } else {
                "no inversion".into()
            };
            self.st.state = 2;
            let m = format!(
                "{} word sync: {:.1} Bd, shift {:.0} Hz, {}",
                self.kind.name(),
                self.baud,
                self.st.shift_hz,
                self.st.detail
            );
            self.event(m);
            self.word_index = 0;
            self.mbits.drain(..bo as usize);
            self.lock_off = 0;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut ctrl = 0;
        let mut pos = 0;
        while self.mbits.len() >= pos + W {
            let mut w = 0i32;
            for i in 0..W {
                w |= ((self.mbits[pos + i] ^ self.lock_pol) as i32) << i;
            }
            pos += W;
            let inv = self.lock_cycle != 0
                && (self.word_index % self.lock_cycle as u64) as usize == self.lock_phase;
            self.word_index += 1;
            if inv {
                w = !w & 0x7F;
            }
            if w.count_ones() % 2 == 0 {
                self.st.bad += 1;
                self.lock_err = self.lock_err * 0.95 + 1.0;
                if self.lock_err > 8.0 {
                    self.event("word sync lost".into());
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    break;
                }
                continue;
            }
            self.lock_err *= 0.95;
            if w & 1 != 0 {
                ctrl += 1;
                continue;
            }
            let s = self.ita.put((w >> 1) & 31);
            self.out(&s);
        }
        self.mbits.drain(..pos);
        self.st.good += ctrl;
    }

    // ---- Bauer (Autospec, Spread) ----
    fn bauer_decode(w: i32) -> (i32, u32) {
        let mut best = 0;
        let mut bd = 11;
        for d in 0..32 {
            let c = d | (bauer_check(d) << 5);
            let dd = ((c ^ w) as u32).count_ones();
            if dd < bd {
                bd = dd;
                best = d;
            }
        }
        (best, bd)
    }

    fn word_at(&self, ch: usize, off: usize, s: usize, pol: u8) -> i32 {
        let mut w = 0;
        for k in 0..10 {
            w |= ((self.mbits[off + 10 * ch + k * s] ^ pol) as i32) << k;
        }
        w
    }

    fn words_bauer(&mut self) {
        let depths: &[usize] = if self.kind == FskKind::Autospec {
            &[1]
        } else {
            &[11, 21, 51]
        };
        const N: usize = 90;
        while self.lock_off < 0 && self.mbits.len() >= 10 * N + 9 * 51 + 12 {
            let (mut bo, mut bpol, mut b_s) = (0usize, 0u8, 1usize);
            let mut bs = 0.0;
            for &s in depths {
                for pol in 0..2u8 {
                    for off in 0..10 {
                        let ok = (0..N)
                            .filter(|&ch| {
                                let w = self.word_at(ch, off, s, pol);
                                (w >> 5) == bauer_check(w & 31)
                            })
                            .count();
                        let sc = ok as f64 / N as f64;
                        if sc > bs {
                            bs = sc;
                            bo = off;
                            bpol = pol;
                            b_s = s;
                        }
                    }
                }
            }
            let mut varied = false;
            if bs >= 0.80 {
                let mut seen: BTreeMap<i32, usize> = BTreeMap::new();
                for ch in 0..N {
                    *seen
                        .entry(self.word_at(ch, bo, b_s, bpol) & 31)
                        .or_default() += 1;
                }
                let top = seen.values().cloned().max().unwrap_or(0);
                varied = seen.len() >= 10 && top <= N * 3 / 5;
            }
            if bs < 0.80 || !varied {
                self.mbits.drain(..10);
                continue;
            }
            self.lock_off = 0;
            self.mbits.drain(..bo);
            self.lock_pol = bpol;
            self.lock_depth = b_s;
            self.st.detail = if self.kind == FskKind::Autospec {
                "Mk 1".into()
            } else {
                format!("SPREAD {b_s}")
            };
            let m = format!(
                "{} sync: {:.1} Bd, shift {:.0} Hz ({:.0} % of the code words consistent)",
                if self.kind == FskKind::Autospec {
                    "AUTOSPEC"
                } else {
                    self.st.detail.as_str()
                },
                self.baud,
                self.st.shift_hz,
                100.0 * bs
            );
            self.event(m);
            self.st.state = 2;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut pos = 0;
        while self.mbits.len() >= pos + 10 * 3 + 9 * self.lock_depth + 2 {
            let w = self.word_at(0, pos, self.lock_depth, self.lock_pol);
            pos += 10;
            let (d, dist) = Self::bauer_decode(w);
            if dist > 1 {
                self.st.bad += 1;
                self.lock_err = self.lock_err * 0.97 + 1.0;
                if self.lock_err > 12.0 {
                    self.event("sync lost".into());
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    break;
                }
                self.out("_");
                continue;
            }
            self.lock_err *= 0.97;
            let s = self.ita.put(d);
            self.out(&s);
        }
        self.mbits.drain(..pos);
    }

    // ---- G-TOR ----
    fn gtor_check(&mut self, ts: &[i32], is_golay: bool, invert: bool) -> bool {
        let mut f: Vec<u8> = Vec::new();
        for p in ts.chunks_exact(2) {
            let (a, b) = (p[0] & 0xFFF, p[1] & 0xFFF);
            f.push((a >> 4) as u8);
            f.push((((a & 15) << 4) | (b >> 8)) as u8);
            f.push(b as u8);
        }
        if f.len() < 4 {
            return false;
        }
        let got = ((f[f.len() - 2] as u16) << 8) | f[f.len() - 1] as u16;
        if gtor_crc(&f[..f.len() - 2]) != got {
            return false;
        }
        let status = f[f.len() - 3];
        let (cmd, comp, blk) = (
            (status >> 6) as usize & 3,
            (status >> 2) as usize & 3,
            status & 3,
        );
        let end = f.len() - 3;
        let mut body = String::new();
        if comp == 0 {
            let mut i = 0;
            while i < end {
                if f[i] == 0x1E {
                    break;
                }
                if f[i] == 0x1C && i + 1 < end {
                    i += 1;
                    body.push(if f[i] == 0x7E { '\x1e' } else { '\x1c' });
                    i += 1;
                    continue;
                }
                let c = f[i];
                body.push(if (0x20..0x7F).contains(&c) || c == b'\n' || c == b'\r' {
                    c as char
                } else {
                    '.'
                });
                i += 1;
            }
        } else {
            body = crate::common::hex(&f[..end]);
        }
        const CMDS: [&str; 4] = ["data", "changeover request", "disconnect", "connect"];
        const COMPS: [&str; 4] = [
            "",
            " Huffman (not expanded)",
            " swapped Huffman (not expanded)",
            "",
        ];
        let m = format!(
            "G-TOR {:.0} Bd {} block {}{}{}{}",
            self.baud,
            CMDS[cmd],
            blk,
            if is_golay { " (Golay form)" } else { "" },
            if invert { " (inverted)" } else { "" },
            COMPS[comp]
        );
        self.event(m);
        self.st.detail = format!("{} Bd", self.baud as i32);
        self.st.state = 2;
        self.st.good += 1;
        let mut text = String::new();
        if cmd == 0 && comp == 0 {
            text = body.clone();
            self.out(&body);
        } else if cmd == 3 || cmd == 2 {
            // connect / disconnect frames: show the raw call letters
            let mut call = String::new();
            for (i, &b) in f.iter().enumerate().take(20.min(end)) {
                let mut v = b;
                if i % 3 == 2 {
                    v = (((v & 0x0F) << 4) | (v >> 4)) & 0x7F;
                }
                if (0x20..0x7F).contains(&v) {
                    call.push(v as char);
                }
            }
            text = call.clone();
            self.event(format!("G-TOR {} frame, call field: {call}", CMDS[cmd]));
        }
        self.ev.gtor.push(GtorFrame {
            baud: self.baud,
            command: CMDS[cmd],
            block: blk,
            golay: is_golay,
            inverted: invert,
            text,
        });
        true
    }

    fn gtor_try(&mut self, start: usize) -> bool {
        let n_bytes = (self.baud * 0.24).round() as usize;
        let n = n_bytes * 8;
        if self.mbits.len() < start + n {
            return false;
        }
        let nt = n / 12;
        let mut tri = vec![0i32; nt];
        for b in 0..12 {
            for (t, v) in tri.iter_mut().enumerate() {
                if self.mbits[start + b * nt + t] != 0 {
                    *v |= 1 << (11 - b);
                }
            }
        }
        let g: Vec<i32> = tri
            .iter()
            .map(|&t| self.golay[t as usize & 0xFFF] as i32)
            .collect();
        let inv: Vec<i32> = tri.iter().map(|&t| !t & 0xFFF).collect();
        let invg: Vec<i32> = inv.iter().map(|&t| self.golay[t as usize] as i32).collect();
        self.gtor_check(&tri, false, false)
            || self.gtor_check(&g, true, false)
            || self.gtor_check(&inv, false, true)
            || self.gtor_check(&invg, true, true)
    }

    fn words_gtor(&mut self) {
        if self.golay.is_empty() {
            self.golay = gtor_golay_table();
        }
        let n = (self.baud * 1.92).round() as usize;
        let mut pos = 0;
        while self.mbits.len() > pos + n {
            if self.gtor_try(pos) {
                pos += n;
            } else {
                pos += 1;
            }
        }
        self.mbits.drain(..pos);
    }

    // ---- EFR (DIN 19244 frame) ----
    fn words_efr(&mut self) {
        const W: usize = 11;
        while self.mbits.len() >= 200 && self.lock_off < 0 {
            let (mut bo, mut bp) = (-1i64, 0u8);
            let mut bs = 0.0;
            for pol in 0..2u8 {
                for off in 0..11 {
                    let (mut ok, mut tot) = (0, 0);
                    let mut w = 0;
                    while off + (w + 1) * W <= self.mbits.len() && w < 9 {
                        let mut v = 0;
                        for i in 0..11 {
                            v |= ((self.mbits[off + w * W + i] ^ pol) as i32) << i;
                        }
                        if v & 1 == 0 && (v >> 10) == 1 {
                            ok += 1;
                        }
                        tot += 1;
                        w += 1;
                    }
                    if tot >= 8 {
                        let s = ok as f64 / tot as f64;
                        if s > bs + 1e-9 {
                            bs = s;
                            bo = off as i64;
                            bp = pol;
                        }
                    }
                }
            }
            if bs < 0.9 || bo < 0 {
                self.mbits.drain(..11);
                continue;
            }
            self.mbits.drain(..bo as usize);
            self.lock_off = 0;
            self.lock_pol = bp;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut pos = 0;
        while self.mbits.len() >= pos + W {
            let mut v = 0i32;
            for i in 0..W {
                v |= ((self.mbits[pos + i] ^ self.lock_pol) as i32) << i;
            }
            pos += W;
            if v & 1 != 0 || (v >> 10) != 1 {
                self.lock_err = self.lock_err * 0.9 + 1.0;
                if self.lock_err > 3.0 {
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    self.efr_bytes.clear();
                    break;
                }
                continue;
            }
            self.lock_err *= 0.9;
            let b = ((v >> 1) & 255) as u8;
            let p = (v >> 9) & 1;
            if (b.count_ones() & 1) as i32 != p {
                self.st.bad += 1;
                self.efr_bytes.clear();
                continue;
            }
            self.efr_bytes.push(b);
            if self.efr_bytes.len() > 4096 {
                self.efr_bytes.clear();
            }
            self.efr_parse();
        }
        self.mbits.drain(..pos);
    }

    fn efr_parse(&mut self) {
        loop {
            let s = self
                .efr_bytes
                .iter()
                .position(|&b| b == 0x68)
                .unwrap_or(self.efr_bytes.len());
            self.efr_bytes.drain(..s);
            if self.efr_bytes.len() < 4 {
                return;
            }
            let e = &self.efr_bytes;
            if e[1] != e[2] || e[3] != 0x68 {
                self.efr_bytes.remove(0);
                continue;
            }
            let l = e[1] as usize;
            if !(3..=40).contains(&l) {
                self.efr_bytes.remove(0);
                continue;
            }
            let total = 4 + l + 2;
            if e.len() < total {
                return;
            }
            let sum = e[4..4 + l].iter().fold(0u8, |a, &b| a.wrapping_add(b));
            let ok = sum == e[4 + l] && e[4 + l + 1] == 0x16;
            let data = e[7..4 + l].to_vec();
            let hx = crate::common::hex(&data);
            let m = format!(
                "EFR telegram {}: message {}, address {} / {}, {} data bytes: {}",
                if ok { "ok" } else { "bad checksum" },
                e[4],
                e[5],
                e[6],
                l - 3,
                hx
            );
            let tel = EfrTelegram {
                message: e[4],
                addr1: e[5],
                addr2: e[6],
                data,
            };
            self.efr_bytes.drain(..total);
            if ok {
                self.event(m);
                self.st.good += 1;
                self.st.state = 2;
                self.st.detail = "200 Bd, DIN 19244 frames".into();
                self.ev.text.push_str(&hx);
                self.ev.text.push('\n');
                self.ev.efr.push(tel);
            } else {
                // a telegram with a bad checksum is counted, not shown as a decode
                self.st.bad += 1;
            }
        }
    }

    // ---- MFSK tone pairs ----
    fn n_tones(&self) -> usize {
        if self.kind == FskKind::Piccolo6 { 6 } else { 8 }
    }
    fn tone_spacing(&self) -> f64 {
        if self.kind == FskKind::Piccolo6 {
            20.0
        } else {
            26.67
        }
    }

    fn find_mfsk(&mut self) -> bool {
        const N: usize = 8192;
        if self.y.len() < N {
            return false;
        }
        let p = self.power(N);
        let bin = FS / N as f64;
        let sp = self.tone_spacing();
        let k = self.n_tones();
        let mut sm = vec![0.0; p.len()];
        for i in 1..p.len() - 1 {
            sm[i] = p[i - 1] + p[i] + p[i + 1];
        }
        let idx = |f: f64| (((f / bin) + 0.5) as usize).min(sm.len() - 1);
        let (mut best, mut best_f) = (0.0, 0.0);
        let mut f = 300.0;
        while f < 3000.0 - k as f64 * sp {
            let e: f64 = (0..k).map(|t| sm[idx(f + t as f64 * sp)]).sum();
            if e > best {
                best = e;
                best_f = f;
            }
            f += 1.0;
        }
        let mean = sm.iter().sum::<f64>() / sm.len() as f64;
        if best < 20.0 * mean || best <= 0.0 {
            return false;
        }
        if self.kind == FskKind::Piccolo6 {
            // while it idles only the SYNC tones D and E (0-based 3 and 4) are on the air
            let strong: Vec<usize> = (0..k)
                .filter(|&t| sm[idx(best_f + t as f64 * sp)] > 0.25 * best)
                .collect();
            if strong.len() == 2 && strong[1] == strong[0] + 1 {
                best_f += (strong[0] as f64 - 3.0) * sp;
            }
        }
        self.mf_base = best_f;
        self.have_mfsk = true;
        self.st.centre_hz = best_f + (k as f64 - 1.0) * sp / 2.0;
        self.st.state = self.st.state.max(1);
        true
    }

    fn slot_energy(&self, t: f64, ts: f64, e: &mut [f64; 8]) {
        let a = t.max(0.0) as usize;
        let b = ((t + ts) as usize).min(self.y.len());
        for (k, ek) in e.iter_mut().enumerate().take(self.n_tones()) {
            let f = self.mf_base + k as f64 * self.tone_spacing();
            let w = C::new(
                (-2.0 * PI * f / FS).cos() as f32,
                (-2.0 * PI * f / FS).sin() as f32,
            );
            let mut r = C::new(1.0, 0.0);
            let mut s = C::default();
            for i in a..b {
                s += self.y[i] * r;
                r *= w;
            }
            *ek = s.norm_sqr() as f64;
        }
    }

    fn mf_timing(&mut self) -> bool {
        let cands: &[f64] = if self.kind == FskKind::Piccolo6 {
            &[50.0]
        } else {
            &[37.5, 50.0, 75.0]
        };
        let (mut best_v, mut best_t, mut best_off) = (0.0f64, 0.0f64, 0.0f64);
        let avail = self.y.len();
        let k = self.n_tones();
        for &ms in cands {
            let ts = ms * 1e-3 * FS;
            let need = (ts * 80.0) as usize;
            if avail < need {
                return false;
            }
            for q in 0..8 {
                let off = ts * q as f64 / 8.0;
                let mut metric = 0.0;
                for s in 0..70 {
                    let t = (avail - need) as f64 + off + s as f64 * ts;
                    let mut e = [0.0; 8];
                    self.slot_energy(t, ts, &mut e);
                    let total: f64 = e[..k].iter().sum();
                    let mx = e[..k].iter().cloned().fold(0.0, f64::max);
                    metric += if total > 0.0 { mx / total } else { 0.0 };
                }
                if metric > best_v * 1.05 || (metric > 0.9 * best_v && ts > best_t) {
                    best_v = best_v.max(metric);
                    best_t = ts;
                    best_off = off;
                }
            }
        }
        if best_v / 70.0 < 0.55 {
            return false;
        }
        self.mf_ts = best_t;
        self.mf_next =
            self.consumed as f64 + avail as f64 - ((best_t * 80.0) as usize) as f64 + best_off;
        self.mf_ready = true;
        self.slot_tones.clear();
        self.slot_pos = 0;
        self.st.detail = format!("{} ms tones", (self.mf_ts / FS * 1e3).round() as i32);
        true
    }

    fn slots_mfsk(&mut self) {
        while self.mf_next + self.mf_ts + 2.0 < (self.consumed + self.y.len()) as f64 {
            let rel = self.mf_next - self.consumed as f64;
            if rel < 0.0 {
                self.mf_next += self.mf_ts;
                continue;
            }
            let mut e = [0.0; 8];
            self.slot_energy(rel, self.mf_ts, &mut e);
            let mut bi = 0;
            for i in 1..self.n_tones() {
                if e[i] > e[bi] {
                    bi = i;
                }
            }
            self.slot_tones.push(bi);
            self.mf_next += self.mf_ts;
        }
        self.decode_pairs();
    }

    fn is_sync_p(a: usize, b: usize) -> bool {
        (a == 3 && b == 4) || (a == 4 && b == 3)
    }

    fn decode_pairs(&mut self) {
        let picc = self.kind == FskKind::Piccolo6;
        if self.pair_phase < 0 {
            if self.slot_tones.len() < 64 {
                return;
            }
            let mut s = [0.0; 2];
            for (ph, sv) in s.iter_mut().enumerate() {
                let (mut v, mut n) = (0i32, 0i32);
                let mut i = ph;
                while i + 1 < self.slot_tones.len() {
                    n += 1;
                    let (a, b) = (self.slot_tones[i], self.slot_tones[i + 1]);
                    if picc {
                        v += if a == 3 && b == 3 {
                            -5
                        } else if Self::is_sync_p(a, b) {
                            1
                        } else {
                            0
                        };
                    } else {
                        v += if b >= 4 { 1 } else { 0 };
                    }
                    i += 2;
                }
                *sv = if n > 0 { v as f64 / n as f64 } else { 0.0 };
            }
            self.pair_phase = if s[0] >= s[1] { 0 } else { 1 };
            self.slot_pos = self.pair_phase as usize;
            self.event(
                if picc {
                    "Piccolo tone pairs found"
                } else {
                    "Coquelet tone pairs found"
                }
                .into(),
            );
        }
        while self.slot_pos + 1 < self.slot_tones.len() {
            let (a, b) = (
                self.slot_tones[self.slot_pos],
                self.slot_tones[self.slot_pos + 1],
            );
            self.slot_pos += 2;
            if picc {
                if Self::is_sync_p(a, b) || (a == 4 && b == 4) || (a == 3 && b == 3) {
                    continue;
                }
                if a == 4 && b == 5 {
                    self.ita.fig = false;
                    continue;
                }
                if a == 5 && b == 5 {
                    self.ita.fig = true;
                    continue;
                }
                let c = PICC[a.min(5)][b.min(5)];
                if !c.is_empty() {
                    let mut s = c.to_string();
                    if self.ita.fig {
                        let c0 = c.as_bytes()[0];
                        if let Some(v) = (1..32).find(|&v| LTR[v] == c0 && FIG[v] != 0) {
                            s = (FIG[v] as char).to_string();
                        }
                    }
                    self.out(&s);
                } else {
                    self.st.bad += 1;
                }
            } else {
                if a == 0 && b == 7 {
                    self.idle_run += 1;
                    continue;
                }
                if self.idle_run > 0 && self.idle_run < 3 {
                    // tones 1 and 8 alternate at idle; a short run is the letter with that code
                    for _ in 0..self.idle_run {
                        let s = self.ita.put(coq_to_ita(bits_from_coq(0, 3)));
                        self.out(&s);
                    }
                }
                self.idle_run = 0;
                if b < 4 {
                    self.st.bad += 1;
                    continue;
                }
                let s = self.ita.put(coq_to_ita(bits_from_coq(a, b - 4)));
                self.out(&s);
            }
        }
        if self.slot_pos > 4096 {
            self.slot_tones.drain(..self.slot_pos);
            self.slot_pos = 0;
        }
    }

    fn pump(&mut self) {
        if self.kind.mfsk() {
            if !self.have_mfsk && !self.find_mfsk() {
                self.trim();
                return;
            }
            if !self.mf_ready && !self.mf_timing() {
                self.trim();
                return;
            }
            self.slots_mfsk();
            self.trim();
            return;
        }
        if !self.have_tones && !self.find_fsk_tones() {
            self.trim();
            return;
        }
        if self.baud <= 0.0 {
            if !self.find_baud() {
                if self.y.len() > 96000 {
                    self.have_tones = false;
                    self.refined = false;
                }
                self.trim();
                return;
            }
            if !self.timing() {
                self.baud = 0.0;
                self.trim();
                return;
            }
        }
        self.slice();
        match self.kind {
            FskKind::ArqE | FskKind::ArqN => self.words_arq(),
            FskKind::Autospec | FskKind::Spread => self.words_bauer(),
            FskKind::GTor => self.words_gtor(),
            FskKind::Efr => self.words_efr(),
            _ => {}
        }
        if self.mbits.len() > 20000 {
            let d = self.mbits.len() - 10000;
            self.mbits.drain(..d);
        }
        self.trim();
    }

    fn trim(&mut self) {
        if self.y.len() > 200_000 {
            let drop = self.y.len() - 100_000;
            self.y.drain(..drop);
            self.consumed += drop;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ita2_round_trip() {
        let mut v = Vec::new();
        let mut fig = false;
        for c in "HELLO 123 WORLD?".bytes() {
            encode_ita(c, &mut fig, &mut v);
        }
        let mut d = Ita2::default();
        let s: String = v.iter().map(|&c| d.put(c)).collect();
        assert_eq!(s, "HELLO 123 WORLD?");
    }

    #[test]
    fn bauer_corrects_one_error() {
        for d in 0..32 {
            let w = d | (bauer_check(d) << 5);
            for b in 0..10 {
                let (got, dist) = FskRx::bauer_decode(w ^ (1 << b));
                assert_eq!((got, dist), (d, 1));
            }
        }
    }

    #[test]
    fn coquelet_mapping_round_trip() {
        for v in 1..32 {
            let mut wire = 0;
            for i in 0..5 {
                if v & (1 << i) != 0 {
                    wire |= 1 << (4 - i);
                }
            }
            let t1 = (0..8).find(|&i| COQ1[i] == wire & 7).unwrap();
            let t2 = (0..4).find(|&i| COQ2[i] == (wire >> 3) & 3).unwrap();
            assert_eq!(coq_to_ita(bits_from_coq(t1, t2)), v);
        }
    }
}
