// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! STANAG 4481 naval HF broadcast, FSK part (port of core/src/hfutil/hfu_4481.cpp). From the text of STANAG 4481 Annex C:
//! single-channel RATT with a +-425 Hz shift about the assigned frequency (the space tone the higher), and multi-channel RATT on
//! up to 16 sub-carriers at (255 + 170 n) Hz, n = 1 .. 16, each shifted +-42.5 Hz. The PSK part of STANAG 4481 is the
//! STANAG 4285 waveform, its own mode. Per channel: the tones are found, the speed is measured (45.45, 50, 75 or 100 Bd) and
//! the bits are tried as ITA2 start-stop characters (1 start, 5 data, 1.5 stop). Plain text is shown; a stream that is not
//! start-stop (an encrypted, synchronous broadcast) is reported with its speed and bit count only. Nothing is decrypted.
//! Input: complex baseband at 24 kHz, the dial at 0 Hz, the audio tones at positive frequencies (USB).

use crate::dsp::median;
use num_complex::Complex64;
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_hfutil::common::{LoopGen, LoopOpt, Rng, clean, keep_tail, level_db, push_text};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("stanag_4481_fsk");
pub const RATE: f64 = 24_000.0;
/// Decisions at 6 kHz.
const DEC: u64 = 4;
const DS: f64 = RATE / DEC as f64;
/// Tone filters: 10 ms (one bit at 100 Bd).
const AVG: usize = 240;
const BAUDS: [f64; 4] = [45.45, 50.0, 75.0, 100.0];
const LTRS: u8 = 31;
const FIGS: u8 = 27;

const LETTERS: [u8; 32] = [
    0, b'E', b'\n', b'A', b' ', b'S', b'I', b'U', b'\r', b'D', b'R', b'J', b'N', b'F', b'C', b'K',
    b'T', b'Z', b'L', b'W', b'H', b'Y', b'P', b'Q', b'O', b'B', b'G', 0, b'M', b'X', b'V', 0,
];
const FIGURES: [u8; 32] = [
    0, b'3', b'\n', b'-', b' ', b'\'', b'8', b'7', b'\r', b'$', b'4', 0, b',', b'!', b':', b'(',
    b'5', b'"', b')', b'2', b'#', b'6', b'0', b'1', b'9', b'?', b'&', 0, b'.', b'/', b';', 0,
];

fn ita2_char(code: u8, figs: bool) -> u8 {
    if code > 31 {
        return 0;
    }
    if figs {
        FIGURES[code as usize]
    } else {
        LETTERS[code as usize]
    }
}

/// Appends the ITA2 code of `ch` to `out`, with a shift code when needed; false for a character ITA2 has not.
fn ita2_code(ch: u8, figs: &mut bool, out: &mut Vec<u8>) -> bool {
    for f in 0..2 {
        for c in 0..32u8 {
            if c == LTRS || c == FIGS || ita2_char(c, f == 1) != ch {
                continue;
            }
            if (f == 1) != *figs {
                out.push(if f == 1 { FIGS } else { LTRS });
                *figs = f == 1;
            }
            out.push(c);
            return true;
        }
    }
    false
}

/// The centre of sub-carrier n = 1 .. 16.
pub fn channel_hz(n: i32) -> f64 {
    255.0 + 170.0 * n as f64
}

#[derive(Clone)]
struct Tone {
    rot: Complex64,
    st: Complex64,
    ring: Vec<Complex64>,
    pos: usize,
    sum: Complex64,
    k: u32,
    inv2: f64,
}

impl Tone {
    fn new(hz: f64, len: usize) -> Self {
        let w = -2.0 * PI * hz / RATE;
        Tone {
            rot: Complex64::new(1.0, 0.0),
            st: Complex64::new(w.cos(), w.sin()),
            ring: vec![Complex64::default(); len],
            pos: 0,
            sum: Complex64::default(),
            k: 0,
            inv2: 1.0 / (len as f64 * len as f64),
        }
    }
    /// The mean amplitude squared over the filter length.
    fn step(&mut self, x: Complex32) -> f64 {
        let z = Complex64::new(x.re as f64, x.im as f64) * self.rot;
        self.rot *= self.st;
        self.k += 1;
        if self.k == 4096 {
            // keep the phasor on the unit circle and the sum exact
            self.rot /= self.rot.norm();
            self.k = 0;
            self.sum = self.ring.iter().sum();
        }
        self.sum += z - self.ring[self.pos];
        self.ring[self.pos] = z;
        self.pos = (self.pos + 1) % self.ring.len();
        self.sum.norm_sqr() * self.inv2
    }
}

/// ITA2 start-stop reader at one speed, on the 6 kHz decisions (1 = mark).
#[derive(Clone, Default)]
struct Async {
    t: f64,
    start: i64,
    earliest: i64,
    prev: u8,
    figs: bool,
    good: f64,
    bad: f64,
    chars: u64,
    errors: u64,
    bits_at: Vec<u8>,
}

enum AsyncOut {
    None,
    Char(u8),
    Error,
}

impl Async {
    fn new(baud: f64) -> Self {
        Async {
            t: DS / baud,
            start: -1,
            prev: 1,
            ..Default::default()
        }
    }
    fn push(&mut self, n: i64, b: u8) -> AsyncOut {
        let mut out = AsyncOut::None;
        if self.start < 0 && self.prev == 1 && b == 0 && n >= self.earliest {
            self.start = n;
            self.bits_at.clear();
        }
        if self.start >= 0 {
            self.bits_at.push(b);
            if (n - self.start) as f64 >= 6.5 * self.t {
                let at = |k: f64| {
                    let i = (k * self.t).round() as usize;
                    self.bits_at.get(i).copied().unwrap_or(1)
                };
                if at(0.5) == 0 && at(6.5) == 1 {
                    let mut c = 0u8;
                    for i in 0..5 {
                        c |= at(1.5 + i as f64) << i;
                    }
                    self.good = self.good * 0.97 + 1.0;
                    self.chars += 1;
                    if c == LTRS {
                        self.figs = false;
                    } else if c == FIGS {
                        self.figs = true;
                    } else {
                        let ch = ita2_char(c, self.figs);
                        if ch != 0 {
                            out = AsyncOut::Char(ch);
                        }
                    }
                    self.earliest = self.start + (7.0 * self.t) as i64;
                } else {
                    self.bad = self.bad * 0.97 + 1.0;
                    self.errors += 1;
                    out = AsyncOut::Error;
                    self.earliest = self.start + self.t as i64;
                }
                self.start = -1;
            }
        }
        self.prev = b;
        out
    }
}

/// What is known of one channel.
#[derive(Clone, Default, Debug)]
pub struct ChannelInfo {
    /// 1 .. 16 for the multi-channel sub-carriers, 0 for the single channel.
    pub n: i32,
    pub mark_hz: f64,
    pub space_hz: f64,
    pub active: bool,
    /// Measured.
    pub baud: f64,
    /// The bits frame as ITA2 start-stop characters.
    pub start_stop: bool,
    pub chars: u64,
    pub framing_errors: u64,
    pub bits: u64,
    pub snr_db: f64,
    /// The last characters.
    pub text: String,
}

#[derive(Clone)]
struct Chan {
    info: ChannelInfo,
    m: Tone,
    s: Tone,
    e: f64,
    fill: f64,
    asy: [Async; 4],
    last_bit: u8,
    last_edge: i64,
    run_err: [f64; 4],
    run_n: f64,
    locked: i32,
    pend: [String; 4],
}

impl Chan {
    fn new(n: i32, fm: f64, fs: f64) -> Self {
        Chan {
            info: ChannelInfo {
                n,
                mark_hz: fm,
                space_hz: fs,
                ..Default::default()
            },
            m: Tone::new(fm, AVG),
            s: Tone::new(fs, AVG),
            e: 0.0,
            fill: 0.0,
            asy: [
                Async::new(BAUDS[0]),
                Async::new(BAUDS[1]),
                Async::new(BAUDS[2]),
                Async::new(BAUDS[3]),
            ],
            last_bit: 1,
            last_edge: -1,
            run_err: [0.0; 4],
            run_n: 0.0,
            locked: -1,
            pend: Default::default(),
        }
    }
}

/// The STANAG 4481 FSK reader.
pub struct S4481 {
    multi: Vec<Chan>,
    single: Chan,
    single_on: bool,
    /// Between the sub-carriers: the noise floor (a full band leaks into these).
    refs: Vec<Tone>,
    ref_e: [f64; 16],
    /// Below and above the sub-carrier band: the noise floor when all 16 are on.
    outs: Vec<Tone>,
    out_e: [f64; 4],
    hist: Vec<Complex32>,
    n: u64,
    nd: i64,
    /// 0 nothing found, 1 single channel (+-425 Hz), 2 multi-channel (+-42.5 Hz sub-carriers).
    pub mode: i32,
    floor: f64,
}

/// What one push produced: (channel, text) pieces and event lines.
#[derive(Default)]
pub struct S4481Out {
    pub text: Vec<(i32, String)>,
    pub events: Vec<String>,
}

impl Default for S4481 {
    fn default() -> Self {
        Self::new()
    }
}

impl S4481 {
    pub fn new() -> Self {
        S4481 {
            multi: (1..=16)
                .map(|n| Chan::new(n, channel_hz(n) - 42.5, channel_hz(n) + 42.5))
                .collect(),
            single: Chan::new(0, 0.0, 850.0),
            single_on: false,
            // 40 ms: a sub-carrier tone 42.5 Hz away leaks in at about -15 dB
            refs: (1..=16)
                .map(|n| Tone::new(channel_hz(n) + 85.0, 4 * AVG))
                .collect(),
            ref_e: [0.0; 16],
            outs: [150.0, 220.0, 3120.0, 3200.0]
                .iter()
                .map(|&f| Tone::new(f, 4 * AVG))
                .collect(),
            out_e: [0.0; 4],
            hist: Vec::with_capacity(6000),
            n: 0,
            nd: 0,
            mode: 0,
            floor: 1e-15,
        }
    }

    fn noise_floor(&self) -> f64 {
        let mut v: Vec<f64> = self.ref_e.to_vec();
        let mid = median(&mut v);
        let mut o = self.out_e;
        o.sort_by(|a, b| a.total_cmp(b));
        mid.min(0.5 * (o[1] + o[2])).max(1e-15)
    }

    /// The single channel: the strongest pair of lines 850 Hz apart (Goertzel on the last 0.1 s, 10 Hz steps).
    fn search_single(&mut self, out: &mut S4481Out) {
        const L: usize = 2400;
        if self.hist.len() < L {
            return;
        }
        let a = self.hist.len() - L;
        let mut p = Vec::with_capacity(301);
        let mut f = 300.0;
        while f <= 3300.0 {
            let w = -2.0 * PI * f / RATE;
            let st = Complex64::new(w.cos(), w.sin());
            let mut r = Complex64::new(1.0, 0.0);
            let mut acc = Complex64::default();
            for &x in &self.hist[a..] {
                acc += Complex64::new(x.re as f64, x.im as f64) * r;
                r *= st;
            }
            p.push(acc.norm_sqr());
            f += 10.0;
        }
        let mut sorted = p.clone();
        let med = median(&mut sorted).max(1e-15);
        let mut bi = None;
        let mut bv = 0.0;
        for i in 0..p.len().saturating_sub(85) {
            let (lo, hi) = (p[i], p[i + 85]);
            if lo.min(hi) > 30.0 * med && lo + hi > bv {
                bv = lo + hi;
                bi = Some(i);
            }
        }
        let Some(bi) = bi else {
            return;
        };
        // the keyed line is broad: its centre of power within +-60 Hz
        let refine = |i: usize| {
            let (mut w, mut sw) = (0.0, 0.0);
            for j in i.saturating_sub(6)..=(i + 6).min(p.len() - 1) {
                let q = (p[j] - 3.0 * med).max(0.0);
                w += q;
                sw += q * (300.0 + 10.0 * j as f64);
            }
            if w > 0.0 {
                sw / w
            } else {
                300.0 + 10.0 * i as f64
            }
        };
        let (fm, fs) = (refine(bi), refine(bi + 85));
        // while it is on, only another signal moves it (the keying widens the lines)
        let tol = if self.single.info.active { 100.0 } else { 40.0 };
        if !self.single_on || (fm - self.single.info.mark_hz).abs() > tol {
            self.single = Chan::new(0, fm, fs);
            self.single_on = true;
            out.events.push(format!(
                "single channel: mark {fm:.0} Hz, space {fs:.0} Hz (shift {:.0} Hz)",
                fs - fm
            ));
        }
    }

    pub fn push(&mut self, x: &[Complex32], out: &mut S4481Out) {
        for &v in x {
            let decide = self.n.is_multiple_of(DEC);
            for k in 0..16 {
                let e = self.refs[k].step(v);
                if decide {
                    self.ref_e[k] = 0.995 * self.ref_e[k] + 0.005 * e;
                }
            }
            for k in 0..4 {
                let e = self.outs[k].step(v);
                if decide {
                    self.out_e[k] = 0.995 * self.out_e[k] + 0.005 * e;
                }
            }
            if decide {
                self.floor = self.noise_floor();
            }
            let mx = self.multi.iter().map(|c| c.e).fold(1e-20, f64::max);
            let (floor, nd, mode) = (self.floor, self.nd, self.mode);
            for c in self.multi.iter_mut() {
                chan_step(c, v, decide, floor, mx, nd, mode, out);
            }
            if self.single_on {
                let se = self.single.e;
                chan_step(&mut self.single, v, decide, floor, se, nd, mode, out);
            }
            self.hist.push(v);
            self.n += 1;
            if decide {
                self.nd += 1;
            }
            if self.n.is_multiple_of(6000) {
                // every 0.25 s: a single-channel signal leaks into one or two sub-carrier filters next to its tones;
                // three or more sub-carriers is multi-channel
                let act = self.multi.iter().filter(|c| c.info.active).count();
                if act < 3 {
                    self.search_single(out);
                }
                let m = if act >= 3 {
                    2
                } else if self.single_on && self.single.info.active {
                    1
                } else if act >= 1 {
                    2
                } else {
                    0
                };
                if m != self.mode {
                    self.mode = m;
                    out.events.push(
                        match m {
                            2 => "multi-channel FSK (+-42.5 Hz sub-carriers)",
                            1 => "single-channel FSK (+-425 Hz)",
                            _ => "no FSK broadcast",
                        }
                        .into(),
                    );
                }
                if self.hist.len() > 4800 {
                    self.hist.drain(..self.hist.len() - 2400);
                }
            }
        }
    }

    /// The active channels of the current mode.
    pub fn channels(&self) -> Vec<ChannelInfo> {
        if self.mode == 1 && self.single_on {
            vec![self.single.info.clone()]
        } else {
            self.multi
                .iter()
                .filter(|c| c.info.active)
                .map(|c| c.info.clone())
                .collect()
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn chan_step(
    c: &mut Chan,
    x: Complex32,
    decide: bool,
    floor: f64,
    max_e: f64,
    nd: i64,
    mode: i32,
    out: &mut S4481Out,
) {
    let em = c.m.step(x);
    let es = c.s.step(x);
    if !decide {
        return;
    }
    c.e = 0.995 * c.e + 0.005 * (em + es);
    // FSK keeps one tone on; a neighbour's leakage comes and goes
    c.fill = 0.995 * c.fill + 0.005 * if em + es > 0.3 * c.e { 1.0 } else { 0.0 };
    // on: well over the noise between the sub-carriers, one of the strong channels (a neighbour's leakage is about -15 dB),
    // and keyed (the single channel comes from the pair search)
    let on = c.e > 40.0 * floor && c.e > 0.3 * max_e && (c.info.n == 0 || c.fill > 0.7);
    if on != c.info.active {
        c.info.active = on;
        // in single-channel mode the sub-carrier filters next to its tones only see leakage
        if !(c.info.n != 0 && mode == 1) {
            let st = if on { "on" } else { "off" };
            out.events.push(if c.info.n != 0 {
                format!("channel {} ({:.0} Hz) {st}", c.info.n, channel_hz(c.info.n))
            } else {
                format!("single channel {st}")
            });
        }
    }
    c.info.snr_db = 10.0 * (c.e / floor + 1e-12).log10();
    if !on {
        return;
    }
    // a little hysteresis: no glitches at the edges (they would spoil the speed measured from the run lengths)
    let b = if (em - es).abs() < 0.2 * (em + es) {
        c.last_bit
    } else {
        u8::from(em > es)
    };
    c.info.bits += 1;
    // speed from the edges: the run lengths fit whole bits of the right speed
    if b != c.last_bit {
        if c.last_edge >= 0 {
            let r = (nd - c.last_edge) as f64;
            for k in 0..4 {
                let q = r / (DS / BAUDS[k]);
                let e = (q - q.round().max(1.0)).abs();
                c.run_err[k] = 0.98 * c.run_err[k] + 0.02 * e;
            }
            c.run_n = (c.run_n + 1.0).min(1e9);
        }
        c.last_edge = nd;
    }
    c.last_bit = b;
    // every speed is read at once; the first one whose characters keep framing is locked, and what it read so far is shown
    let mut text = String::new();
    for k in 0..4 {
        if let AsyncOut::Char(ch) = c.asy[k].push(nd, b) {
            if c.locked == k as i32 {
                text.push(ch as char);
            } else {
                c.pend[k].push(ch as char);
                keep_tail(&mut c.pend[k], 200);
            }
        }
    }
    if c.locked < 0 {
        // the speed that frames best, clearly (45.45 and 50 Bd frame each other now and then)
        let mut bk = 0;
        let mut bs = f64::MIN;
        for k in 0..4 {
            let sc = c.asy[k].good - 3.0 * c.asy[k].bad;
            if sc > bs {
                bs = sc;
                bk = k;
            }
        }
        if c.asy[bk].good >= 10.0 && c.asy[bk].bad < 0.35 * c.asy[bk].good {
            c.locked = bk as i32;
            text = std::mem::take(&mut c.pend[bk]) + &text;
        }
    } else if c.asy[c.locked as usize].bad > c.asy[c.locked as usize].good {
        c.locked = -1;
    }
    c.info.start_stop = c.locked >= 0;
    if c.info.start_stop {
        let k = c.locked as usize;
        c.info.baud = BAUDS[k];
        c.info.chars = c.asy[k].chars;
        c.info.framing_errors = c.asy[k].errors;
    } else if c.run_n > 20.0 {
        let mut k = 0;
        for i in 1..4 {
            if c.run_err[i] < c.run_err[k] {
                k = i;
            }
        }
        c.info.baud = if c.run_err[k] < 0.12 { BAUDS[k] } else { 0.0 };
    }
    if !text.is_empty() {
        c.info.text.push_str(&text);
        keep_tail(&mut c.info.text, 400);
        // leakage next to the other kind stays quiet
        if (c.info.n != 0 && mode != 1) || (c.info.n == 0 && mode != 2) {
            out.text.push((c.info.n, text));
        }
    }
}

// ---------------------------------------------------------------- receiver

pub struct S4481Receiver {
    rx: S4481,
    o: S4481Out,
    last_ch: i32,
    level: f32,
    decodes: u64,
    since_table: usize,
    last_rows: Vec<Vec<String>>,
}

impl Default for S4481Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl S4481Receiver {
    pub fn new() -> Self {
        S4481Receiver {
            rx: S4481::new(),
            o: S4481Out::default(),
            last_ch: -1,
            level: -200.0,
            decodes: 0,
            since_table: 0,
            last_rows: Vec::new(),
        }
    }
    fn table(&mut self, out: &mut RxOutput) {
        let rows: Vec<Vec<String>> = self
            .rx
            .channels()
            .iter()
            .map(|c| {
                vec![
                    if c.n != 0 {
                        c.n.to_string()
                    } else {
                        "single".into()
                    },
                    format!("{:.0}", c.mark_hz),
                    format!("{:.0}", c.space_hz),
                    if c.baud > 0.0 {
                        format!("{:.2}", c.baud)
                    } else {
                        "-".into()
                    },
                    if c.start_stop {
                        "text".into()
                    } else {
                        "sync".into()
                    },
                    c.chars.to_string(),
                    c.framing_errors.to_string(),
                    c.bits.to_string(),
                    format!("{:.0}", c.snr_db),
                    c.text
                        .chars()
                        .rev()
                        .take(40)
                        .collect::<String>()
                        .chars()
                        .rev()
                        .collect::<String>()
                        .replace(['\r', '\n'], " "),
                ]
            })
            .collect();
        // the bit counts change all the time: refresh on a change of anything else, or every 2 s
        let key = |r: &Vec<Vec<String>>| -> Vec<Vec<String>> {
            r.iter()
                .map(|x| {
                    x.iter()
                        .enumerate()
                        .filter(|(i, _)| *i != 7)
                        .map(|(_, v)| v.clone())
                        .collect()
                })
                .collect()
        };
        if key(&rows) == key(&self.last_rows) && self.since_table < 48_000 {
            return;
        }
        self.since_table = 0;
        self.last_rows = rows.clone();
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "STANAG 4481 channels".into(),
            columns: [
                "channel",
                "mark Hz",
                "space Hz",
                "Bd",
                "kind",
                "chars",
                "framing errors",
                "bits",
                "SNR dB",
                "last text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for S4481Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level = level_db(iq);
        let mut buf = Vec::with_capacity(iq.len().min(4096));
        for chunk in iq.chunks(4096) {
            buf.clear();
            buf.extend(chunk.iter().map(|&v| clean(v)));
            self.rx.push(&buf, &mut self.o);
            for (ch, t) in self.o.text.drain(..) {
                let mut s = String::new();
                if ch != self.last_ch {
                    s = if ch != 0 {
                        format!("\n[ch {ch}] ")
                    } else {
                        "\n[single] ".into()
                    };
                    self.last_ch = ch;
                }
                s.push_str(&t);
                push_text(out, "rx", &s);
            }
            for e in self.o.events.drain(..) {
                out.decodes
                    .push(Decode::new(ID, e.clone()).field("event", e));
                self.decodes += 1;
            }
            self.since_table += chunk.len();
            if self.since_table >= 12_000 {
                self.table(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let ch = self.rx.channels();
        let mut m = match self.rx.mode {
            2 => "multi-channel".to_owned(),
            1 => "single channel".to_owned(),
            _ => "searching".to_owned(),
        };
        for c in &ch {
            if c.n != 0 {
                m += &format!(
                    ", ch {} {}",
                    c.n,
                    if c.start_stop { "text" } else { "sync" }
                );
            } else {
                m += &format!(
                    ", {:.0}/{:.0} Hz {}",
                    c.mark_hz,
                    c.space_hz,
                    if c.start_stop { "text" } else { "sync" }
                );
            }
            if c.baud > 0.0 {
                m += &format!(" {:.2} Bd", c.baud);
            }
        }
        let snr = ch
            .iter()
            .map(|c| c.snr_db)
            .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |x| x.max(b))));
        RxStatus {
            locked: self.rx.mode != 0,
            level_db: self.level,
            snr_db: snr.filter(|v| v.is_finite()).map(|v| v as f32),
            text: format!("STANAG 4481 FSK: {m}"),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rx = S4481::new();
        self.o = S4481Out::default();
        self.last_ch = -1;
        self.last_rows.clear();
    }
}

// ---------------------------------------------------------------- generator

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub multi: bool,
    /// Single channel: the mark tone (ends in 75 Hz), the space 850 Hz above it.
    pub single_mark_hz: f64,
    pub baud: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            multi: false,
            single_mark_hz: 1275.0,
            baud: 75.0,
            lead_sec: 0.3,
            tail_sec: 0.3,
        }
    }
}

/// One channel's content: ITA2 text (start-stop), or random synchronous bits when `sync_bits` > 0 (an encrypted stream).
#[derive(Clone, Debug, Default)]
pub struct Content {
    pub n: i32,
    pub text: String,
    pub sync_bits: usize,
    pub seed: u64,
}

/// 24 kHz complex: the channels' keying for `seconds` (plus the lead and tail silence).
pub fn gen_stanag4481(c: &GenCfg, chans: &[Content], seconds: f64) -> Vec<Complex32> {
    let total = ((c.lead_sec + seconds + c.tail_sec).max(0.0) * RATE) as usize;
    let mut out = vec![Complex32::default(); total];
    let t_bit = RATE / c.baud;
    for ch in chans {
        let (fm, fs) = if c.multi {
            (channel_hz(ch.n) - 42.5, channel_hz(ch.n) + 42.5)
        } else {
            (c.single_mark_hz, c.single_mark_hz + 850.0)
        };
        // the keying as (level, length in samples)
        let mut seg: Vec<(u8, f64)> = vec![(1, 0.5 * RATE)]; // idle mark
        if ch.sync_bits > 0 {
            let mut r = Rng::new(ch.seed);
            for _ in 0..ch.sync_bits {
                seg.push(((r.next_u64() & 1) as u8, t_bit));
            }
        } else {
            let mut codes = vec![LTRS];
            let mut figs = false;
            for &x in ch.text.as_bytes() {
                ita2_code(x, &mut figs, &mut codes);
            }
            for code in codes {
                seg.push((0, t_bit));
                for i in 0..5 {
                    seg.push(((code >> i) & 1, t_bit));
                }
                seg.push((1, 1.5 * t_bit));
            }
        }
        seg.push((1, 0.3 * RATE));
        let mut t = c.lead_sec * RATE;
        let mut ph = 0.0f64;
        for (lv, len) in seg {
            let f = if lv != 0 { fm } else { fs };
            let (a, b) = (t as usize, ((t + len) as usize).min(total));
            for o in out.iter_mut().take(b).skip(a) {
                ph += 2.0 * PI * f / RATE;
                *o += Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            ph %= 2.0 * PI;
            t += len;
        }
    }
    let g = 0.3 / (chans.len().max(1) as f32).sqrt();
    for v in out.iter_mut() {
        *v *= g;
    }
    out
}

pub const TEST_TEXT: &str =
    "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

/// The engine test signal: multi-channel, text on channels 3 and 11, a synchronous stream on channel 7.
pub fn test_burst() -> Vec<Complex32> {
    let c = GenCfg {
        multi: true,
        ..Default::default()
    };
    gen_stanag4481(
        &c,
        &[
            Content {
                n: 3,
                text: TEST_TEXT.into(),
                sync_bits: 0,
                seed: 1,
            },
            Content {
                n: 7,
                text: String::new(),
                sync_bits: 600,
                seed: 2,
            },
            Content {
                n: 11,
                text: TEST_TEXT.into(),
                sync_bits: 0,
                seed: 3,
            },
        ],
        10.0,
    )
}

pub struct S4481Gen {
    lg: LoopGen,
}

impl S4481Gen {
    pub fn with(
        burst: Vec<Complex32>,
        cfo_hz: f64,
        ppm: f64,
        snr_db: Option<f64>,
        seed: u64,
    ) -> Self {
        let opt = LoopOpt {
            rate: RATE,
            cfo_hz,
            ppm,
            snr_db,
            amp: 0.2,
            gap_sec: 0.5,
            seed,
        };
        S4481Gen {
            lg: LoopGen::new(burst, &opt),
        }
    }
    pub fn period(&self) -> usize {
        self.lg.period()
    }
}

impl Generator for S4481Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.lg.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(S4481Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(S4481Gen::with(test_burst(), 0.0, 0.0, Some(30.0), 1234))
}
