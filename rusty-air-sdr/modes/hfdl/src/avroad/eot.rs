// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! AAR end-of-train telemetry (EOT to head of train, 457.9375 MHz) and head-of-train commands (452.9375 MHz): 1200 bit/s AFSK
//! (1200 / 1800 Hz) on NFM. Receive only. Frame: bit sync 101010..., the 11 bit frame sync 11100010010, 45 data bits, 18 check
//! bits: BCH(63,45) with the generator and the fixed XOR key published in PyEOT (Eric Reuter, GPL-3, DEF CON 26). Which tone is
//! which, and the field positions, follow PyEOT; demo3eot.wav from that project is the real-signal test.

use super::{Dec, Facts, Sink};
use crate::util::lowpass;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::ComplexFir;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::LazyLock;

/// The work rate: FM audio at 48 kHz.
pub const RATE: f64 = 48_000.0;
const SPS: usize = 40;
const HOP: u64 = 5;
const PHASES: usize = 8;
const SYNC: u32 = 0b10101011100010010; // the end of the bit sync, then the 11 bit frame sync
const BODY: usize = 63;
const GEN: u32 = 0b1111001101000001111; // the 19 bit generator, x^18 first
const KEY: u32 = 0b101011011101110000;

fn remainder(b: &[u8]) -> u32 {
    let mut r = 0u32;
    for &x in b {
        r = (r << 1) | x as u32;
        if (r >> 18) & 1 != 0 {
            r ^= GEN;
        }
    }
    r & 0x3FFFF
}

static TABLE: LazyLock<HashMap<u32, (i8, i8)>> = LazyLock::new(|| {
    let mut t = HashMap::new();
    let mut b = [0u8; BODY];
    for i in 0..BODY {
        b.fill(0);
        b[i] = 1;
        t.insert(remainder(&b), (i as i8, -1));
        for j in i + 1..BODY {
            b[j] = 1;
            t.insert(remainder(&b), (i as i8, j as i8));
            b[j] = 0;
        }
    }
    t
});

/// Checks the 63 bits d0 .. d44, c0 .. c17 as received and repairs up to two bits; `None` when it is not a codeword, else the
/// number of bits repaired.
pub fn eot_check(body: &mut [u8; BODY]) -> Option<u32> {
    let mut w = [0u8; BODY];
    for i in 0..45 {
        w[i] = body[44 - i];
    }
    for i in 0..18 {
        w[45 + i] = body[45 + i] ^ ((KEY >> (17 - i)) & 1) as u8;
    }
    let s = remainder(&w);
    if s == 0 {
        return Some(0);
    }
    let &(a, c) = TABLE.get(&s)?;
    let mut flip = |k: i8| {
        let k = k as usize;
        if k < 45 {
            body[44 - k] ^= 1;
        } else {
            body[k] ^= 1;
        }
    };
    flip(a);
    if c >= 0 {
        flip(c);
        Some(2)
    } else {
        Some(1)
    }
}

/// The fields of an EOT frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EotFrame {
    pub chaining: u32,
    pub battery_cond: u32,
    pub message_type: u32,
    pub unit: u32,
    pub pressure_psi: u32,
    pub battery_percent: u32,
    pub valve: u8,
    pub confirm: u8,
    pub turbine: u8,
    pub motion: u8,
    pub marker_battery: u8,
    pub marker_light: u8,
}

pub fn eot_parse(d: &[u8]) -> EotFrame {
    let lsb = |a: usize, n: usize| (0..n).fold(0u32, |v, i| v | ((d[a + i] as u32 & 1) << i));
    EotFrame {
        chaining: lsb(0, 2),
        battery_cond: ((d[3] as u32 & 1) << 1) | (d[2] as u32 & 1),
        message_type: ((d[4] as u32 & 1) << 2) | ((d[5] as u32 & 1) << 1) | (d[6] as u32 & 1),
        unit: lsb(7, 17),
        pressure_psi: lsb(24, 7),
        battery_percent: lsb(31, 7) * 100 / 127,
        valve: d[39] & 1,
        confirm: d[40] & 1,
        turbine: d[41] & 1,
        motion: d[42] & 1,
        marker_battery: d[43] & 1,
        marker_light: d[44] & 1,
    }
}

pub fn eot_text(f: &EotFrame, hot: bool) -> String {
    const BATT: [&str; 4] = ["not monitored", "very low", "low", "OK"];
    if hot {
        return format!("message type {}, unit {}", f.message_type, f.unit);
    }
    let arm = if f.message_type == 7 {
        if f.confirm != 0 { "armed" } else { "arming" }
    } else {
        "normal"
    };
    format!(
        "brake pipe {} psi, battery {} {}%, {}, {}, valve {}, marker light {}",
        f.pressure_psi,
        BATT[(f.battery_cond & 3) as usize],
        f.battery_percent,
        if f.motion != 0 { "moving" } else { "stopped" },
        arm,
        if f.valve != 0 { "open" } else { "closed" },
        if f.marker_light != 0 { "on" } else { "off" }
    )
}

#[derive(Clone, Copy)]
struct Phase {
    reg: u32,
    left: usize,
    serr: u32,
    body: [u8; BODY],
}

impl Default for Phase {
    fn default() -> Self {
        Phase {
            reg: 0,
            left: 0,
            serr: 0,
            body: [0; BODY],
        }
    }
}

/// Bits from the FM audio: a non-coherent tone pair over one bit, evaluated at 8 sampling phases.
pub struct Eot {
    lp: ComplexFir,
    prev: Complex32,
    m12: Complex32,
    m18: Complex32,
    buf: [f32; SPS],
    dc: f32,
    n: u64,
    ph: [Phase; PHASES],
    freq: f64,
    frames: u64,
    repaired: u64,
    syncs: u64,
    last_unit: u32,
    last_n: u64,
    last_key: [u8; 45],
    rot12: Vec<Complex32>,
    rot18: Vec<Complex32>,
}

impl Default for Eot {
    fn default() -> Self {
        Self::new()
    }
}

impl Eot {
    pub fn new() -> Eot {
        // the tone rotators repeat every 48000 samples (1200 and 1800 Hz are whole numbers of turns a second); 40 samples is enough
        // for 1200 Hz but not for 1800 Hz over a hop, so keep the full table of one 40 ms common period (1920 samples)
        let per = 1920usize;
        let r = |f: f64| -> Vec<Complex32> {
            (0..per)
                .map(|i| {
                    let a = 2.0 * PI * f * i as f64 / RATE;
                    Complex32::new(a.cos() as f32, -a.sin() as f32)
                })
                .collect()
        };
        Eot {
            lp: lowpass(RATE, 7500.0, 12000.0),
            prev: Complex32::new(1.0, 0.0),
            m12: Complex32::default(),
            m18: Complex32::default(),
            buf: [0.0; SPS],
            dc: 0.0,
            n: 0,
            ph: [Phase::default(); PHASES],
            freq: 457.9375e6,
            frames: 0,
            repaired: 0,
            syncs: 0,
            last_unit: 0,
            last_n: 0,
            last_key: [2; 45],
            rot12: r(1200.0),
            rot18: r(1800.0),
        }
    }
    fn hot(&self) -> bool {
        (self.freq - 452.9375e6).abs() < 1e6
    }
    /// One FM audio sample at 48 kHz (deviation units of 3 kHz).
    pub fn audio(&mut self, a: f32, s: &mut Sink) {
        self.dc += (a - self.dc) * 0.002; // a carrier offset is a DC term here; 1800 Hz is not orthogonal to it over one bit
        let a = a - self.dc;
        let i = (self.n % SPS as u64) as usize;
        let old = self.buf[i];
        self.buf[i] = a;
        let k = (self.n % 1920) as usize;
        // sliding sums: over the 40 sample window 1200 Hz turns once (the leaving sample used the same rotator) and 1800 Hz one
        // and a half times (the opposite one)
        self.m12 += self.rot12[k] * (a - old);
        self.m18 += self.rot18[k] * (a + old);
        self.n += 1;
        if self.n.is_multiple_of(HOP) {
            let p = ((self.n / HOP) % PHASES as u64) as usize;
            let b = if self.m12.norm() > self.m18.norm() {
                1
            } else {
                0
            };
            self.bit(p, b, s);
        }
    }
    fn bit(&mut self, pi: usize, b: u8, s: &mut Sink) {
        let p = &mut self.ph[pi];
        if p.left > 0 {
            p.body[BODY - p.left] = b;
            p.left -= 1;
            if p.left == 0 {
                let ph = *p;
                self.finish(&ph, s);
            }
            return;
        }
        p.reg = ((p.reg << 1) | b as u32) & 0x1FFFF;
        let se = (p.reg ^ SYNC).count_ones();
        if se <= 1 {
            p.left = BODY;
            p.serr = se;
            self.syncs += 1;
            s.energy();
        }
    }
    fn finish(&mut self, p: &Phase, s: &mut Sink) {
        let mut b = p.body;
        let Some(fixed) = eot_check(&mut b) else {
            s.bad();
            return;
        };
        if fixed == 2 && p.serr > 0 {
            // a sync with an error plus two repaired bits: three errors, which noise alone passes too often
            s.bad();
            return;
        }
        let mut key = [0u8; 45];
        key.copy_from_slice(&b[..45]);
        if self.n.saturating_sub(self.last_n) < (0.05 * RATE) as u64 && key == self.last_key {
            return; // the same frame through a neighbouring sampling phase
        }
        self.last_n = self.n;
        self.last_key = key;
        self.frames += 1;
        if fixed > 0 {
            self.repaired += 1;
        }
        let f = eot_parse(&b);
        self.last_unit = f.unit;
        s.good(0.0, 0.0);
        let hot = self.hot();
        s.row(
            if hot { "Head of train" } else { "End of train" },
            &format!("{:05}", f.unit),
            &eot_text(&f, hot),
            0.0,
            None,
        );
    }
}

impl Dec for Eot {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        let scale = (RATE / (2.0 * PI)) as f32 / 3000.0;
        for &v in x {
            let v = self.lp.process_sample(v);
            let a = (v * self.prev.conj()).arg() * scale;
            self.prev = v;
            self.audio(if a.is_finite() { a } else { 0.0 }, s);
        }
    }
    fn reset(&mut self) {
        self.lp.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.n = 0;
        self.dc = 0.0;
        self.buf = [0.0; SPS];
        self.m12 = Complex32::default();
        self.m18 = Complex32::default();
        self.ph = [Phase::default(); PHASES];
        self.last_n = 0;
        self.last_key = [2; 45];
    }
    fn set_freq(&mut self, hz: f64) {
        self.freq = hz;
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            format!("{} frames, last unit {}", self.frames, self.last_unit)
        } else if self.hot() {
            "listening for head-of-train commands".into()
        } else {
            "listening for end-of-train telemetry".into()
        };
        t.fact(
            "link",
            if self.hot() {
                "head of train to end of train, 452.9375 MHz"
            } else {
                "end of train to head of train, 457.9375 MHz"
            },
        );
        t.fact("frames repaired", self.repaired.to_string());
        t.fact("syncs", self.syncs.to_string());
    }
}

// ---------------------------------------------------------------- test signal

/// The fields of a generated frame (PyEOT field positions).
#[derive(Clone, Copy, Debug)]
pub struct EotFields {
    pub chaining: u32,
    pub batt: u32,
    pub kind: u32,
    pub unit: u32,
    pub psi: u32,
    pub charge: u32,
    pub valve: u8,
    pub conf: u8,
    pub motion: u8,
    pub light: u8,
}

impl Default for EotFields {
    fn default() -> Self {
        EotFields {
            chaining: 0,
            batt: 3,
            kind: 0,
            unit: 12345,
            psi: 90,
            charge: 100,
            valve: 1,
            conf: 0,
            motion: 1,
            light: 1,
        }
    }
}

pub fn eot_data_bits(f: &EotFields) -> Vec<u8> {
    let mut d = vec![0u8; 45];
    let mut lsb = |a: usize, n: usize, v: u32| {
        for i in 0..n {
            d[a + i] = ((v >> i) & 1) as u8;
        }
    };
    lsb(0, 2, f.chaining);
    lsb(7, 17, f.unit);
    lsb(24, 7, f.psi);
    lsb(31, 7, f.charge);
    d[2] = (f.batt & 1) as u8;
    d[3] = ((f.batt >> 1) & 1) as u8;
    d[4] = ((f.kind >> 2) & 1) as u8;
    d[5] = ((f.kind >> 1) & 1) as u8;
    d[6] = (f.kind & 1) as u8;
    d[39] = f.valve;
    d[40] = f.conf;
    d[42] = f.motion;
    d[44] = f.light;
    d
}

pub fn eot_frame_bits(d: &[u8], preamble: usize) -> Vec<u8> {
    let gpoly = b"1111001101000001111";
    let key = b"101011011101110000";
    let mut r = [0u8; 63];
    for i in 0..45 {
        r[i] = d[44 - i];
    }
    for i in 0..45 {
        if r[i] != 0 {
            for j in 0..19 {
                r[i + j] ^= gpoly[j] - b'0';
            }
        }
    }
    let mut b = Vec::new();
    for i in 0..preamble {
        b.push(((i ^ (preamble - 1)) & 1) as u8);
    }
    b.extend(b"11100010010".iter().map(|c| c - b'0'));
    b.extend_from_slice(&d[..45]);
    for i in 0..18 {
        b.push(r[45 + i] ^ (key[i] - b'0'));
    }
    b
}

/// Tone-keyed FM (AFSK): bits at `rate`, tones f0 / f1, peak deviation `dev`.
#[allow(clippy::too_many_arguments)]
pub fn append_afsk_fm(
    out: &mut Vec<Complex32>,
    bits: &[u8],
    bit_rate: f64,
    fs: f64,
    f0: f64,
    f1: f64,
    dev: f64,
    tone: &mut f64,
    carrier: &mut f64,
    ppm: f64,
) {
    let spb = fs / bit_rate * (1.0 + ppm * 1e-6);
    let mut pos = 0.0;
    let mut i = 0;
    while i < bits.len() {
        let f = if bits[i] != 0 { f1 } else { f0 };
        *tone += 2.0 * PI * f / fs;
        let a = tone.sin();
        *carrier += 2.0 * PI * dev * a / fs;
        out.push(Complex32::new(carrier.cos() as f32, carrier.sin() as f32));
        pos += 1.0;
        if pos >= spb {
            pos -= spb;
            i += 1;
        }
    }
}

/// A scene of frames at `fs` with gaps.
pub fn scene(fs: f64, frames: &[EotFields], gap: f64, ppm: f64) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); (fs * 0.05) as usize];
    let (mut tp, mut cp) = (0.0, 0.0);
    for f in frames {
        let bits = eot_frame_bits(&eot_data_bits(f), 69);
        append_afsk_fm(
            &mut x, &bits, 1200.0, fs, 1800.0, 1200.0, 3000.0, &mut tp, &mut cp, ppm,
        );
        x.resize(x.len() + (fs * gap) as usize, Complex32::default());
    }
    x
}
