// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RC model transmitters sending PPM frames (port of `core/src/x40/x40_rcppm.cpp`). The carrier is keyed (AM) or shifted
//! (FM) for a short pulse before each channel; the time from one pulse onset to the next is the channel (0.55 - 2.7 ms),
//! and a long gap (3.5 - 40 ms) closes a frame. The pulse is the state the carrier spends less time in, so inverted sets
//! work too. Receive only.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("rc_ppm");
pub const RATE: f64 = 200_000.0;

const WORK: f64 = 160_000.0;
const CUT: f64 = 40_000.0;
const MIN_CH: f64 = 0.55e-3;
const MAX_CH: f64 = 2.7e-3;
const SYNC_MIN: f64 = 3.5e-3;
const SYNC_MAX: f64 = 40e-3;

#[derive(Default)]
pub struct RcPpmDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    t_last: f64,
    time_in: [f64; 2],
    last_frame_ms: f64,
    last_row_t: f64,
    hi: f32,
    lo: f32,
    sm: f32,
    state: usize,
    pulse_state: usize,
    last_n: usize,
    stable: u32,
    inited: bool,
    idle: f64,
    frames: u64,
    chans: Vec<f64>,
    last: Vec<f64>,
}

impl RcPpmDec {
    pub fn new() -> Self {
        RcPpmDec::default()
    }
    fn step(&mut self, e: f32, out: &mut Sink) {
        self.t += 1.0 / self.rate;
        self.sm += 0.12 * (e - self.sm);
        let dn = 1.0 / (self.rate * 0.05) as f32;
        self.hi = if self.sm > self.hi {
            self.hi + 0.06 * (self.sm - self.hi)
        } else {
            self.hi - dn * (self.hi - self.sm)
        };
        self.lo = if self.sm < self.lo {
            self.lo - 0.06 * (self.lo - self.sm)
        } else {
            self.lo + dn * (self.sm - self.lo)
        };
        let span = self.hi - self.lo;
        let live = span > 0.25 * self.hi && self.hi > 1e-6;
        if !live {
            if self.state == 0 {
                self.idle += 1.0;
                if self.idle > self.rate * 0.1 {
                    self.chans.clear();
                    self.t_last = -1.0;
                }
            }
            return;
        }
        self.idle = 0.0;
        let mid = self.lo + 0.5 * span;
        let h = 0.12 * span;
        let ns = if self.state == 1 {
            usize::from(self.sm >= mid - h)
        } else {
            usize::from(self.sm > mid + h)
        };
        self.time_in[ns] = self.time_in[ns] * (1.0 - 1.0 / (self.rate * 0.5)) + 1.0 / self.rate;
        if self.inited && ns != self.state {
            self.state = ns;
            self.pulse_state = if self.time_in[0] < self.time_in[1] {
                0
            } else {
                1
            };
            if ns == self.pulse_state {
                self.onset(out);
            }
        }
        if !self.inited {
            self.state = ns;
            self.inited = true;
        }
    }
    fn onset(&mut self, out: &mut Sink) {
        out.energy();
        if self.t_last >= 0.0 {
            let d = self.t - self.t_last;
            if (SYNC_MIN..=SYNC_MAX).contains(&d) {
                self.end_frame(d, out);
            } else if (MIN_CH..=MAX_CH).contains(&d) {
                self.chans.push(d);
                if self.chans.len() > 16 {
                    self.chans.clear();
                }
            } else {
                self.chans.clear();
                if d < SYNC_MAX {
                    out.bad();
                }
            }
        }
        self.t_last = self.t;
    }
    fn end_frame(&mut self, sync: f64, out: &mut Sink) {
        let n = self.chans.len();
        if (2..=12).contains(&n) {
            let sum = sync + self.chans.iter().sum::<f64>();
            self.last_frame_ms = sum * 1e3;
            self.last = self.chans.clone();
            self.frames += 1;
            self.stable = if n == self.last_n { self.stable + 1 } else { 0 };
            self.last_n = n;
            if self.stable >= 1 {
                out.good(20.0 * (self.hi / self.lo.max(1e-9)).max(1.0).log10(), 0.0);
                if self.t - self.last_row_t >= 0.5 {
                    self.last_row_t = self.t;
                    let s: String = self
                        .chans
                        .iter()
                        .map(|c| format!("{:.2} ", c * 1e3))
                        .collect();
                    let fields = self
                        .chans
                        .iter()
                        .enumerate()
                        .map(|(i, c)| (format!("ch{}_ms", i + 1), format!("{:.3}", c * 1e3)))
                        .collect();
                    out.row_with(
                        "PPM frame",
                        format!("{n} ch"),
                        format!("{s}ms, frame {:.1} ms", self.last_frame_ms),
                        to_db(self.hi * self.hi),
                        fields,
                    );
                }
            }
        } else if n > 0 {
            out.bad();
        }
        self.chans.clear();
    }
}

impl Decoder for RcPpmDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.hi = 0.0;
        self.lo = 1e9;
        self.sm = 0.0;
        self.state = 0;
        self.t = 0.0;
        self.t_last = -1.0;
        self.chans.clear();
        self.time_in = [0.0; 2];
        self.last_n = 0;
        self.stable = 0;
        self.last_row_t = -1e9;
        self.pulse_state = 1;
        self.inited = false;
        self.idle = 0.0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a.norm(), out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.frames == 0 {
            t.headline = "no PPM frame yet".into();
            return;
        }
        let n = self.last_n;
        t.headline = format!(
            "{n} channel{}, frame {:.1} ms",
            if n == 1 { "" } else { "s" },
            self.last_frame_ms
        );
        t.fact("channels", n.to_string());
        t.fact("frame length", format!("{:.2} ms", self.last_frame_ms));
        t.fact(
            "frame rate",
            format!("{:.1} Hz", 1000.0 / self.last_frame_ms.max(1.0)),
        );
        t.fact(
            "pulse state",
            if self.pulse_state == 1 {
                "carrier low (AM notch or FM shift)"
            } else {
                "carrier high"
            },
        );
        for (i, c) in self.last.iter().enumerate() {
            t.fact(
                &format!("channel {}", i + 1),
                format!("{:.3} ms  {:+.0} %", c * 1e3, (c * 1e3 - 1.5) * 200.0),
            );
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(RcPpmDec::new()),
    ))
}

/// PPM test signal: channel lengths in ms, frame length in ms, pulse length in us, inverted polarity, clock error in ppm,
/// timing jitter in us (deterministic).
pub struct PpmSpec {
    pub ch_ms: Vec<f64>,
    pub frame_ms: f64,
    pub notch_us: f64,
    pub jitter_us: f64,
    pub clock_ppm: f64,
    pub invert: bool,
}

impl Default for PpmSpec {
    fn default() -> Self {
        PpmSpec {
            ch_ms: vec![1.5; 4],
            frame_ms: 20.0,
            notch_us: 350.0,
            jitter_us: 0.0,
            clock_ppm: 0.0,
            invert: false,
        }
    }
}

pub fn ppm_signal(p: &PpmSpec, fs: f64, seconds: f64, seed: u64) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let n = (fs * seconds) as usize;
    let (on, off) = (C32::new(1.0, 0.0), C32::new(0.0, 0.0));
    let mut x = vec![if p.invert { off } else { on }; n];
    let k = 1.0 + p.clock_ppm * 1e-6;
    let mut set = |t0: f64| {
        let a = (t0 * k * fs) as usize;
        let b = ((t0 + p.notch_us * 1e-6) * k * fs) as usize;
        for v in x.iter_mut().take(b).skip(a) {
            *v = if p.invert { on } else { off };
        }
    };
    let mut t = 0.0013;
    while t * k < seconds {
        let mut fr = 0.0;
        for c in &p.ch_ms {
            set(t + fr * 1e-3);
            fr += c + p.jitter_us * 1e-3 * r.gauss();
        }
        set(t + fr * 1e-3);
        t += p.frame_ms * 1e-3;
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let p = PpmSpec {
        ch_ms: vec![1.1, 1.5, 1.9, 1.3, 1.7, 1.5],
        frame_ms: 22.5,
        ..Default::default()
    };
    let n = (RATE * 0.225 * 4.0) as usize; // a whole number of frames
    let x = ppm_signal(&p, RATE, n as f64 / RATE, 1);
    Box::new(LoopGen::new(ID, x, 0.02, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn mix(x: &mut [C32], hz: f64, fs: f64) {
        for (i, v) in x.iter_mut().enumerate() {
            let p = 2.0 * std::f64::consts::PI * hz * i as f64 / fs;
            *v *= C32::new(p.cos() as f32, p.sin() as f32);
        }
    }

    #[test]
    fn channel_counts_polarity_offset_clock() {
        for n in [2usize, 6, 9] {
            for invert in [false, true] {
                for (off, ppm) in [(0.0, 0.0), (12_000.0, 50_000.0), (-15_000.0, -30_000.0)] {
                    let p = PpmSpec {
                        ch_ms: (0..n).map(|i| 1.0 + 0.1 * i as f64).collect(),
                        frame_ms: 22.5,
                        invert,
                        clock_ppm: ppm,
                        ..Default::default()
                    };
                    let mut x = ppm_signal(&p, RATE, 1.0, 1);
                    mix(&mut x, off, RATE);
                    let o = run(receiver().as_mut(), &x, 4096);
                    assert!(!o.decodes.is_empty(), "n {n} inv {invert} off {off}");
                    let id = o.decodes[0].fields.iter().find(|f| f.0 == "id").unwrap();
                    assert_eq!(id.1, format!("{n} ch"));
                }
            }
        }
    }

    #[test]
    fn values_and_noise() {
        let p = PpmSpec {
            ch_ms: vec![1.0, 1.25, 1.5, 1.75, 2.0],
            ..Default::default()
        };
        let x = ppm_signal(&p, RATE, 0.6, 1);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!((fact_num(&o, "channel 5") - 2.0).abs() < 0.02);
        assert!((fact_num(&o, "channel 1") - 1.0).abs() < 0.02);
        // 14 dB carrier to noise in 40 kHz, jitter 8 us, offset 8 kHz
        let p = PpmSpec {
            ch_ms: vec![1.2, 1.4, 1.6, 1.8, 1.5, 1.3],
            jitter_us: 8.0,
            ..Default::default()
        };
        let mut x = ppm_signal(&p, RATE, 2.0, 1);
        add_noise(&mut x, (10f64.powf(-1.4) * RATE / 40_000.0 / 2.0).sqrt(), 5);
        mix(&mut x, 8000.0, RATE);
        let mut rx = receiver();
        let o = run(rx.as_mut(), &x, 4096);
        assert!(o.decodes.len() >= 3, "{}", o.decodes.len());
        assert!(rx.status().locked);
    }

    #[test]
    fn no_false_frames_and_blocks() {
        let mut z = vec![C32::default(); (RATE * 3.0) as usize];
        add_noise(&mut z, 0.7, 9);
        assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        let mut c: Vec<C32> = (0..(RATE * 2.0) as usize)
            .map(|i| {
                C32::new(
                    (1.0 + 0.5 * (2.0 * std::f64::consts::PI * 7.0 * i as f64 / RATE).sin()) as f32,
                    0.0,
                )
            })
            .collect();
        add_noise(&mut c, 0.07, 9);
        assert!(run(receiver().as_mut(), &c, 4096).decodes.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 1.5) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.decodes.is_empty());
        let s = |o: &rusty_air_sdr_core::RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
    }
}
