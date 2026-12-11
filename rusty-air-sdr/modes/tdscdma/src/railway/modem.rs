// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CIR / FFSK modem at 48 kHz: two FM discriminators (a wide one, +-14 kHz, with the +-8 kHz pull-in of the
//! original receiver, and a narrow one, +-5.5 kHz, that follows the carrier and moves the FM threshold about 4 dB
//! lower), each followed by the audio decoder: a 300 - 4000 Hz band-pass, sliding 1200 / 1800 Hz tone detectors and
//! nine frame finders (eight fixed bit phases and one clock-recovered). A frame both paths find counts once.

use super::proto::{FrameFinder, Message};
use num_complex::Complex;
use rusty_air_sdr_core::Complex32;
use std::collections::BTreeMap;
use std::f64::consts::PI;

type Cd = Complex<f64>;
const RATE: f64 = 48_000.0;

fn lowpass(hz: f64) -> [f64; 257] {
    let mut taps = [0.0; 257];
    let mut sum = 0.0;
    for (i, t) in taps.iter_mut().enumerate() {
        let x = i as f64 - 128.0;
        let s = if x != 0.0 {
            (2.0 * PI * hz * x / RATE).sin() / (PI * x)
        } else {
            2.0 * hz / RATE
        };
        *t = s * (0.54 - 0.46 * (2.0 * PI * i as f64 / 256.0).cos());
        sum += *t;
    }
    for t in taps.iter_mut() {
        *t /= sum;
    }
    taps
}

/// Audio (FM discriminator output at 48 kHz) to frames.
#[derive(Clone)]
pub struct AudioDecoder {
    taps: [f64; 257],
    history: [f64; 514],
    head: usize,
    tone_head: usize,
    tone_history: [[Cd; 40]; 2],
    sums: [Cd; 2],
    finders: Vec<FrameFinder>,
    samples: u64,
    phase: f64,
    step: f64,
    previous: bool,
    recent: BTreeMap<Vec<u8>, f64>,
}

impl Default for AudioDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioDecoder {
    pub fn new() -> AudioDecoder {
        let lo = lowpass(300.0);
        let hi = lowpass(4000.0);
        let mut taps = [0.0; 257];
        let mut sum = 0.0;
        for i in 0..257 {
            taps[i] = hi[i] - lo[i];
            sum += taps[i];
        }
        taps[128] -= sum; // exactly zero DC gain
        AudioDecoder {
            taps,
            history: [0.0; 514],
            head: 0,
            tone_head: 0,
            tone_history: [[Cd::default(); 40]; 2],
            sums: [Cd::default(); 2],
            finders: vec![FrameFinder::default(); 9],
            samples: 0,
            phase: 0.0,
            step: 0.1,
            previous: false,
            recent: BTreeMap::new(),
        }
    }

    pub fn time_sec(&self) -> f64 {
        self.samples as f64 / RATE
    }

    pub fn syncs(&self) -> u64 {
        self.finders.iter().map(|f| f.syncs).sum()
    }

    pub fn failures(&self) -> u64 {
        self.finders
            .iter()
            .map(|f| f.crc_failures + f.rejected + f.ambiguous)
            .sum()
    }

    /// Messages found, each with its time (seconds of audio).
    pub fn feed(&mut self, audio: &[f32], out: &mut Vec<(f64, Message)>) {
        let mut found = Vec::new();
        for &a in audio {
            self.samples += 1;
            let v = if a.is_finite() { f64::from(a) } else { 0.0 };
            self.history[self.head] = v;
            self.history[self.head + 257] = v;
            // h[-j] is the sample j back
            let base = self.head + 257;
            let mut conditioned = 0.0;
            for (j, t) in self.taps.iter().enumerate() {
                conditioned += t * self.history[base - j];
            }
            self.head = (self.head + 1) % 257;
            for tone in 0..2 {
                let f = if tone == 1 { 1800.0 } else { 1200.0 };
                // the phase reference of the C++ uses the count before the increment
                let angle = -2.0 * PI * f * ((self.samples - 1) % 80) as f64 / RATE;
                let v = Cd::from_polar(conditioned, angle);
                self.sums[tone] += v - self.tone_history[tone][self.tone_head];
                self.tone_history[tone][self.tone_head] = v;
            }
            self.tone_head = (self.tone_head + 1) % 40;
            let bit = self.sums[0].norm_sqr() > self.sums[1].norm_sqr();
            let s = self.samples - 1;
            if s.is_multiple_of(5) {
                self.finders[((s % 40) / 5) as usize].feed(bit, &mut found);
            }
            if s.is_multiple_of(4) {
                if bit != self.previous {
                    // transitions belong halfway between sampling instants
                    let error = self.phase - 0.5;
                    self.phase -= 0.1 * error;
                    self.step = (self.step - 0.00005 * error).clamp(0.099, 0.101);
                }
                self.phase += self.step;
                if self.phase >= 1.0 {
                    self.phase -= 1.0;
                    self.finders[8].feed(bit, &mut found);
                }
                self.previous = bit;
            }
            let now = self.time_sec();
            for m in found.drain(..) {
                if let Some(&t) = self.recent.get(&m.raw)
                    && now - t < 0.15
                {
                    continue;
                }
                self.recent.insert(m.raw.clone(), now);
                out.push((now, m));
            }
            if self.samples.is_multiple_of(4800) {
                self.recent.retain(|_, t| now - *t <= 1.0);
            }
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Filter {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: Cd,
    z2: Cd,
}

impl Filter {
    /// Stage `i` of a 4th order Butterworth low-pass at 48 kHz.
    fn butter(hz: f64, i: usize) -> Filter {
        let w = 2.0 * PI * hz / RATE;
        let c = w.cos();
        let a = w.sin() / (2.0 * if i > 0 { 1.3066 } else { 0.5412 });
        Filter {
            b0: (1.0 - c) / 2.0 / (1.0 + a),
            b1: (1.0 - c) / (1.0 + a),
            b2: (1.0 - c) / 2.0 / (1.0 + a),
            a1: -2.0 * c / (1.0 + a),
            a2: (1.0 - a) / (1.0 + a),
            ..Filter::default()
        }
    }

    fn run(&mut self, x: Cd) -> Cd {
        let y = x * self.b0 + self.z1;
        self.z1 = x * self.b1 - y * self.a1 + self.z2;
        self.z2 = x * self.b2 - y * self.a2;
        y
    }
}

fn wrap(p: f64) -> f64 {
    if !(-PI..=PI).contains(&p) {
        crate::util::remainder(p, 2.0 * PI)
    } else {
        p
    }
}

/// The modem: complex baseband at 48 kHz in, messages out.
pub struct Modem {
    audio: AudioDecoder,
    narrow_audio: AudioDecoder,
    channel: [Filter; 2],
    narrow: [Filter; 2],
    previous: Complex32,
    narrow_prev: Complex32,
    power: f64,
    mean_deviation: f64,
    afc_hz: f64,
    afc_phase: f64,
    wide_pow: f64,
    wide_floor: f64,
    narrow_pow: f64,
    narrow_floor: f64,
    floor_n: u32,
    r1: Cd,
    noise_r1: Cd,
    nr1: Cd,
    n_noise_r1: Cd,
    recent: BTreeMap<Vec<u8>, f64>,
    wide_buf: Vec<f32>,
    narrow_buf: Vec<f32>,
}

impl Default for Modem {
    fn default() -> Self {
        Self::new()
    }
}

impl Modem {
    pub fn new() -> Modem {
        Modem {
            audio: AudioDecoder::new(),
            narrow_audio: AudioDecoder::new(),
            // room for the +-8 kHz transmitter errors seen by the original receiver
            channel: [Filter::butter(14_000.0, 0), Filter::butter(14_000.0, 1)],
            // the signal is about +-4.3 kHz wide (2.5 kHz deviation, tones up to 1.8 kHz)
            narrow: [Filter::butter(5_500.0, 0), Filter::butter(5_500.0, 1)],
            previous: Complex32::default(),
            narrow_prev: Complex32::default(),
            power: 0.0,
            mean_deviation: 0.0,
            afc_hz: 0.0,
            afc_phase: 0.0,
            wide_pow: 0.0,
            wide_floor: 0.0,
            narrow_pow: 0.0,
            narrow_floor: 0.0,
            floor_n: 0,
            r1: Cd::default(),
            noise_r1: Cd::default(),
            nr1: Cd::default(),
            n_noise_r1: Cd::default(),
            recent: BTreeMap::new(),
            wide_buf: Vec::new(),
            narrow_buf: Vec::new(),
        }
    }

    pub fn time_sec(&self) -> f64 {
        self.audio.time_sec()
    }

    pub fn level_db(&self) -> f32 {
        (10.0 * self.power.max(1e-20).log10()) as f32
    }

    /// The carrier offset the narrow path follows, Hz.
    pub fn afc_hz(&self) -> f64 {
        self.afc_hz
    }

    /// The mean discriminator output as a frequency, Hz.
    pub fn frequency_error_hz(&self) -> f64 {
        self.mean_deviation * RATE / (2.0 * PI)
    }

    pub fn syncs(&self) -> u64 {
        self.audio.syncs() + self.narrow_audio.syncs()
    }

    pub fn failures(&self) -> u64 {
        self.audio.failures() + self.narrow_audio.failures()
    }

    fn floor_step(pow: f64, floor: f64) -> f64 {
        (if pow < floor {
            1.0 / 2400.0
        } else if pow < 2.0 * floor {
            1.0 / 9600.0
        } else {
            1.0 / 480_000.0
        }) * (pow - floor)
    }

    pub fn feed(&mut self, iq: &[Complex32], out: &mut Vec<Message>) {
        self.wide_buf.clear();
        self.narrow_buf.clear();
        for &x in iq {
            let x = crate::util::clean(x);
            let xd = Cd::new(f64::from(x.re), f64::from(x.im));
            let mut v = xd;
            for f in self.channel.iter_mut() {
                v = f.run(v);
            }
            let y = Complex32::new(v.re as f32, v.im as f32);
            let lag = y * self.previous.conj();
            let deviation = lag.arg();
            self.wide_buf.push(deviation);
            self.previous = y;
            self.mean_deviation += (f64::from(deviation) - self.mean_deviation) / 4800.0;
            self.power += (v.norm_sqr() - self.power) / 2400.0;
            // the carrier for the narrow path: the lag-1 product of the wide path over 20 ms, less the same on noise alone
            let p = v.norm_sqr();
            if self.floor_n == 0 {
                self.wide_pow = p;
            }
            self.wide_pow += (p - self.wide_pow) / 960.0;
            if self.floor_n < 9600 {
                self.floor_n += 1;
                self.wide_floor = if self.floor_n <= 960 {
                    self.wide_pow
                } else {
                    self.wide_floor.min(self.wide_pow)
                };
            } else {
                self.wide_floor += Self::floor_step(self.wide_pow, self.wide_floor);
            }
            let l = Cd::new(f64::from(lag.re), f64::from(lag.im));
            self.r1 += (l - self.r1) / 960.0;
            let present = self.floor_n >= 9600 && self.wide_pow > 1.25 * self.wide_floor;
            if !present {
                self.noise_r1 += (l - self.noise_r1) / 9600.0;
            }
            self.afc_phase = wrap(self.afc_phase - 2.0 * PI * self.afc_hz / RATE);
            let mut u = xd * Cd::from_polar(1.0, self.afc_phase);
            for f in self.narrow.iter_mut() {
                u = f.run(u);
            }
            let z = Complex32::new(u.re as f32, u.im as f32);
            let nlag = z * self.narrow_prev.conj();
            self.narrow_buf.push(nlag.arg());
            self.narrow_prev = z;
            let np = f64::from(z.norm_sqr());
            if self.floor_n <= 1 {
                self.narrow_pow = np;
            }
            self.narrow_pow += (np - self.narrow_pow) / 960.0;
            if self.floor_n < 9600 {
                self.narrow_floor = if self.floor_n <= 960 {
                    self.narrow_pow
                } else {
                    self.narrow_floor.min(self.narrow_pow)
                };
            } else {
                self.narrow_floor += Self::floor_step(self.narrow_pow, self.narrow_floor);
            }
            let nl = Cd::new(f64::from(nlag.re), f64::from(nlag.im));
            self.nr1 += (nl - self.nr1) / 960.0;
            let n_present = self.floor_n >= 9600 && self.narrow_pow > 1.5 * self.narrow_floor;
            if !present && !n_present {
                self.n_noise_r1 += (nl - self.n_noise_r1) / 9600.0;
            }
            if present || n_present {
                let mut target = self.afc_hz;
                let sn = self.nr1 - self.n_noise_r1;
                let sw = self.r1 - self.noise_r1;
                if n_present && sn.norm_sqr() > 0.0 {
                    target = self.afc_hz + sn.arg() * RATE / (2.0 * PI);
                } else if sw.norm_sqr() > 0.0 {
                    target = sw.arg() * RATE / (2.0 * PI);
                }
                self.afc_hz =
                    (self.afc_hz + (target - self.afc_hz) / 240.0).clamp(-10_000.0, 10_000.0);
            }
        }
        let mut found = Vec::new();
        self.audio.feed(&self.wide_buf, &mut found);
        self.narrow_audio.feed(&self.narrow_buf, &mut found);
        let now = self.audio.time_sec();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (t, m) in found {
            // a burst both paths decode is one frame
            if let Some(&r) = self.recent.get(&m.raw)
                && (t - r).abs() < 0.25
            {
                continue;
            }
            self.recent.insert(m.raw.clone(), t);
            out.push(m);
        }
        self.recent.retain(|_, t| now - *t <= 1.0);
    }
}
