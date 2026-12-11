// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MT63 keyboard chat (500 / 1000 / 2000 Hz, short or long interleave, found automatically): 64 carriers of
//! differential BPSK with Walsh-Hadamard coded characters. Port of core/src/mt63. Input: 12 kHz complex, the upper
//! sideband audio at positive frequencies (100 .. 3900 Hz searched).

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, keep_tail, push_text};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::Resampler;
use proto::{CARRIERS, Encoder, FFT};

pub const ID: ModeId = ModeId("mt63");
const CHANNEL: &str = "MT63";
const CHUNK: usize = 256;

pub struct Mt63Receiver {
    rs: Resampler,
    y8: Vec<Complex32>,
    buf: Vec<Complex32>,
    rx: rx::Mt63Rx,
    line: String,
    last_ch: u8,
    chars: u64,
    level: f32,
    decodes: u64,
}

impl Default for Mt63Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Mt63Receiver {
    pub fn new() -> Mt63Receiver {
        Mt63Receiver {
            rs: Resampler::with_passband(RATE, rx::FS, 0.95),
            y8: Vec::new(),
            buf: Vec::with_capacity(CHUNK),
            rx: rx::Mt63Rx::new(),
            line: String::new(),
            last_ch: 0,
            chars: 0,
            level: -200.0,
            decodes: 0,
        }
    }

    fn end_line(&mut self, out: &mut RxOutput) {
        let l = std::mem::take(&mut self.line);
        let t = l.trim();
        if t.is_empty() {
            return;
        }
        let calls = crate::cw::morse::callsigns(t);
        let mut d = Decode::new(ID, t.to_string())
            .field("bandwidth_hz", self.rx.bw)
            .field(
                "interleave",
                if self.rx.sel_intl == 2 {
                    "long"
                } else {
                    "short"
                },
            )
            .field("centre_hz", format!("{:.0}", self.rx.centre_hz()));
        if !calls.is_empty() {
            d = d.field("calls", calls.join(" "));
        }
        out.decodes.push(d);
        self.decodes += 1;
    }

    fn put(&mut self, ch: u8, out: &mut RxOutput) {
        self.chars += 1;
        if ch == 10 && self.last_ch == 13 {
            self.last_ch = ch;
            return;
        }
        self.last_ch = ch;
        if ch == 13 || ch == 10 {
            self.end_line(out);
            push_text(out, CHANNEL, "\n");
            return;
        }
        let ch = if ch == 9 { b' ' } else { ch };
        if !(32..=126).contains(&ch) {
            return;
        }
        self.line.push(ch as char);
        keep_tail(&mut self.line, 1000);
        push_text(out, CHANNEL, &(ch as char).to_string());
    }
}

impl Receiver for Mt63Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| clean(*v)).collect();
        let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.y8.clear();
        self.rs.process(&x, &mut self.y8);
        let y8 = std::mem::take(&mut self.y8);
        for v in &y8 {
            self.buf.push(clean(*v));
            if self.buf.len() == CHUNK {
                self.rx.process(&self.buf);
                self.buf.clear();
                for c in std::mem::take(&mut self.rx.chars) {
                    self.put(c, out);
                }
                for e in std::mem::take(&mut self.rx.events) {
                    if e.contains("lost") {
                        self.end_line(out);
                    }
                }
            }
        }
        self.y8 = y8;
    }
    fn status(&self) -> RxStatus {
        let r = &self.rx;
        RxStatus {
            locked: r.verified,
            level_db: self.level,
            snr_db: r.locked.then_some(r.snr.max(-5.0)),
            text: if r.verified {
                format!(
                    "MT63-{} {} at {:.0} Hz, AFC {:+.1} Hz, Walsh quality {:.1}, {} chars",
                    r.bw,
                    if r.sel_intl == 2 { "long" } else { "short" },
                    r.centre_hz(),
                    r.cfo_hz(),
                    r.quality,
                    self.chars
                )
            } else if r.locked {
                format!("MT63-{}: synchronising", r.bw)
            } else {
                "searching for MT63".into()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let (b, i) = (self.rx.bw_req, self.rx.intl_req);
        *self = Mt63Receiver::new();
        self.rx.bw_req = b;
        self.rx.intl_req = i;
    }
    fn params(&self) -> Vec<Param> {
        let bw = match self.rx.bw_req {
            500 => "500",
            1000 => "1000",
            2000 => "2000",
            _ => "auto",
        };
        let il = ["auto", "short", "long"][self.rx.intl_req.min(2) as usize];
        vec![
            Param::choice(
                "bandwidth",
                "Bandwidth Hz",
                bw,
                &["auto", "500", "1000", "2000"],
            ),
            Param::choice("interleave", "Interleave", il, &["auto", "short", "long"]),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "bandwidth" => self.rx.bw_req = value.parse().unwrap_or(0),
            _ => {
                self.rx.intl_req = ["auto", "short", "long"]
                    .iter()
                    .position(|s| *s == value)
                    .unwrap_or(0) as u8
            }
        }
        Ok(())
    }
}

/// MT63 test signal at 12 kHz: the text repeated with a pause, SNR in the signal's bandwidth.
pub struct Mt63Gen {
    text: Vec<u8>,
    bw: u32,
    pub centre: f64,
    pub clock_ppm: f64,
    pub drift_hz_min: f64,
    pub start_sec: f64,
    pub pause_sec: f64,
    enc: Encoder,
    amp: f64,
    sigma: f32,
    noise: Rng,
    n: u64,
    m: i64,
    sg: [[i8; CARRIERS]; 4],
    cur: [i8; CARRIERS],
    idx: usize,
    gap_left: i64,
    in_text: bool,
    ph: f64,
}

impl Mt63Gen {
    pub fn new(text: &str, bw: u32, long: bool, centre: f64, snr_db: f64, seed: u64) -> Mt63Gen {
        let e: f64 = (0..FFT)
            .map(|i| proto::pulse(i as f64).powi(2))
            .sum::<f64>()
            / proto::SYM_SEP as f64;
        let sigma = 0.02f64;
        let amp = (10f64.powf(snr_db / 10.0) * 2.0 * sigma * sigma * bw as f64
            / RATE
            / (CARRIERS as f64 * e))
            .sqrt();
        Mt63Gen {
            text: text.bytes().map(|b| b & 127).collect(),
            bw,
            centre,
            clock_ppm: 0.0,
            drift_hz_min: 0.0,
            start_sec: 1.0,
            pause_sec: 3.0,
            enc: Encoder::new(long, seed as u32),
            amp,
            sigma: sigma as f32,
            noise: Rng::new(seed),
            n: 0,
            m: -1,
            sg: [[1; CARRIERS]; 4],
            cur: [1; CARRIERS],
            idx: 0,
            gap_left: -1,
            in_text: false,
            ph: 0.0,
        }
    }

    fn t_sym(&self) -> f64 {
        proto::symbol_sec(self.bw) * (1.0 + self.clock_ppm * 1e-6)
    }

    fn next_code(&mut self) -> u8 {
        if self.gap_left < 0 {
            self.gap_left = (self.start_sec / self.t_sym()).round() as i64;
        }
        if !self.in_text {
            if self.gap_left > 0 {
                self.gap_left -= 1;
                return 0;
            }
            self.in_text = true;
            self.idx = 0;
        }
        if self.idx < self.text.len() {
            self.idx += 1;
            return self.text[self.idx - 1];
        }
        self.in_text = false;
        self.gap_left = (self.pause_sec / self.t_sym()).round() as i64;
        0
    }

    fn sample(&mut self) -> Complex32 {
        let t = self.n as f64 / RATE;
        let ts = self.t_sym();
        while (self.m + 1) as f64 * ts <= t {
            self.m += 1;
            let code = self.next_code();
            let bits = self.enc.process(code);
            let slot = (self.m & 3) as usize;
            for i in 0..CARRIERS {
                self.cur[i] *= if bits[i] == 1 { 1 } else { -1 };
                self.sg[slot][i] = self.cur[i];
            }
        }
        let r = proto::internal_rate(self.bw);
        let span = FFT as f64 / r;
        let sp = proto::carrier_spacing(self.bw);
        let mut out = Complex32::default();
        let mut a = self.m;
        while a > self.m - 4 && a >= 0 {
            let u = t - a as f64 * ts;
            if (0.0..span).contains(&u) {
                let w = proto::pulse(u * r);
                let g = &self.sg[(a & 3) as usize];
                let mut acc = Complex32::default();
                for i in 0..CARRIERS {
                    // carrier i at (i - 32) x spacing, phase continuous from t = 0
                    let ph = 2.0 * std::f64::consts::PI * (i as f64 - 32.0) * sp * t;
                    let ph = ph.rem_euclid(2.0 * std::f64::consts::PI);
                    acc += Complex32::from_polar(g[i] as f32, ph as f32);
                }
                out += acc * w as f32;
            }
            a -= 1;
        }
        self.ph = (self.ph
            + 2.0 * std::f64::consts::PI * (self.centre + self.drift_hz_min * t / 60.0) / RATE)
            .rem_euclid(2.0 * std::f64::consts::PI);
        self.n += 1;
        out * Complex32::from_polar(self.amp as f32, self.ph as f32)
    }
}

impl Generator for Mt63Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.sample();
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

/// The C++ test station: MT63-1000 short at 1500 Hz, 8 dB in 1 kHz.
pub const TEST_TEXT: &str = "CQ CQ CQ DE LY2ABC LY2ABC KO24 MT63 TEST PSE K\n";

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Mt63Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Mt63Gen::new(TEST_TEXT, 1000, false, 1500.0, 8.0, 1))
}
