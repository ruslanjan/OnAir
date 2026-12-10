// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The OpenSky identifier (a port of `opensky_rx.cpp`): complex baseband at 96 kHz, a 12.5 kHz channel filter, then
//! blocks of 2^17 samples (1.37 s). The symbol rate is a line in the spectrum of the squared transitions of the
//! discriminator; the levels are counted in a histogram of the discriminator; the burst pattern comes from the
//! autocorrelation of the envelope; the occupied width holds 90 % of the power. Nothing is decoded.

use super::ID;
use crate::common::{CLp, clean, db};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput, RxStatus, TableOut};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub const RATE: f64 = 96_000.0;
const BLOCK: usize = 1 << 17;
const BAUD_LO: f64 = 2000.0;
const BAUD_HI: f64 = 25_000.0;
const WIDTH_FFT: usize = 1 << 15;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Measure {
    pub level_db: f32,
    pub baud: f64,
    pub line_db: f32,
    /// 2, 4, or 0 unclear.
    pub levels: u32,
    pub deviation_hz: f32,
    /// 0: continuous.
    pub burst_period_ms: f64,
    pub burst_duty: f32,
    pub occupied_hz: f32,
    pub looks_like_opensky: bool,
    pub verdict: String,
}

pub struct OpenSkyRx {
    lp: CLp,
    buf: Vec<Complex32>,
    prev: Complex32,
    fft_big: Arc<dyn Fft<f32>>,
    fft_w: Arc<dyn Fft<f32>>,
    last: Option<Measure>,
    last_class: Option<u8>,
    blocks: u64,
    decodes: u64,
    level_db: f32,
}

impl Default for OpenSkyRx {
    fn default() -> Self {
        Self::new()
    }
}

impl OpenSkyRx {
    pub fn new() -> OpenSkyRx {
        let mut p = FftPlanner::new();
        OpenSkyRx {
            lp: CLp::new(12_500.0, RATE),
            buf: Vec::with_capacity(BLOCK),
            prev: Complex32::new(0.0, 0.0),
            fft_big: p.plan_fft_forward(BLOCK),
            fft_w: p.plan_fft_forward(WIDTH_FFT),
            last: None,
            last_class: None,
            blocks: 0,
            decodes: 0,
            level_db: -200.0,
        }
    }

    pub fn last(&self) -> Option<&Measure> {
        self.last.as_ref()
    }

    fn analyse(&mut self) -> Option<Measure> {
        let n = self.buf.len();
        let mut disc = vec![0f32; n];
        let mut env = vec![0f32; n];
        let mut p = self.prev;
        for (i, &v) in self.buf.iter().enumerate() {
            let d = v * p.conj();
            disc[i] = (f64::from(d.im.atan2(d.re)) * RATE / (2.0 * PI)) as f32;
            env[i] = v.norm_sqr();
            p = v;
        }
        self.prev = p;
        let env_mean = env.iter().map(|&e| f64::from(e)).sum::<f64>() / n as f64;
        let env_max = env.iter().fold(0f32, |a, &e| a.max(e));
        let mut m = Measure {
            level_db: db(env_mean) as f32,
            ..Measure::default()
        };
        self.level_db = m.level_db;
        let on = 0.25 * env_max;
        m.burst_duty = env.iter().filter(|&&e| e > on).count() as f32 / n as f32;
        // the frequency statistics only where the carrier is on
        let mut d2 = Vec::with_capacity(n);
        let mut dis_m = 0f64;
        for i in 1..n {
            if env[i] > on && env[i - 1] > on {
                let df = disc[i] - disc[i - 1];
                d2.push(df * df);
                dis_m += f64::from(disc[i]);
            }
        }
        if d2.len() < 4096 || on.is_nan() || on <= 0.0 {
            return None;
        }
        dis_m /= d2.len() as f64;
        // the symbol rate: the line in the spectrum of the squared transitions
        let mut l = 1usize;
        while l * 2 <= d2.len() && l < BLOCK {
            l <<= 1;
        }
        d2.truncate(l);
        let mean = d2.iter().map(|&v| f64::from(v)).sum::<f64>() / l as f64;
        let mut s: Vec<Complex32> = d2
            .iter()
            .map(|&v| Complex32::new((f64::from(v) - mean) as f32, 0.0))
            .collect();
        if l == BLOCK {
            self.fft_big.process(&mut s);
        } else {
            FftPlanner::new().plan_fft_forward(l).process(&mut s);
        }
        let bin = RATE / l as f64;
        let lo = (BAUD_LO / bin) as usize;
        let hi = ((BAUD_HI / bin) as usize).min(l / 2 - 1);
        if hi <= lo + 2 {
            return None;
        }
        let mag: Vec<f32> = (0..=hi + 1)
            .map(|i| if i >= lo { s[i].norm_sqr() } else { 0.0 })
            .collect();
        let mut best = lo;
        for i in lo..=hi {
            if mag[i] > mag[best] {
                best = i;
            }
        }
        let mut sorted: Vec<f32> = mag[lo..=hi].to_vec();
        let mid = sorted.len() / 2;
        sorted.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let median = sorted[mid] + 1e-20;
        m.line_db = (10.0 * (f64::from(mag[best]) / f64::from(median)).log10()) as f32;
        let mut frac = 0.0;
        if best > lo && best < hi {
            let (a, b, c) = (
                f64::from(mag[best - 1]),
                f64::from(mag[best]),
                f64::from(mag[best + 1]),
            );
            let d = 2.0 * b - a - c;
            if d > 0.0 {
                frac = 0.5 * (c - a) / d;
            }
        }
        m.baud = if m.line_db > 8.0 {
            (best as f64 + frac) * bin
        } else {
            0.0
        };
        // the levels: a histogram of the discriminator where the carrier is on, its peaks counted
        let values: Vec<f32> = (0..n)
            .filter(|&i| env[i] > on)
            .map(|i| disc[i] - dis_m as f32)
            .collect();
        let span = values.iter().fold(0f32, |a, &v| a.max(v.abs()));
        const BINS: usize = 121;
        let mut h = [0f32; BINS];
        let scale = (BINS / 2) as f32 / (span * 1.05 + 1e-3);
        for &v in &values {
            let b = ((v * scale).round() as i64 + (BINS / 2) as i64).clamp(0, BINS as i64 - 1);
            h[b as usize] += 1.0;
        }
        let mut sm = [0f32; BINS];
        for i in 2..BINS - 2 {
            sm[i] = (h[i - 2] + 2.0 * h[i - 1] + 3.0 * h[i] + 2.0 * h[i + 1] + h[i + 2]) / 9.0;
        }
        let top = sm.iter().fold(0f32, |a, &v| a.max(v));
        let at: Vec<usize> = (4..BINS - 4)
            .filter(|&i| {
                sm[i] > 0.2 * top && sm[i] >= sm[i - 1] && sm[i] > sm[i + 1] && sm[i] >= sm[i - 2]
            })
            .collect();
        m.levels = match at.len() {
            2 | 3 => 2,
            k if k >= 4 => 4,
            _ => 0,
        };
        if at.len() >= 2 {
            m.deviation_hz = (at[at.len() - 1] - at[0]) as f32 / scale * 0.5;
        }
        // occupied width: the spectrum of the first 2^15 samples, grown from 0 Hz until 90 % of the power is inside
        {
            let mut w: Vec<Complex32> = (0..WIDTH_FFT)
                .map(|i| {
                    let h2 =
                        (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / WIDTH_FFT as f64).cos()) as f32;
                    self.buf[i] * h2
                })
                .collect();
            self.fft_w.process(&mut w);
            let ps: Vec<f64> = w.iter().map(|v| f64::from(v.norm_sqr())).collect();
            let total: f64 = ps.iter().sum();
            let mut inside = ps[0];
            let mut r = 0;
            while inside < 0.9 * total && r < WIDTH_FFT / 2 - 1 {
                r += 1;
                inside += ps[r] + ps[WIDTH_FFT - r];
            }
            m.occupied_hz = (2.0 * r as f64 * RATE / WIDTH_FFT as f64) as f32;
        }
        // the envelope period: autocorrelation of the envelope at 1 ms (lags 5 .. 400 ms)
        {
            let dec = (RATE / 1000.0) as usize;
            let mut e2: Vec<f64> = env
                .chunks_exact(dec)
                .map(|c| c.iter().map(|&v| f64::from(v)).sum::<f64>() / dec as f64)
                .collect();
            let mean = e2.iter().sum::<f64>() / e2.len().max(1) as f64;
            e2.iter_mut().for_each(|v| *v -= mean);
            let e0: f64 = e2.iter().map(|v| v * v).sum();
            let (mut best_lag, mut best_c) = (0usize, 0f64);
            for lag in 5..(e2.len() / 2).min(400) {
                let c: f64 = e2.iter().zip(e2[lag..].iter()).map(|(a, b)| a * b).sum();
                let c = c / (e0 + 1e-20);
                if c > best_c {
                    best_c = c;
                    best_lag = lag;
                }
            }
            m.burst_period_ms = if m.burst_duty < 0.97 && best_c > 0.5 {
                best_lag as f64
            } else {
                0.0
            };
        }
        m.looks_like_opensky = m.baud > 0.0 && (m.baud - 9600.0).abs() < 300.0 && m.levels == 4;
        m.verdict = if m.looks_like_opensky {
            format!(
                "Consistent with OpenSky: {:.0} baud, four frequency levels, {:.1} kHz wide{}. The traffic is encrypted and the framing is not public, so nothing is decoded.",
                m.baud,
                m.occupied_hz / 1e3,
                if m.burst_period_ms > 0.0 {
                    ", TDMA bursts"
                } else {
                    ""
                }
            )
        } else if m.baud > 0.0 {
            format!(
                "Measured {:.0} baud, {} level(s), {:.1} kHz wide: not the OpenSky pattern (9600 baud, four levels, 25 kHz channel).",
                m.baud,
                m.levels,
                m.occupied_hz / 1e3
            )
        } else {
            "No symbol rate found in the signal.".to_string()
        };
        Some(m)
    }

    fn table(m: &Measure) -> TableOut {
        let row = |k: &str, v: String| vec![k.to_string(), v];
        TableOut {
            key: "measurements".into(),
            title: "OpenSky identifier".into(),
            columns: vec!["Measurement".into(), "Value".into()],
            rows: vec![
                row(
                    "Symbol rate",
                    if m.baud > 0.0 {
                        format!("{:.0} baud", m.baud)
                    } else {
                        "-".into()
                    },
                ),
                row("Line above floor", format!("{:.1} dB", m.line_db)),
                row("Frequency levels", m.levels.to_string()),
                row("Deviation", format!("{:.0} Hz", m.deviation_hz)),
                row(
                    "Occupied width (90 %)",
                    format!("{:.1} kHz", m.occupied_hz / 1e3),
                ),
                row(
                    "Burst period",
                    if m.burst_period_ms > 0.0 {
                        format!("{:.0} ms", m.burst_period_ms)
                    } else {
                        "continuous".into()
                    },
                ),
                row("Duty", format!("{:.0} %", m.burst_duty * 100.0)),
                row("Level", format!("{:.1} dBFS", m.level_db)),
                row("Verdict", m.verdict.clone()),
            ],
        }
    }
}

impl Receiver for OpenSkyRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let v = self.lp.run(clean(x));
            self.buf.push(v);
            if self.buf.len() >= BLOCK {
                let r = self.analyse();
                self.buf.clear();
                self.blocks += 1;
                let Some(m) = r else {
                    continue;
                };
                let class = if m.looks_like_opensky {
                    2
                } else {
                    u8::from(m.baud > 0.0)
                };
                // one decode when the verdict changes, not one per block
                if self.last_class != Some(class) {
                    self.last_class = Some(class);
                    let d = Decode::new(ID, format!("OpenSky identifier: {}", m.verdict))
                        .field("opensky", m.looks_like_opensky)
                        .field("baud", format!("{:.0}", m.baud))
                        .field("levels", m.levels)
                        .field("deviation_hz", format!("{:.0}", m.deviation_hz))
                        .field("occupied_hz", format!("{:.0}", m.occupied_hz))
                        .field("burst_period_ms", format!("{:.0}", m.burst_period_ms))
                        .field("duty", format!("{:.2}", m.burst_duty));
                    self.decodes += 1;
                    out.decodes.push(d);
                }
                out.tables.push(Self::table(&m));
                self.last = Some(m);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let (locked, text) = match &self.last {
            Some(m) => (
                m.looks_like_opensky,
                format!(
                    "{}: {:.0} baud, {} levels",
                    if m.looks_like_opensky {
                        "OpenSky-like signal"
                    } else {
                        "not OpenSky"
                    },
                    m.baud,
                    m.levels
                ),
            ),
            None => (false, "analysing".to_string()),
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = OpenSkyRx::new();
    }
}
