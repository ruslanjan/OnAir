// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Satellite beacon Doppler curve logger (port of `core/src/x40/x40_dopplerlog.cpp`): a steady carrier within 14 kHz of the
//! tuned frequency is found every window (about 0.5 s) and its frequency logged; the flyby model
//! f(t) = fc - A (t - t0) / sqrt((t - t0)^2 + B^2) is fitted to a pass: TCA (t0), the carrier without Doppler (fc), the
//! largest Doppler (A), the steepest slope (A / B), and with the tuned frequency a rough speed and closest distance.
//! A pass ends when the carrier has been gone 20 s.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("doppler_log");
pub const RATE: f64 = 32_000.0;

const WORK: f64 = 40_000.0;
const CUT: f64 = 15_000.0;
const SEARCH_HZ: f64 = 14_000.0;
const GAP_END_SEC: f64 = 20.0;
const FIT_EVERY_SEC: f64 = 30.0;
const C_LIGHT: f64 = 299_792_458.0;
/// Readings kept per pass (about an hour).
const MAX_READINGS: usize = 8000;

#[derive(Clone, Copy)]
struct Rd {
    t: f64,
    hz: f64,
    db: f64,
}

#[derive(Clone, Copy, Default)]
struct Curve {
    ok: bool,
    fc: f64,
    a: f64,
    t0: f64,
    b: f64,
    rms: f64,
}

fn solve(r: &[Rd], t0: f64, b: f64) -> (f64, f64, f64) {
    let (mut sg, mut sgg, mut sy, mut sgy) = (0f64, 0f64, 0f64, 0f64);
    let n = r.len() as f64;
    for d in r {
        let u = d.t - t0;
        let g = -u / (u * u + b * b).sqrt();
        sg += g;
        sgg += g * g;
        sy += d.hz;
        sgy += g * d.hz;
    }
    let den = n * sgg - sg * sg;
    if den.abs() < 1e-12 {
        return (1e30, sy / n, 0.0);
    }
    let a = (n * sgy - sg * sy) / den;
    let fc = (sy - a * sg) / n;
    let mut e = 0.0;
    for d in r {
        let u = d.t - t0;
        let g = -u / (u * u + b * b).sqrt();
        let x = d.hz - fc - a * g;
        e += x * x;
    }
    (e, fc, a)
}

fn fit_curve(r: &[Rd]) -> Curve {
    let mut c = Curve::default();
    if r.len() < 12 {
        return c;
    }
    let ta = r[0].t;
    let tb = r[r.len() - 1].t;
    let (mut best, mut bt0, mut bb, mut bfc, mut ba) = (1e30, 0.0, 10.0, 0.0, 0.0);
    let step = 0.5f64.max((tb - ta) / 200.0);
    let mut t0 = ta - 0.3 * (tb - ta);
    while t0 <= tb + 0.3 * (tb - ta) {
        let mut b = 2.0;
        while b <= 600.0 {
            let (e, fc, a) = solve(r, t0, b);
            if e < best {
                (best, bt0, bb, bfc, ba) = (e, t0, b, fc, a);
            }
            b *= 1.12;
        }
        t0 += step;
    }
    let mut st = step;
    let mut sb = bb * 0.12;
    for _ in 0..4 {
        let (ct0, cb) = (bt0, bb);
        let mut t0 = ct0 - 2.0 * st;
        while t0 <= ct0 + 2.0 * st {
            let mut b = (cb - 2.0 * sb).max(1.0);
            while b <= cb + 2.0 * sb {
                let (e, fc, a) = solve(r, t0, b);
                if e < best {
                    (best, bt0, bb, bfc, ba) = (e, t0, b, fc, a);
                }
                b += sb / 2.0;
            }
            t0 += st / 2.0;
        }
        st /= 2.0;
        sb /= 2.0;
    }
    c.ok = true;
    c.fc = bfc;
    c.a = ba;
    c.t0 = bt0;
    c.b = bb;
    c.rms = (best / r.len() as f64).sqrt();
    c
}

#[derive(Default)]
pub struct DopplerLog {
    dec: Decimator,
    rate: f64,
    t: f64,
    centre: f64,
    win_sec: f64,
    last_seen: f64,
    last_fit: f64,
    last_t0: f64,
    last_row: f64,
    cur_hz: f64,
    n: usize,
    pass_no: i32,
    skip: usize,
    level: f32,
    win: Vec<f32>,
    buf: Vec<C32>,
    rd: Vec<Rd>,
    in_pass: bool,
    have: bool,
    curve: Curve,
}

impl DopplerLog {
    pub fn new() -> Self {
        DopplerLog::default()
    }

    fn slope_now(&self) -> f64 {
        let m = self.rd.len();
        if m >= 6 {
            let dt = self.rd[m - 1].t - self.rd[m - 6].t;
            if dt > 0.0 {
                return (self.rd[m - 1].hz - self.rd[m - 6].hz) / dt;
            }
        }
        0.0
    }

    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        let n = self.n;
        let ni = n as i64;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let bh = self.rate / n as f64;
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let hw = ((SEARCH_HZ / bh) as i64).min(ni / 2 - 1);
        let (mut kp, mut pk) = (0usize, 0f32);
        for d in -hw..=hw {
            let k = ((d + ni) % ni) as usize;
            if p[k] > pk {
                pk = p[k];
                kp = k;
            }
        }
        let mut nb = Vec::new();
        let cw = ((CUT / bh) as i64).min(ni / 2 - 1);
        let mut d = -cw;
        while d <= cw {
            let k = ((d + ni) % ni) as usize;
            let dist = ((k as i64 - kp as i64 + ni / 2) % ni + ni) % ni - ni / 2;
            if dist.abs() > 40 {
                nb.push(p[k]);
            }
            d += 3;
        }
        if nb.is_empty() {
            return;
        }
        let mid = nb.len() / 2;
        nb.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let noise = (nb[mid] as f64).max(1e-30) / 0.693;
        let mut pw = 0f64;
        for d in -3..=3i64 {
            pw += p[((kp as i64 + d + ni) % ni) as usize] as f64;
        }
        let db = 10.0 * (pw / (noise * 1.5)).log10();
        let present = pk as f64 > 40.0 * noise;
        if !present {
            if self.in_pass && self.t - self.last_seen > GAP_END_SEC {
                self.end_pass(out);
            }
            if self.in_pass {
                out.energy();
            }
            return;
        }
        let la = (p[(kp + n - 1) % n] as f64 + 1e-30).ln();
        let lb = (p[kp] as f64 + 1e-30).ln();
        let lc = (p[(kp + 1) % n] as f64 + 1e-30).ln();
        let den = la - 2.0 * lb + lc;
        let mut fb = (kp as f64
            + if den < -1e-12 {
                0.5 * (la - lc) / den
            } else {
                0.0
            })
            * bh;
        if fb > self.rate / 2.0 {
            fb -= self.rate;
        }
        if !self.in_pass {
            self.in_pass = true;
            self.rd.clear();
            self.curve = Curve::default();
            self.last_fit = self.t;
            out.row(
                "Pass",
                "start",
                format!("carrier found at {fb:+.0} Hz, {db:.1} dB over the noise"),
                db as f32,
            );
        }
        self.last_seen = self.t;
        self.cur_hz = fb;
        self.level = db as f32;
        if self.rd.len() < MAX_READINGS {
            self.rd.push(Rd {
                t: self.t - 0.5 * self.win_sec,
                hz: fb,
                db,
            });
        }
        out.good(db as f32, fb);
        if self.t - self.last_row >= 10.0 {
            self.last_row = self.t;
            let rate = self.slope_now();
            out.row(
                "Doppler",
                format!("{fb:+.0} Hz"),
                format!(
                    "t {:.0} s, {:+.1} Hz/s, {:.1} dB over the noise",
                    self.t, rate, db
                ),
                db as f32,
            );
        }
        if self.t - self.last_fit >= FIT_EVERY_SEC && self.rd.len() >= 40 {
            self.last_fit = self.t;
            self.curve = fit_curve(&self.rd);
        }
    }

    fn speed(&self) -> f64 {
        if self.centre > 0.0 {
            C_LIGHT * self.curve.a.abs() / (self.centre + self.curve.fc) / 1000.0
        } else {
            0.0
        }
    }

    fn end_pass(&mut self, out: &mut Sink) {
        self.in_pass = false;
        if self.rd.len() >= 20 {
            self.curve = fit_curve(&self.rd);
            if self.curve.ok {
                self.pass_no += 1;
                self.last_t0 = self.curve.t0;
                let c = self.curve;
                let v = self.speed();
                let extra = if self.centre > 0.0 {
                    format!(
                        "; speed {:.2} km/s, closest distance {:.0} km (straight-line model)",
                        v,
                        v * c.b
                    )
                } else {
                    String::new()
                };
                out.row_with(
                    "Pass",
                    format!("TCA {:.0} s", c.t0),
                    format!(
                        "{} readings; no-Doppler carrier {:+.1} Hz; Doppler span +-{:.0} Hz; steepest {:.1} Hz/s at TCA; fit {:.1} Hz RMS{}",
                        self.rd.len(),
                        c.fc,
                        c.a.abs(),
                        (c.a / c.b).abs(),
                        c.rms,
                        extra
                    ),
                    self.rd[self.rd.len() - 1].db as f32,
                    vec![
                        ("tca_s".into(), format!("{:.2}", c.t0)),
                        ("fc_hz".into(), format!("{:.2}", c.fc)),
                        ("steepest_hz_s".into(), format!("{:.3}", (c.a / c.b).abs())),
                    ],
                );
            }
        } else {
            out.row(
                "Pass",
                "short",
                format!(
                    "carrier seen for {} readings only, too few for a curve",
                    self.rd.len()
                ),
                0.0,
            );
        }
    }
}

impl Decoder for DopplerLog {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.n = 1;
        while (self.n * 2) as f64 <= self.rate {
            self.n *= 2;
        }
        self.win_sec = self.n as f64 / self.rate;
        let n = self.n;
        self.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.2 * self.rate) as usize;
        self.t = 0.0;
        self.rd.clear();
        self.last_seen = -1e9;
        self.last_fit = -1e9;
        self.pass_no = 0;
        self.in_pass = false;
        self.curve = Curve::default();
        self.last_row = -1e9;
        self.have = false;
        self.level = 0.0;
        self.cur_hz = 0.0;
    }
    fn set_center_hz(&mut self, hz: f64) {
        if hz.is_finite() {
            self.centre = hz;
        }
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.t += 1.0 / self.rate;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
            if self.buf.len() >= self.n {
                self.analyse(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.in_pass {
            t.headline = if self.pass_no > 0 {
                format!(
                    "no carrier; {} pass(es) logged, last TCA {:.0} s",
                    self.pass_no, self.last_t0
                )
            } else {
                "no beacon carrier in +-14 kHz of the tuned frequency".into()
            };
            if self.pass_no == 0 {
                return;
            }
        } else {
            let m = self.rd.len();
            let rate = self.slope_now();
            t.headline = format!(
                "carrier {:+.0} Hz, changing {:+.1} Hz/s, {} readings in this pass",
                self.cur_hz, rate, m
            );
            t.fact(
                "Doppler now",
                format!("{:+.0} Hz ({:+.1} Hz/s)", self.cur_hz, rate),
            );
            t.fact(
                "level",
                format!("{:.1} dB over the noise in the window", self.level),
            );
            if let Some(f) = self.rd.first() {
                t.fact(
                    "readings",
                    format!(
                        "{}, one every {:.2} s, first at {:.0} s",
                        m, self.win_sec, f.t
                    ),
                );
            }
        }
        let c = &self.curve;
        if c.ok {
            t.fact("time of closest approach", format!("{:.1} s", c.t0));
            t.fact(
                "carrier without Doppler",
                format!("{:+.1} Hz from the tuned frequency", c.fc),
            );
            t.fact("largest Doppler (far away)", format!("{:.0} Hz", c.a.abs()));
            t.fact(
                "steepest slope (at closest approach)",
                format!("{:.1} Hz/s", (c.a / c.b).abs()),
            );
            t.fact("fit error", format!("{:.1} Hz RMS", c.rms));
            if self.centre > 0.0 {
                let v = self.speed();
                t.fact(
                    "speed and closest distance (straight-line model)",
                    format!("{:.2} km/s, {:.0} km", v, v * c.b),
                );
            }
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(DopplerLog::new()),
    ))
}

mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
