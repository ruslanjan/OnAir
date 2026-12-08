// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The time signal receiver.
//!
//! At 8 kHz: a 1 s FFT finds the carrier and a mixer brings it to 0 Hz (then a phase difference tracks it). A 20 ms box filter
//! gives the carrier envelope at 1 kHz (LF stations), and for WWV / HLA the 100 Hz subcarrier envelope of the AM audio
//! (demodulated coherently against the box's carrier phase, so it has no threshold at low SNR). Each
//! second the envelope is averaged into a 1000-bin profile of the second; its edge (the carrier drop, JJY's rise, the subcarrier
//! pulse's start) gives the phase of the seconds and its levels the high and low marks. Each second is then read against them
//! (the carrier or pulse level in the tenths of the second) to a symbol, and the last frame of symbols is tried as a minute.

use std::collections::VecDeque;
use std::sync::Arc;

use num_complex::Complex64;
use onair_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus};
use rustfft::{Fft, FftPlanner};

use super::proto::*;
use super::{ID, RATE};
use crate::util::clean;

const CAR: usize = 160; // 20 ms
const R1: usize = 4096; // 4 s at 1 kHz
const LAG: i64 = 9; // a 1 kHz sample i stands for signal time (i - 9) ms
const ACQ_N: usize = 8192;
const MAX_OFFSET_HZ: f64 = 500.0;

/// A complex moving sum.
struct BoxSum {
    r: Vec<Complex64>,
    s: Complex64,
    i: usize,
    wraps: u32,
}

impl BoxSum {
    fn new(n: usize) -> BoxSum {
        BoxSum {
            r: vec![Complex64::new(0.0, 0.0); n],
            s: Complex64::new(0.0, 0.0),
            i: 0,
            wraps: 0,
        }
    }
    fn push(&mut self, v: Complex64) -> Complex64 {
        self.s += v - self.r[self.i];
        self.r[self.i] = v;
        self.i += 1;
        if self.i == self.r.len() {
            self.i = 0;
            self.wraps += 1;
            if self.wraps >= 64 {
                // no drift
                self.wraps = 0;
                self.s = self.r.iter().sum();
            }
        }
        self.s
    }
}

fn sym_char(s: u8, st: Station) -> char {
    match s {
        SMARK => 'M',
        SNONE => '-',
        SUNKNOWN => '?',
        _ if matches!(st, Station::Msf | Station::Bpc) => (b'0' + (s & 3)) as char,
        _ => (b'0' + (s & 1)) as char,
    }
}

pub struct TimeRx {
    req: Option<Station>,
    dial_hz: f64,
    st: Station,
    year_hint: i64,
    fft: Arc<dyn Fft<f32>>,
    acq: Vec<Complex32>,
    since_acq: u64,
    cfo: f64,
    ph: f64,
    k8: u64,
    car: BoxSum,
    sub: BoxSum,
    m100: Vec<Complex64>,
    dc: f64,
    env: Vec<f32>,
    /// WWV / HLA: the complex 100 Hz subcarrier at 1 kHz, its phase reference and levels
    envc: Vec<Complex32>,
    sub_ref: Complex64,
    sub_hi: f64,
    sub_lo: f64,
    n1k: i64,
    zprev: Complex64,
    cfo_acc: Complex64,
    prof: Vec<f32>,
    prof_secs: u32,
    locked: bool,
    phase: f64,
    hi: f64,
    lo: f64,
    depth: f64,
    next_sec: f64,
    sec_count: i64,
    syms: VecDeque<u8>,
    anchor: Option<(i64, i64)>,
    last_utc: i64,
    frames_ok: u64,
    level_db: f32,
    snr_db: f32,
    last_text: String,
    pending: Vec<Decode>,
}

impl Default for TimeRx {
    fn default() -> Self {
        Self::new()
    }
}

impl TimeRx {
    pub fn new() -> TimeRx {
        let m100 = (0..80)
            .map(|k| {
                Complex64::from_polar(1.0, -2.0 * std::f64::consts::PI * 100.0 * k as f64 / RATE)
            })
            .collect();
        TimeRx {
            req: None,
            dial_hz: 77_500.0,
            st: Station::Dcf77,
            year_hint: 0,
            fft: FftPlanner::new().plan_fft_forward(ACQ_N),
            acq: Vec::with_capacity(ACQ_N),
            since_acq: 0,
            cfo: 0.0,
            ph: 0.0,
            k8: 0,
            car: BoxSum::new(CAR),
            sub: BoxSum::new(CAR),
            m100,
            dc: 0.0,
            env: vec![0.0; R1],
            envc: vec![Complex32::new(0.0, 0.0); R1],
            sub_ref: Complex64::new(0.0, 0.0),
            sub_hi: 0.0,
            sub_lo: 0.0,
            n1k: 0,
            zprev: Complex64::new(0.0, 0.0),
            cfo_acc: Complex64::new(0.0, 0.0),
            prof: vec![0.0; 1000],
            prof_secs: 0,
            locked: false,
            phase: 0.0,
            hi: 1.0,
            lo: 0.0,
            depth: 0.0,
            next_sec: -1.0,
            sec_count: 0,
            syms: VecDeque::new(),
            anchor: None,
            last_utc: i64::MIN,
            frames_ok: 0,
            level_db: -200.0,
            snr_db: 0.0,
            last_text: String::new(),
            pending: Vec::new(),
        }
    }

    /// The year that two-digit years (and HLA's, which has none) are placed near; 0: the computer's.
    pub fn set_year_hint(&mut self, y: i64) {
        self.year_hint = y;
    }

    /// The symbols of the last seconds read (M marker, - none, ? unclear).
    pub fn symbol_line(&self) -> String {
        self.syms.iter().map(|&s| sym_char(s, self.st)).collect()
    }

    pub fn station(&self) -> Station {
        self.st
    }

    fn resolve(&self) -> Station {
        self.req
            .or_else(|| Station::for_khz(self.dial_hz / 1e3, Station::Msf))
            .unwrap_or(Station::Dcf77)
    }

    /// Start again (the station, the counts and the year hint stay).
    fn restart(&mut self) {
        let (req, dial, hint, ok) = (self.req, self.dial_hz, self.year_hint, self.frames_ok);
        let fft = self.fft.clone();
        *self = TimeRx {
            fft,
            ..TimeRx::new()
        };
        self.req = req;
        self.dial_hz = dial;
        self.year_hint = hint;
        self.frames_ok = ok;
        self.st = self.resolve();
    }

    fn t_now(&self) -> f64 {
        self.n1k as f64 / 1000.0
    }

    fn env_at(&self, i: i64) -> f64 {
        f64::from(self.env[i.rem_euclid(R1 as i64) as usize])
    }

    fn prof_at(&self, k: i64) -> f64 {
        f64::from(self.prof[k.rem_euclid(1000) as usize])
    }

    fn prof_mean(&self, a: i64, b: i64) -> f64 {
        (a..=b).map(|k| self.prof_at(k)).sum::<f64>() / (b - a + 1) as f64
    }

    /// The carrier: the strongest line within 500 Hz in a second of samples.
    fn acquire(&mut self) {
        let n = self.acq.len();
        let mut buf: Vec<Complex32> = self
            .acq
            .iter()
            .enumerate()
            .map(|(i, &x)| {
                x * (0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos())
            })
            .collect();
        self.acq.clear();
        self.fft.process(&mut buf);
        let p: Vec<f64> = buf.iter().map(|c| f64::from(c.norm_sqr())).collect();
        let kmax = (MAX_OFFSET_HZ * n as f64 / RATE) as i64;
        let at = |k: i64| p[k.rem_euclid(n as i64) as usize];
        let (mut best, mut bp) = (0i64, -1.0);
        for k in -kmax..=kmax {
            if at(k) > bp {
                bp = at(k);
                best = k;
            }
        }
        let mut sorted = p.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let median = sorted[n / 2];
        if !(bp > 100.0 * median) {
            return;
        }
        let (a, b, c) = (
            at(best - 1).max(1e-30).ln(),
            bp.max(1e-30).ln(),
            at(best + 1).max(1e-30).ln(),
        );
        let den = a - 2.0 * b + c;
        let d = if den.abs() > 1e-12 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let f = (best as f64 + d) * RATE / n as f64;
        if (f - self.cfo).abs() > 3.0 {
            self.cfo = f;
        }
    }

    fn sample(&mut self, x: Complex32) {
        if self.acq.len() < ACQ_N
            && (!self.locked && (self.k8 < ACQ_N as u64 || self.since_acq > 20 * RATE as u64))
        {
            self.acq.push(x);
            if self.acq.len() == ACQ_N {
                self.acquire();
                self.since_acq = 0;
            }
        }
        self.since_acq += 1;
        let lo = Complex64::from_polar(1.0, -self.ph);
        self.ph =
            (self.ph + 2.0 * std::f64::consts::PI * self.cfo / RATE) % (2.0 * std::f64::consts::PI);
        let x = Complex64::new(f64::from(x.re), f64::from(x.im)) * lo;
        let j = self.k8;
        self.k8 += 1;
        let c = self.car.push(x);
        let hf = self.st.hf();
        let mut e100 = 0.0;
        let mut c100 = Complex64::new(0.0, 0.0);
        if hf {
            // coherent AM: the audio in phase with the carrier (the 20 ms box, where the 100 Hz and the ticks cancel)
            let cn = c.norm();
            let am = if cn > 0.0 {
                (x * c.conj()).re / cn
            } else {
                0.0
            };
            self.dc += (am - self.dc) * if j < 800 { 0.01 } else { 1.0 / 4000.0 };
            let s = self.sub.push((am - self.dc) * self.m100[(j % 80) as usize]);
            c100 = s / CAR as f64;
            e100 = c100.norm();
        }
        if j % 8 == 7 {
            let e = c.norm() / CAR as f64;
            let v = if hf { e100 } else { e };
            let i = (self.n1k as usize) & (R1 - 1);
            self.env[i] = v as f32;
            self.envc[i] = Complex32::new(c100.re as f32, c100.im as f32);
            self.cfo_acc += c * self.zprev.conj();
            self.zprev = c;
            let b = (self.n1k % 1000) as usize;
            // the mean of the first seconds, then a slow average
            let a = (1.0 / (self.prof_secs as f32 + 1.0)).max(0.05);
            self.prof[b] += a * (v as f32 - self.prof[b]);
            if self.n1k % 1000 == 0 {
                self.level_db = (20.0 * (e + 1e-12).log10()) as f32;
            }
            self.n1k += 1;
            if self.n1k % 1000 == 0 {
                self.second();
            }
        }
    }

    /// LF: the always-high and the low parts of the second, ms from the edge.
    fn lf_regions(&self) -> (i64, i64, i64, i64) {
        match self.st {
            Station::Dcf77 => (300, 950, 20, 90),
            Station::Msf => (600, 950, 15, 85),
            Station::Wwvb => (850, 985, 20, 180),
            Station::Bpc => (450, 950, 20, 90),
            _ => (20, 180, 850, 985), // JJY
        }
    }

    fn rises(&self) -> bool {
        matches!(
            self.st,
            Station::Jjy40 | Station::Jjy60 | Station::Wwv | Station::Hla
        )
    }

    fn estimate(&mut self) {
        let sgn = if self.rises() { -1.0 } else { 1.0 };
        let (mut best, mut bs) = (0i64, f64::MIN);
        for b in 0..1000 {
            let s = sgn * (self.prof_mean(b - 12, b - 3) - self.prof_mean(b + 3, b + 12));
            if s > bs {
                bs = s;
                best = b;
            }
        }
        // the second starts at the edge, WWV's subcarrier 30 ms after it
        let start = best - if self.st == Station::Wwv { 30 } else { 0 };
        let (hi, lo) = if self.st.hf() {
            let h1 = if self.st == Station::Hla { 150 } else { 190 };
            (
                self.prof_mean(start + 40, start + h1),
                self.prof_mean(start + 910, start + 985),
            )
        } else {
            let (h0, h1, l0, l1) = self.lf_regions();
            (
                self.prof_mean(best + h0, best + h1),
                self.prof_mean(best + l0, best + l1),
            )
        };
        self.hi = hi;
        self.lo = lo;
        self.depth = if hi > 1e-12 { (hi - lo) / hi } else { 0.0 };
        let lvl = (hi + lo) / 2.0;
        let (mut cross, mut bd) = (best as f64, f64::MAX);
        for k in best - 20..=best + 20 {
            let (v0, v1) = (self.prof_at(k), self.prof_at(k + 1));
            let c = if sgn > 0.0 {
                v0 >= lvl && v1 < lvl
            } else {
                v0 <= lvl && v1 > lvl
            };
            if c && v1 != v0 {
                let x = k as f64 + (v0 - lvl) / (v0 - v1);
                if (x - best as f64).abs() < bd {
                    bd = (x - best as f64).abs();
                    cross = x;
                }
            }
        }
        let shift = if self.st == Station::Wwv { 30.0 } else { 0.0 };
        self.phase = ((cross - LAG as f64 - shift) / 1000.0).rem_euclid(1.0);
    }

    fn second(&mut self) {
        self.prof_secs += 1;
        let acc = std::mem::take(&mut self.cfo_acc);
        if self.locked && acc.norm() > 0.0 {
            let resid = acc.arg() / (2.0 * std::f64::consts::PI * 1e-3);
            if resid.abs() < 30.0 {
                self.cfo += 0.3 * resid;
            }
        }
        self.estimate();
        let was = self.locked;
        let need = if self.st.hf() { 0.25 } else { 0.3 };
        if self.prof_secs >= 4 {
            self.locked = if self.locked {
                self.depth > need * 0.7
            } else {
                self.depth > need
            };
        }
        if !self.locked {
            self.next_sec = -1.0;
            if was {
                self.anchor = None;
            }
            return;
        }
        if self.next_sec < 0.0 {
            self.next_sec = self.phase + (self.t_now() - 1.1 - self.phase).floor();
            self.syms.clear();
        }
        loop {
            let s = self.next_sec;
            if (s + 1.05) * 1000.0 + (LAG + 25) as f64 >= self.n1k as f64 {
                break;
            }
            if self.n1k as f64 - s * 1000.0 > (R1 - 200) as f64 {
                self.next_sec = -1.0;
                break;
            }
            self.read_second(s);
            let nx = s + 1.0;
            let mut adj = (self.phase - nx).rem_euclid(1.0);
            if adj > 0.5 {
                adj -= 1.0;
            }
            if adj.abs() > 0.05 {
                self.syms.clear();
                self.anchor = None;
            } else {
                adj *= 0.5;
            }
            self.next_sec = nx + adj;
        }
    }

    fn env_mean(&self, s: f64, a: i64, b: i64) -> f64 {
        let i0 = (s * 1000.0).round() as i64 + LAG;
        (a..=b).map(|k| self.env_at(i0 + k)).sum::<f64>() / (b - a + 1) as f64
    }

    fn envc_mean(&self, s: f64, a: i64, b: i64) -> Complex64 {
        let i0 = (s * 1000.0).round() as i64 + LAG;
        let sum: Complex64 = (a..=b)
            .map(|k| {
                let v = self.envc[(i0 + k).rem_euclid(R1 as i64) as usize];
                Complex64::new(f64::from(v.re), f64::from(v.im))
            })
            .sum();
        sum / (b - a + 1) as f64
    }

    /// WWV / HLA: the subcarrier's level in the tenths of this second, in phase with its running reference (coherent, so the
    /// noise does not lift the low level).
    fn sub_levels(&mut self, s: f64) -> Option<[f64; 10]> {
        let h1 = if self.st == Station::Hla { 150 } else { 190 };
        let r = self.envc_mean(s, 40, h1);
        // the reference follows a slow turn of the subcarrier's phase (a sample clock that is off)
        let fresh = self.sub_ref.norm() == 0.0;
        self.sub_ref = if fresh {
            r
        } else {
            self.sub_ref * 0.6 + r * 0.4
        };
        let n = self.sub_ref.norm();
        if !(n > 1e-12) {
            return None;
        }
        let unit = (self.sub_ref / n).conj();
        let hi = (r * unit).re;
        let lo = (self.envc_mean(s, 910, 985) * unit).re;
        let a = if fresh { 1.0 } else { 0.3 };
        self.sub_hi += a * (hi - self.sub_hi);
        self.sub_lo += a * (lo - self.sub_lo);
        let span = self.sub_hi - self.sub_lo;
        if !(span > 1e-12) {
            return None;
        }
        let mut u = [0.0; 10];
        for (k, v) in u.iter_mut().enumerate() {
            let k = k as i64;
            *v = ((self.envc_mean(s, k * 100 + 40, k * 100 + 90) * unit).re - self.sub_lo) / span;
        }
        Some(u)
    }

    fn classify(&mut self, s: f64) -> u8 {
        let hf = self.st.hf();
        let span = self.hi - self.lo;
        if !(span.abs() > 1e-12) {
            return SUNKNOWN;
        }
        let mut u = [0.0f64; 10];
        if hf {
            match self.sub_levels(s) {
                Some(v) => u = v,
                None => return SUNKNOWN,
            }
        } else {
            for (k, v) in u.iter_mut().enumerate() {
                let k = k as i64;
                *v = (self.env_mean(s, k * 100 + 15, k * 100 + 85) - self.lo) / span;
            }
        }
        // the noise in a steady part of this second
        let (q0, q1) = if hf {
            (910, 985)
        } else {
            (self.lf_regions().0, self.lf_regions().1)
        };
        let i0 = (s * 1000.0).round() as i64 + LAG;
        let n = (q1 - q0 + 1) as f64;
        let m = (q0..=q1).map(|k| self.env_at(i0 + k)).sum::<f64>() / n;
        let var = (q0..=q1)
            .map(|k| (self.env_at(i0 + k) - m).powi(2))
            .sum::<f64>()
            / n;
        let snr = (20.0 * (span.abs().max(1e-12) / var.sqrt().max(1e-12)).log10()).min(60.0) as f32;
        self.snr_db += 0.2 * (snr - self.snr_db);
        let avg = |a: usize, b: usize| u[a..=b].iter().sum::<f64>() / (b - a + 1) as f64;
        match self.st {
            Station::Dcf77 => {
                if u[0] > 0.5 {
                    SNONE
                } else if u[1] < 0.5 {
                    S1
                } else {
                    S0
                }
            }
            Station::Msf => {
                if u[0] > 0.5 {
                    SUNKNOWN
                } else if avg(3, 4) < 0.5 {
                    SMARK
                } else {
                    u8::from(u[1] < 0.5) | (u8::from(u[2] < 0.5) << 1)
                }
            }
            Station::Wwvb => {
                if u[0] > 0.5 {
                    SUNKNOWN
                } else if avg(5, 7) < 0.5 {
                    SMARK
                } else if avg(2, 4) < 0.5 {
                    S1
                } else {
                    S0
                }
            }
            Station::Bpc => {
                if u[0] > 0.5 {
                    SNONE
                } else if u[1] >= 0.5 {
                    0
                } else if u[2] >= 0.5 {
                    1
                } else if u[3] >= 0.5 {
                    2
                } else {
                    3
                }
            }
            Station::Wwv | Station::Hla => {
                let (m0, m1, o0, o1) = if self.st == Station::Hla {
                    (5, 6, 2, 3)
                } else {
                    (5, 7, 2, 4)
                };
                if u[0] < 0.5 {
                    SNONE
                } else if avg(m0, m1) >= 0.5 {
                    SMARK
                } else if avg(o0, o1) >= 0.5 {
                    S1
                } else {
                    S0
                }
            }
            Station::Jjy40 | Station::Jjy60 => {
                if u[0] < 0.5 {
                    SUNKNOWN
                } else if avg(2, 4) < 0.5 {
                    SMARK
                } else if avg(5, 7) < 0.5 {
                    S1
                } else {
                    S0
                }
            }
        }
    }

    fn hint(&self) -> i64 {
        if self.year_hint > 0 {
            return self.year_hint;
        }
        let t = crate::sonde::extra::now_unix() as i64;
        civil(t).y
    }

    fn read_second(&mut self, s: f64) {
        let sym = self.classify(s);
        self.syms.push_back(sym);
        if self.syms.len() > 120 {
            self.syms.pop_front();
        }
        self.sec_count += 1;
        let n = self.st.frame_len();
        if self.syms.len() < n {
            return;
        }
        let frame: Vec<u8> = self
            .syms
            .iter()
            .skip(self.syms.len() - n)
            .copied()
            .collect();
        let Some(f) = decode_minute(self.st, &frame, self.hint()) else {
            return;
        };
        self.anchor = Some((self.sec_count - n as i64, f.utc_minute));
        if f.utc_minute == self.last_utc {
            return;
        }
        self.last_utc = f.utc_minute;
        self.frames_ok += 1;
        let text = fields_text(&f, self.st);
        self.last_text = format!("{}: {text}", self.st.name());
        let line: String = frame.iter().map(|&s| sym_char(s, self.st)).collect();
        let (lat, lon) = self.st.site(false);
        let mut d = Decode::new(ID, self.last_text.clone())
            .field("Station", self.st.name())
            .field("Time", text)
            .field(
                "UTC",
                fmt_unix(
                    f.utc_minute
                        + if matches!(self.st, Station::Dcf77 | Station::Msf) {
                            60
                        } else {
                            0
                        },
                ),
            )
            .field("Day of year", f.doy)
            .field(
                "Weekday",
                [
                    "",
                    "Monday",
                    "Tuesday",
                    "Wednesday",
                    "Thursday",
                    "Friday",
                    "Saturday",
                    "Sunday",
                ][f.weekday.clamp(0, 7) as usize],
            );
        if f.dst >= 0 {
            d = d.field("Summer time", if f.dst == 1 { "yes" } else { "no" });
        }
        if f.dst_code >= 0 {
            d = d.field(
                "DST code",
                [
                    "standard time",
                    "DST ends today",
                    "DST begins today",
                    "DST in effect",
                ][f.dst_code.clamp(0, 3) as usize],
            );
        }
        if f.dst_announce {
            d = d.field("Summer time change", "announced for the next hour");
        }
        if f.leap_announce {
            d = d.field(
                "Leap second",
                if f.leap_sign < 0 {
                    "announced (negative)"
                } else {
                    "announced"
                },
            );
        }
        if let Some(du) = f.dut1 {
            d = d.field("DUT1", format!("{:+.1} s", f64::from(du) / 10.0));
        }
        if f.call_bit {
            d = d.field("Call bit", "set");
        }
        d = d
            .field("Symbols", line)
            .field("SNR", format!("{:.0} dB", self.snr_db))
            .at(lat, lon);
        self.pending.push(d);
    }
}

fn fmt_unix(t: i64) -> String {
    let c = civil(t);
    format!(
        "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
        c.y, c.mo, c.d, c.h, c.mi, c.s
    )
}

impl Receiver for TimeRx {
    fn mode(&self) -> onair_core::ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.sample(clean(x));
        }
        out.decodes.append(&mut self.pending);
    }

    fn status(&self) -> RxStatus {
        let text = if !self.locked {
            format!("{}: looking for the seconds", self.st.name())
        } else if let Some((c0, utc)) = self.anchor {
            let now = utc + (self.sec_count - c0);
            let tail: String = self
                .syms
                .iter()
                .skip(self.syms.len().saturating_sub(20))
                .map(|&s| sym_char(s, self.st))
                .collect();
            format!(
                "{} {} UTC  {tail}",
                self.st.name(),
                fmt_unix(now)[..19].replace('T', " ")
            )
        } else {
            let tail: String = self
                .syms
                .iter()
                .skip(self.syms.len().saturating_sub(20))
                .map(|&s| sym_char(s, self.st))
                .collect();
            format!(
                "{}: seconds locked, waiting for a whole minute  {tail}",
                self.st.name()
            )
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: self.locked.then_some(self.snr_db),
            text,
            decodes: self.frames_ok,
        }
    }

    fn reset(&mut self) {
        self.restart();
    }

    fn params(&self) -> Vec<Param> {
        let mut names = vec!["auto"];
        names.extend(Station::ALL.iter().map(|s| s.name()));
        vec![Param::choice(
            "station",
            "Station",
            self.req.map_or("auto", |s| s.name()),
            &names,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "station" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.req = if value == "auto" {
            None
        } else {
            Some(
                Station::from_name(value)
                    .ok_or_else(|| Error::Format(format!("unknown station {value}")))?,
            )
        };
        self.restart();
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        self.dial_hz = if f.is_finite() { f } else { 0.0 };
        if self.resolve() != self.st {
            self.restart();
        }
    }
}
