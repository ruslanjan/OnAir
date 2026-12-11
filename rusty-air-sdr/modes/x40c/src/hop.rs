// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frequency-hopper analyser (port of `core/src/x40/x40_hop.cpp`): a 256-point spectrum every 128 samples finds the
//! strongest narrow signal of each frame (13 dB over the median bin); a run of 3 or more frames at one frequency (within 1.6
//! bins, one missed frame allowed) is a dwell. From the last 400 dwells: the hop rate (one over the median start-to-start
//! time), the dwell and guard time, the channels (frequencies visited at least twice), their spacing and the span, once there
//! are 40 dwells on 3 channels. One hopper at a time; it does not follow the sequence.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("hop_analyser");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 256;
const STEP: usize = 128;
const MIN_FRAMES: u32 = 3;
const MAX_DWELLS: usize = 400;
const MIN_DWELLS: usize = 40;
const PRESENT_DB: f64 = 13.0;
const TOL_BINS: f64 = 1.6;

#[derive(Clone, Copy, Default)]
struct Dwell {
    t0: f64,
    dur: f64,
    hz: f64,
    db: f64,
}

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    rate: f64,
    dwell: f64,
    guard: f64,
    spacing: f64,
    span: f64,
    lo: f64,
    hi: f64,
    db: f64,
    channels: usize,
    grid: bool,
}

#[derive(Default)]
pub struct HopDec {
    bin_hz: f64,
    dt: f64,
    win: Vec<f32>,
    ring: Vec<C32>,
    pos: usize,
    since: usize,
    fr: u64,
    cur: Dwell,
    cur_n: u32,
    miss: u32,
    active: bool,
    dw: VecDeque<Dwell>,
    n_dwell_all: u64,
    have: bool,
    reported: bool,
    last_rate: f64,
    last_n: usize,
    res: Res,
    centre: f64,
}

impl HopDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 4, 1)
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = (0..FFT)
            .map(|i| self.ring[(self.pos + i) % FFT] * self.win[i])
            .collect();
        fftx(&mut a);
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let med = (median_f32(&p) as f64).max(1e-30);
        let mut kp = 0;
        for k in 1..FFT {
            if p[k] > p[kp] {
                kp = k;
            }
        }
        self.fr += 1;
        let t = self.fr as f64 * self.dt;
        let db = 10.0 * (p[kp] as f64 / med).max(1e-30).log10();
        let j = if kp < FFT / 2 {
            kp as i64
        } else {
            kp as i64 - FFT as i64
        };
        let present = db > PRESENT_DB && j.abs() > 1;
        let mut fq = 0.0;
        if present {
            let off = parabola(
                p[(kp + FFT - 1) % FFT] as f64,
                p[kp] as f64,
                p[(kp + 1) % FFT] as f64,
            );
            fq = (j as f64 + off) * self.bin_hz;
        }
        if present
            && self.active
            && (fq - self.cur.hz / self.cur_n.max(1) as f64).abs() <= TOL_BINS * self.bin_hz
        {
            self.cur.hz += fq;
            self.cur.db += db;
            self.cur.dur = t - self.cur.t0 + self.dt;
            self.cur_n += 1;
            self.miss = 0;
        } else if present {
            self.close_dwell(out);
            self.active = true;
            self.cur = Dwell {
                t0: t,
                hz: fq,
                db,
                dur: self.dt,
            };
            self.cur_n = 1;
            self.miss = 0;
        } else if self.active {
            self.miss += 1;
            if self.miss > 1 {
                self.close_dwell(out);
            }
        }
        self.have = true;
    }

    fn close_dwell(&mut self, out: &mut Sink) {
        if !self.active {
            return;
        }
        self.active = false;
        if self.cur_n < MIN_FRAMES {
            return;
        }
        let n = self.cur_n as f64;
        let d = Dwell {
            t0: self.cur.t0,
            hz: self.cur.hz / n,
            db: self.cur.db / n,
            dur: n * self.dt,
        };
        self.dw.push_back(d);
        self.n_dwell_all += 1;
        if self.dw.len() > MAX_DWELLS {
            self.dw.pop_front();
        }
        if self.n_dwell_all.is_multiple_of(20) {
            self.evaluate(out);
        }
        out.energy();
    }

    fn evaluate(&mut self, out: &mut Sink) {
        let mut r = Res::default();
        let n = self.dw.len();
        if n >= MIN_DWELLS {
            let (mut per, mut gap) = (Vec::new(), Vec::new());
            for i in 1..n {
                let d = self.dw[i].t0 - self.dw[i - 1].t0;
                if d > 0.0 && d < 0.5 {
                    per.push(d);
                    gap.push(d - self.dw[i - 1].dur);
                }
            }
            let dur: Vec<f64> = self.dw.iter().map(|d| d.dur).collect();
            let dbs: f64 = self.dw.iter().map(|d| d.db).sum();
            // channels: cluster the dwell frequencies
            let mut fq: Vec<f64> = self.dw.iter().map(|d| d.hz).collect();
            fq.sort_by(f64::total_cmp);
            let mut cl: Vec<(f64, usize)> = Vec::new();
            let (mut sum, mut c) = (fq[0], 1usize);
            for i in 1..fq.len() {
                if fq[i] - fq[i - 1] > 1.2 * self.bin_hz {
                    cl.push((sum / c as f64, c));
                    sum = 0.0;
                    c = 0;
                }
                sum += fq[i];
                c += 1;
            }
            cl.push((sum / c as f64, c));
            let ch: Vec<f64> = cl.iter().filter(|c| c.1 >= 2).map(|c| c.0).collect();
            if ch.len() >= 3 && per.len() >= 20 {
                let sp: Vec<f64> = ch.windows(2).map(|w| w[1] - w[0]).collect();
                r.ok = true;
                r.rate = 1.0 / median_f64(&per);
                r.dwell = median_f64(&dur);
                r.guard = median_f64(&gap).max(0.0);
                r.channels = ch.len();
                r.spacing = median_f64(&sp);
                r.lo = ch[0];
                r.hi = ch[ch.len() - 1];
                r.span = r.hi - r.lo + r.spacing;
                r.db = dbs / n as f64;
                let on_grid = ch
                    .iter()
                    .filter(|&&c| {
                        let q = (c - ch[0]) / r.spacing;
                        (q - q.round()).abs() < 0.15
                    })
                    .count();
                r.grid = on_grid as f64 >= (0.9 * ch.len() as f64).floor();
            }
        }
        self.res = r;
        if !r.ok {
            return;
        }
        out.good(r.db as f32, 0.0);
        let changed = !self.reported
            || (r.rate - self.last_rate).abs() > 0.05 * self.last_rate
            || r.channels != self.last_n;
        if changed {
            self.reported = true;
            self.last_rate = r.rate;
            self.last_n = r.channels;
            out.row_at(
                "Hopper",
                format!("{:.0} hops/s", r.rate),
                format!(
                    "{} channels {:.1} kHz apart over {:.0} kHz ({} to {}), dwell {:.2} ms, guard {:.2} ms",
                    r.channels,
                    r.spacing / 1000.0,
                    r.span / 1000.0,
                    self.f(r.lo),
                    self.f(r.hi),
                    r.dwell * 1000.0,
                    r.guard * 1000.0
                ),
                r.db as f32,
                0.5 * (r.lo + r.hi),
            );
        }
    }
}

impl Decoder for HopDec {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.bin_hz = fs / FFT as f64;
        self.dt = STEP as f64 / fs;
        self.win = hann(FFT);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.ring = vec![C32::default(); FFT];
        self.pos = 0;
        self.since = 0;
        self.fr = 0;
        self.cur = Dwell::default();
        self.cur_n = 0;
        self.miss = 0;
        self.active = false;
        self.dw.clear();
        self.n_dwell_all = 0;
        self.have = false;
        self.reported = false;
        self.last_rate = 0.0;
        self.last_n = 0;
        self.res = Res::default();
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.ring[self.pos] = v;
            self.pos = (self.pos + 1) % FFT;
            self.since += 1;
            if self.since >= STEP {
                self.since = 0;
                self.frame(out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "listening".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = format!(
                "{} dwells so far, not a hopper yet (needs {} dwells on at least 3 channels)",
                self.n_dwell_all, MIN_DWELLS
            );
            return;
        }
        t.headline = format!(
            "hopping {:.0} hops/s over {} channels, {:.1} kHz apart",
            r.rate,
            r.channels,
            r.spacing / 1000.0
        );
        t.fact(
            "hop rate",
            format!("{:.1} hops/s (one every {:.3} ms)", r.rate, 1000.0 / r.rate),
        );
        t.fact(
            "dwell",
            format!(
                "{:.3} ms (guard about {:.3} ms), frames of {:.0} us",
                r.dwell * 1000.0,
                r.guard * 1000.0,
                self.dt * 1e6
            ),
        );
        t.fact("channels", format!("{} visited at least twice", r.channels));
        t.fact(
            "channel spacing",
            format!(
                "{:.2} kHz (median of neighbours){}",
                r.spacing / 1000.0,
                if r.grid {
                    ", on a regular grid"
                } else {
                    ", not a regular grid"
                }
            ),
        );
        t.fact(
            "span",
            format!(
                "{:.1} kHz, from {} to {}",
                r.span / 1000.0,
                self.f(r.lo),
                self.f(r.hi)
            ),
        );
        t.fact("level", format!("{:.1} dB over the noise", r.db));
        t.fact(
            "dwells",
            format!(
                "{} seen in all, {} in the window",
                self.n_dwell_all,
                self.dw.len()
            ),
        );
        t.fact(
            "resolution",
            format!(
                "{:.2} kHz bins, {:.0} us frames",
                self.bin_hz / 1000.0,
                self.dt * 1e6
            ),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(HopDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A hopper: a carrier `snr` dB over the noise of a 256-point bin, on `channels` channels `spacing` Hz apart centred on
/// `centre` Hz, a pseudo-random channel every 1 / `rate` s, on for that time less `guard` s.
pub fn hop_gen(
    fs: f64,
    rate: f64,
    guard: f64,
    channels: usize,
    spacing: f64,
    centre: f64,
    snr: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut q = Rng::new(seed ^ 0x99);
    let amp = (10f64.powf(snr / 10.0) * 1.5 / FFT as f64).sqrt() as f32;
    let mut n = 0u64;
    let mut slot = u64::MAX;
    let mut f = 0.0;
    let mut ph = 0.0f64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let s = (t * rate) as u64;
            if s != slot {
                slot = s;
                let c = (q.next_u64() % channels as u64) as f64;
                f = centre + (c - (channels as f64 - 1.0) / 2.0) * spacing;
            }
            let mut v = r.cnoise(0.5f64.sqrt());
            if t * rate - (s as f64) < 1.0 - guard * rate {
                ph = wrap_pi(ph + std::f64::consts::TAU * f / fs);
                v += C32::new(amp * ph.cos() as f32, amp * ph.sin() as f32);
            }
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    hop_gen(RATE, 100.0, 0.001, 40, 25_000.0, 100_000.0, 20.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 1_000_000.0;

    #[test]
    fn rate_channels_spacing_dwell() {
        // 200 hops/s, 30 channels 12.5 kHz apart (3.2 bins of 3.9 kHz; none on the DC bins, which are not looked at), 0.5 ms
        // guard, 20 dB over the noise of a bin
        let mut rx = receiver_at(FS);
        rx.set_tuning(433.9e6, 0.0);
        let mut g = hop_gen(FS, 200.0, 0.0005, 30, 12_500.0, -50_000.0, 20.0, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 2.5) as usize, 8192);
        assert!(
            (fact_num(&o, "hop rate") - 200.0).abs() < 4.0,
            "{}",
            fact(&o, "hop rate")
        );
        assert_eq!(fact_num(&o, "channels"), 30.0, "{}", fact(&o, "channels"));
        assert!(
            (fact_num(&o, "channel spacing") - 12.5).abs() < 0.3,
            "{}",
            fact(&o, "channel spacing")
        );
        assert!(fact(&o, "channel spacing").contains("on a regular grid"));
        let dw = fact_num(&o, "dwell");
        assert!((dw - 4.5).abs() < 0.4, "{dw}");
        assert!(
            (fact_num(&o, "span") - 375.0).abs() < 5.0,
            "{}",
            fact(&o, "span")
        );
        // a row each time the rate or the number of channels seen changes: the channels fill up over the first second
        let ev = events(&o);
        assert!(!ev.is_empty() && ev.len() <= 12, "{ev:?}");
        assert!(
            ev[ev.len() - 1].contains("30 channels 12.5 kHz apart"),
            "{ev:?}"
        );
    }

    #[test]
    fn carrier_and_noise_are_not_hoppers() {
        let mut r = Rng::new(9);
        let mut ph = 0.0f64;
        let mut g = FnGen {
            id: ID,
            f: move || {
                ph = wrap_pi(ph + 0.3);
                r.cnoise(0.01) + C32::new(0.05 * ph.cos() as f32, 0.05 * ph.sin() as f32)
            },
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 2.0) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
        let mut r = Rng::new(10);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.01),
        };
        let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 2.0) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 250_000.0;
        let mut g = hop_gen(fs, 50.0, 0.002, 8, 8_000.0, 10_000.0, 20.0, 3);
        let x = gen_samples(g.as_mut(), (fs * 1.6) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
