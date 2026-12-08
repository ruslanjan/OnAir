// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Burst finder (port of `core/src/x40/x40_burst.cpp`) for a wide capture: a 256-point spectrum every 128 samples; bins
//! 14 dB over the frame's median are hot, hot bins within two bins form a group, groups are followed from frame to frame (up
//! to 16 at once) and one that lasts 2 frames or more is a burst: frequency, length, bandwidth (12 dB under its peak; the
//! median of its frames) and level. Bursts at one frequency (within 1.5 bins) whose start-to-start times agree within 5 %
//! (four or more) are reported as repeating. Anything longer than 3 s is a carrier and is let go.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("burst_finder");
pub const RATE: f64 = 2_000_000.0;

const FFT: usize = 256;
const STEP: usize = 128;
const MAX_ACTIVE: usize = 16;
const MAX_HIST: usize = 600;
const HOT_DB: f64 = 14.0;

#[derive(Clone, Default)]
struct Act {
    lo: f64,
    hi: f64,
    start: u64,
    n: u32,
    db_sum: f64,
    miss: u32,
    cs: Vec<f32>,
    ws: Vec<f32>,
}

#[derive(Clone, Copy, Default)]
struct Rep {
    hz: f64,
    period: f64,
    spread: f64,
    n: usize,
    logged: bool,
}

#[derive(Default)]
pub struct BurstDec {
    bin_hz: f64,
    dt: f64,
    win: Vec<f32>,
    ring: Vec<C32>,
    pos: usize,
    since: usize,
    fr: u64,
    act: Vec<Act>,
    hist: VecDeque<(f64, f64)>,
    n_all: u64,
    have: bool,
    repeats: Vec<Rep>,
    last_eval: u64,
    centre: f64,
}

impl BurstDec {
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
        self.fr += 1;
        let fr = self.fr;
        self.have = true;
        let thr = med * 10f64.powf(HOT_DB / 10.0);
        let bh = self.bin_hz;
        // groups of hot bins in frequency order: (lo, hi, peak, width at 12 dB under the peak)
        let mut gs: Vec<(i64, i64, f64, usize)> = Vec::new();
        let half = (FFT / 2) as i64;
        let at = |jj: i64| p[((jj + FFT as i64) % FFT as i64) as usize] as f64;
        // (the C++ split a wide noise-like burst wherever three bins in a row dipped under the 14 dB line, and reported the
        // pieces as bursts of their own: a gap is bridged here too when every bin of it is still 6 dB over the median)
        let warm = med * 10f64.powf(0.6);
        for jj in -half..half {
            if jj.abs() <= 1 || at(jj) < thr {
                continue;
            }
            match gs.last_mut() {
                Some(g) if jj - g.1 <= 2 || (g.1 + 1..jj).all(|q| q.abs() > 1 && at(q) >= warm) => {
                    g.1 = jj;
                    g.2 = g.2.max(at(jj));
                }
                _ => gs.push((jj, jj, at(jj), 0)),
            }
        }
        for g in gs.iter_mut() {
            g.3 = (g.0..=g.1).filter(|&jj| at(jj) >= 0.063 * g.2).count();
        }
        let mut used = vec![false; gs.len()];
        for b in self.act.iter_mut() {
            // every group inside the burst's extent is part of it
            let (mut lo, mut hi, mut pk, mut w, mut hit) =
                (i64::MAX, i64::MIN, 0.0f64, 0usize, false);
            for (gi, g) in gs.iter().enumerate() {
                if used[gi] {
                    continue;
                }
                let c = 0.5 * (g.0 + g.1) as f64 * bh;
                if c >= b.lo - 2.0 * bh && c <= b.hi + 2.0 * bh {
                    used[gi] = true;
                    hit = true;
                    lo = lo.min(g.0);
                    hi = hi.max(g.1);
                    pk = pk.max(g.2);
                    w += g.3;
                }
            }
            if hit {
                b.n += 1;
                b.miss = 0;
                b.lo = b.lo.min(lo as f64 * bh);
                b.hi = b.hi.max(hi as f64 * bh);
                if b.cs.len() < 50_000 {
                    b.cs.push((0.5 * (lo + hi) as f64 * bh) as f32);
                    b.ws.push((w as f64 * bh) as f32);
                }
                b.db_sum += 10.0 * (pk / med).log10();
            } else {
                b.miss += 1;
            }
        }
        for (gi, g) in gs.iter().enumerate() {
            if !used[gi] && self.act.len() < MAX_ACTIVE {
                let c = 0.5 * (g.0 + g.1) as f64 * bh;
                self.act.push(Act {
                    lo: g.0 as f64 * bh,
                    hi: g.1 as f64 * bh,
                    start: fr,
                    n: 1,
                    db_sum: 10.0 * (g.2 / med).log10(),
                    miss: 0,
                    cs: vec![c as f32],
                    ws: vec![(g.3 as f64 * bh) as f32],
                });
            }
        }
        let mut i = 0;
        while i < self.act.len() {
            if self.act[i].miss > 2 {
                let a = self.act.remove(i);
                self.finish(&a, out);
            } else if (fr - self.act[i].start) as f64 * self.dt > 3.0 {
                // a burst that goes on for 3 s is a carrier: let it go
                self.act.remove(i);
            } else {
                i += 1;
            }
        }
        if self.hist.len() >= 4 && self.fr - self.last_eval > (0.5 / self.dt) as u64 {
            self.last_eval = self.fr;
            self.evaluate(out);
        }
    }

    fn finish(&mut self, a: &Act, out: &mut Sink) {
        if a.n < 2 {
            return;
        }
        // the edges of a burst splatter: the middle frames say what it is
        let centre = median_f32(&a.cs) as f64;
        let w = median_f32(&a.ws) as f64;
        let dur = self.dt.max((a.n as f64 - 0.5) * self.dt);
        let t0 = a.start as f64 * self.dt;
        let db = a.db_sum / a.n as f64;
        self.n_all += 1;
        self.hist.push_back((t0, centre));
        if self.hist.len() > MAX_HIST {
            self.hist.pop_front();
        }
        out.good(db as f32, 0.0);
        out.row_at(
            "Burst",
            self.f(centre),
            format!(
                "at {:.3} s, length {:.2} ms, {} ({:.1} kHz wide), {:.0} dB over the noise",
                t0,
                dur * 1000.0,
                if w <= 3.5 * self.bin_hz {
                    "narrow"
                } else {
                    "wide"
                },
                w.max(self.bin_hz) / 1000.0,
                db
            ),
            db as f32,
            centre,
        );
    }

    fn evaluate(&mut self, out: &mut Sink) {
        let mut reps = Vec::new();
        let mut used = vec![false; self.hist.len()];
        for i in 0..self.hist.len() {
            if used[i] {
                continue;
            }
            used[i] = true;
            let mut ts = vec![self.hist[i].0];
            for j in i + 1..self.hist.len() {
                if !used[j] && (self.hist[j].1 - self.hist[i].1).abs() < 1.5 * self.bin_hz {
                    ts.push(self.hist[j].0);
                    used[j] = true;
                }
            }
            if ts.len() < 4 {
                continue;
            }
            ts.sort_by(f64::total_cmp);
            let iv: Vec<f64> = ts.windows(2).map(|w| w[1] - w[0]).collect();
            let m = median_f64(&iv);
            let good: Vec<f64> = iv
                .iter()
                .copied()
                .filter(|v| (v - m).abs() < 0.05 * m)
                .collect();
            if m > 0.002 && good.len() as f64 >= (0.7 * iv.len() as f64).floor() && good.len() >= 3
            {
                let sd: f64 = good.iter().map(|v| (v - m).powi(2)).sum();
                reps.push(Rep {
                    hz: self.hist[i].1,
                    period: m,
                    n: ts.len(),
                    spread: (sd / good.len() as f64).sqrt() / m,
                    logged: false,
                });
            }
        }
        for r in reps.iter_mut() {
            if let Some(o) = self
                .repeats
                .iter()
                .find(|o| (o.hz - r.hz).abs() < 1.5 * self.bin_hz)
            {
                r.logged = o.logged;
            }
            if !r.logged {
                r.logged = true;
                out.row_at(
                    "Repeating",
                    self.f(r.hz),
                    format!(
                        "every {:.3} s ({} bursts, spread {:.1} %)",
                        r.period,
                        r.n,
                        r.spread * 100.0
                    ),
                    0.0,
                    r.hz,
                );
            }
        }
        self.repeats = reps;
    }
}

impl Decoder for BurstDec {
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
        self.act.clear();
        self.hist.clear();
        self.n_all = 0;
        self.have = false;
        self.repeats.clear();
        self.last_eval = 0;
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
        let el = self.fr as f64 * self.dt;
        t.headline = format!(
            "{} bursts in {:.0} s{}",
            self.n_all,
            el,
            if self.repeats.is_empty() {
                String::new()
            } else {
                format!(", {} repeating source(s)", self.repeats.len())
            }
        );
        t.fact(
            "bursts",
            format!(
                "{} in {:.0} s ({:.2} per second)",
                self.n_all,
                el,
                if el > 0.0 {
                    self.n_all as f64 / el
                } else {
                    0.0
                }
            ),
        );
        for (i, r) in self.repeats.iter().take(6).enumerate() {
            t.fact(
                &format!("repeating {}", i + 1),
                format!(
                    "{} every {:.3} s ({} bursts, spread {:.1} %)",
                    self.f(r.hz),
                    r.period,
                    r.n,
                    r.spread * 100.0
                ),
            );
        }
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
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(BurstDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// One repeating source of bursts: at `offset` Hz, `bw` Hz wide (a carrier when 0), `len` s long, every `period` s
/// (with a random jitter of `jitter` times the period) from `start` s, `snr` dB over the noise of a 256-point bin.
#[derive(Clone, Copy)]
pub struct Src {
    pub offset: f64,
    pub bw: f64,
    pub len: f64,
    pub period: f64,
    pub jitter: f64,
    pub start: f64,
    pub snr: f64,
}

pub fn burst_gen(fs: f64, srcs: &[Src], seed: u64) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let mut q = Rng::new(seed ^ 0x31);
    struct S {
        s: Src,
        band: Option<BandNoise>,
        amp: f32,
        ph: f64,
        next: f64,
        end: f64,
    }
    let mut v: Vec<S> = srcs
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let bin_p = 1.5 / FFT as f64;
            let p = 10f64.powf(s.snr / 10.0) * bin_p;
            S {
                s: *s,
                // a wide burst: its power per bin is snr over the noise
                band: (s.bw > 0.0).then(|| {
                    BandNoise::new(
                        fs,
                        s.bw,
                        s.offset,
                        p * s.bw / (fs / FFT as f64),
                        seed + 10 + i as u64,
                    )
                }),
                amp: p.sqrt() as f32,
                ph: 0.0,
                next: s.start,
                end: -1.0,
            }
        })
        .collect();
    let mut n = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let mut out = r.cnoise(0.5f64.sqrt());
            for x in v.iter_mut() {
                if t >= x.next {
                    x.end = x.next + x.s.len;
                    x.next += x.s.period * (1.0 + x.s.jitter * (2.0 * q.uniform() - 1.0));
                }
                let on = t < x.end;
                if let Some(b) = x.band.as_mut() {
                    let s = b.sample();
                    if on {
                        out += s;
                    }
                } else if on {
                    x.ph = wrap_pi(x.ph + std::f64::consts::TAU * x.s.offset / fs);
                    out += C32::new(x.amp * x.ph.cos() as f32, x.amp * x.ph.sin() as f32);
                }
            }
            out * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    burst_gen(
        RATE,
        &[
            Src {
                offset: 300_000.0,
                bw: 0.0,
                len: 0.004,
                period: 0.5,
                jitter: 0.0,
                start: 0.1,
                snr: 25.0,
            },
            Src {
                offset: -400_000.0,
                bw: 80_000.0,
                len: 0.002,
                period: 0.31,
                jitter: 0.5,
                start: 0.05,
                snr: 25.0,
            },
        ],
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 1_000_000.0;

    #[test]
    fn bursts_and_a_repeating_sensor() {
        let mut rx = receiver_at(FS);
        rx.set_tuning(433.92e6, 0.0);
        let srcs = [
            // a key fob: 5 ms narrow bursts every 0.25 s at +100 kHz
            Src {
                offset: 101_562.5,
                bw: 0.0,
                len: 0.005,
                period: 0.25,
                jitter: 0.0,
                start: 0.1,
                snr: 25.0,
            },
            // a wide data burst at random times, 60 kHz wide, 2 ms long
            Src {
                offset: -250_000.0,
                bw: 60_000.0,
                len: 0.002,
                period: 0.3,
                jitter: 0.6,
                start: 0.13,
                snr: 22.0,
            },
        ];
        let mut g = burst_gen(FS, &srcs, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 2.6) as usize, 8192);
        let ev = events(&o);
        let fob: Vec<&String> = ev
            .iter()
            .filter(|e| e.starts_with("Burst 434.02"))
            .collect();
        let wide: Vec<&String> = ev
            .iter()
            .filter(|e| e.starts_with("Burst 433.67"))
            .collect();
        let rep: Vec<&String> = ev.iter().filter(|e| e.starts_with("Repeating")).collect();
        assert_eq!(fob.len(), 10, "{ev:?}");
        assert!(fob.iter().all(|e| e.contains("narrow") && e.contains("length 4.") || e.contains("length 5.")), "{fob:?}");
        assert!(
            wide.len() >= 7 && wide.iter().all(|e| e.contains("wide")),
            "{ev:?}"
        );
        assert_eq!(rep.len(), 1, "{ev:?}");
        assert!(
            rep[0].starts_with("Repeating 434.02") && rep[0].contains("every 0.250 s"),
            "{rep:?}"
        );
        assert_eq!(fob.len() + wide.len() + rep.len(), ev.len(), "{ev:?}");
    }

    #[test]
    fn carrier_and_noise_are_not_bursts() {
        let mut g = burst_gen(
            FS,
            &[Src {
                offset: 50_000.0,
                bw: 0.0,
                len: 100.0,
                period: 1000.0,
                jitter: 0.0,
                start: 0.0,
                snr: 30.0,
            }],
            2,
        );
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 4.0) as usize,
            8192,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        let mut g = burst_gen(FS, &[], 3);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 2.0) as usize,
            8192,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 250_000.0;
        let mut g = burst_gen(
            fs,
            &[Src {
                offset: 31_250.0,
                bw: 0.0,
                len: 0.01,
                period: 0.2,
                jitter: 0.0,
                start: 0.05,
                snr: 25.0,
            }],
            4,
        );
        let x = gen_samples(g.as_mut(), (fs * 1.6) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert!(a.text.len() >= 8);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
