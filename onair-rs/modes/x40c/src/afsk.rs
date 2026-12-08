// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! AFSK (TNC) tone tuner (port of `core/src/x40/x40_afsk.cpp`) for 1200 baud packet (Bell 202: mark 1200 Hz, space 2200 Hz)
//! on FM. The demodulated audio (24 ksps, in Hz) is searched for bursts of tone energy (1000 - 2500 Hz at 6 times the floor,
//! 21 ms frames); each burst of 0.1 s or more is analysed: the mark and space tones (from the periods between upward zero
//! crossings of the 800 - 2700 Hz audio: the 20th percentile near 1200 Hz and the 70th near 2200 Hz), the twist (space band
//! power over mark band power, dB), the peak deviation (99.5th percentile of the band-limited audio), length and gap.
//! It does not decode the packets.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("afsk_tuner");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 24_000.0;
const CUT: f64 = 8_000.0;
const FRAME: usize = 512;

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    mark: f64,
    space: f64,
    twist: f64,
    peak: f64,
    len: f64,
    gap: f64,
}

#[derive(Default)]
pub struct AfskDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    win: Vec<f32>,
    fr: Vec<f32>,
    prev_fr: Vec<f32>,
    burst: Vec<f32>,
    hist: VecDeque<f32>,
    prev: C32,
    skip: usize,
    have: bool,
    in_burst: bool,
    n_bursts: u32,
    on_cnt: u32,
    off_cnt: u32,
    t: f64,
    start_t: f64,
    last_end: f64,
    pk_min: f64,
    pk_max: f64,
    res: Res,
}

impl AfskDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn frame(&mut self, out: &mut Sink) {
        self.have = true;
        self.t += FRAME as f64 / self.rate;
        let mean = self.fr.iter().map(|&v| v as f64).sum::<f64>() / FRAME as f64;
        let mut a: Vec<C32> = (0..FRAME)
            .map(|i| {
                C32::new(
                    ((self.fr[i] as f64 - mean) * self.win[i] as f64) as f32,
                    0.0,
                )
            })
            .collect();
        fftx(&mut a);
        let k0 = (1000.0 / self.bin_hz) as usize;
        let k1 = ((2500.0 / self.bin_hz) as usize).min(FRAME / 2);
        let pb: f64 = a[k0..=k1].iter().map(|v| v.norm_sqr() as f64).sum();
        self.hist.push_back(pb as f32);
        if self.hist.len() > (5.0 * self.rate / FRAME as f64) as usize {
            self.hist.pop_front();
        }
        let mut s: Vec<f32> = self.hist.iter().copied().collect();
        let k = s.len() / 5;
        let floor_p = (rank_f32(&mut s, k) as f64).max(1e-12);
        let on = pb > 6.0 * floor_p;
        let off = pb < 3.0 * floor_p;
        if !self.in_burst {
            if on {
                self.on_cnt += 1;
                if self.on_cnt >= 2 {
                    self.in_burst = true;
                    self.burst.clear();
                    self.burst.extend_from_slice(&self.prev_fr);
                    self.start_t = self.t - 2.0 * FRAME as f64 / self.rate;
                    self.off_cnt = 0;
                }
            } else {
                self.on_cnt = 0;
            }
        }
        if self.in_burst {
            self.burst.extend(self.fr.iter().map(|&v| v - mean as f32));
            if off {
                self.off_cnt += 1;
                if self.off_cnt >= 3 {
                    self.end_burst(out);
                }
            } else {
                self.off_cnt = 0;
            }
            if self.burst.len() > (6.0 * self.rate) as usize {
                self.end_burst(out);
            }
        }
        self.prev_fr.clear();
        self.prev_fr
            .extend(self.fr.iter().map(|&v| v - mean as f32));
        if !self.in_burst && off {
            out.energy();
        }
    }

    fn end_burst(&mut self, out: &mut Sink) {
        self.in_burst = false;
        self.on_cnt = 0;
        self.off_cnt = 0;
        let len = self.burst.len() as f64 / self.rate - 3.0 * FRAME as f64 / self.rate;
        if len < 0.1 {
            self.burst.clear();
            return;
        }
        self.n_bursts += 1;
        let mut n = 1usize;
        while n * 2 <= self.burst.len() {
            n *= 2;
        }
        n = n.min(1 << 15);
        let bh = self.rate / n as f64;
        let w = hann(n);
        let mut a: Vec<C32> = (0..n)
            .map(|i| C32::new(self.burst[i] * w[i], 0.0))
            .collect();
        fftx(&mut a);
        let ps: Vec<f64> = (0..=n / 2).map(|k| a[k].norm_sqr() as f64).collect();
        let hw = ((60.0 / bh) as usize).max(1);
        let band = |f0: f64, f1: f64| -> (f64, f64) {
            let (k0, k1) = ((f0 / bh) as usize, ((f1 / bh) as usize).min(n / 2));
            let s: f64 = ps[k0..=k1].iter().sum();
            let mut best = -1.0;
            let mut kb = k0;
            let step = (hw / 8).max(1);
            for k in k0 + hw..=k1.saturating_sub(hw) {
                let mut v = 0.0;
                let mut d = 0;
                while d <= 2 * hw {
                    v += ps[k + d - hw];
                    d += step;
                }
                if v > best {
                    best = v;
                    kb = k;
                }
            }
            (s, kb as f64 * bh)
        };
        let (em, mut cm) = band(900.0, 1600.0);
        let (es, mut cs) = band(1800.0, 2600.0);
        // the burst's audio limited to 800 - 2700 Hz
        let mut raw: Vec<C32> = (0..n).map(|i| C32::new(self.burst[i], 0.0)).collect();
        fftx(&mut raw);
        for (k, v) in raw.iter_mut().enumerate() {
            let f = (if k < n / 2 {
                k as f64
            } else {
                k as f64 - n as f64
            } * bh)
                .abs();
            *v = if !(800.0..=2700.0).contains(&f) {
                C32::default()
            } else {
                v.conj()
            };
        }
        fftx(&mut raw);
        let lim: Vec<f64> = raw.iter().map(|v| v.re as f64 / n as f64).collect();
        let mut ab: Vec<f64> = lim.iter().map(|v| v.abs()).collect();
        let peak = rank_f64(&mut ab, (0.995 * n as f64) as usize);
        // the tone frequencies from the periods between upward zero crossings
        let mut zc = Vec::new();
        for i in 1..n {
            let (v0, v1) = (lim[i - 1], lim[i]);
            if v0 < 0.0 && v1 >= 0.0 {
                zc.push((i - 1) as f64 + (-v0) / (v1 - v0));
            }
        }
        let (mut fm, mut fsp) = (Vec::new(), Vec::new());
        for i in 1..zc.len() {
            let f = self.rate / (zc[i] - zc[i - 1]);
            if f > 950.0 && f < 1550.0 {
                fm.push(f);
            } else if f > 1850.0 && f < 2550.0 {
                fsp.push(f);
            }
        }
        if fm.len() >= 8 {
            let k = (0.2 * fm.len() as f64) as usize;
            cm = rank_f64(&mut fm, k);
        }
        if fsp.len() >= 8 {
            let k = (0.7 * fsp.len() as f64) as usize;
            cs = rank_f64(&mut fsp, k);
        }
        let r = Res {
            ok: em > 0.0 && es > 0.0,
            mark: cm,
            space: cs,
            twist: 10.0 * (es / em.max(1e-30)).max(1e-30).log10(),
            peak,
            len,
            gap: if self.last_end >= 0.0 {
                self.start_t - self.last_end
            } else {
                0.0
            },
        };
        self.last_end = self.t - 3.0 * FRAME as f64 / self.rate;
        self.pk_min = self.pk_min.min(r.peak);
        self.pk_max = self.pk_max.max(r.peak);
        self.res = r;
        self.burst.clear();
        out.good((r.peak / 100.0) as f32, 0.0);
        out.row(
            "Burst",
            format!("{:.2} kHz", r.peak / 1000.0),
            format!(
                "{:.2} s: mark {:.0} Hz, space {:.0} Hz, twist {:+.1} dB, peak deviation {:.2} kHz{}",
                len,
                r.mark,
                r.space,
                r.twist,
                r.peak / 1000.0,
                if r.gap > 0.0 {
                    format!(", {:.1} s after the last", r.gap)
                } else {
                    String::new()
                }
            ),
            (r.peak / 100.0) as f32,
        );
    }
}

impl Decoder for AfskDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / FRAME as f64;
        if self.rate < 6000.0 {
            return false;
        }
        self.win = hann(FRAME);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.fr.clear();
        self.prev_fr.clear();
        self.prev = C32::new(1.0, 0.0);
        self.skip = (0.2 * self.rate) as usize;
        self.have = false;
        self.hist.clear();
        self.in_burst = false;
        self.burst.clear();
        self.n_bursts = 0;
        self.t = 0.0;
        self.last_end = -1.0;
        self.pk_min = 1e9;
        self.pk_max = 0.0;
        self.res = Res::default();
        self.on_cnt = 0;
        self.off_cnt = 0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let f = fm_hz(a, self.prev, self.rate);
            self.prev = a;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.fr.push(f as f32);
            if self.fr.len() >= FRAME {
                self.frame(out);
                self.fr.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = if self.n_bursts > 0 {
                format!(
                    "{} bursts so far, none of 0.1 s or more analysed",
                    self.n_bursts
                )
            } else {
                "no AFSK burst yet".into()
            };
            return;
        }
        t.headline = format!(
            "last burst: mark {:.0} Hz, space {:.0} Hz, twist {:+.1} dB, peak deviation {:.2} kHz, {:.2} s",
            r.mark,
            r.space,
            r.twist,
            r.peak / 1000.0,
            r.len
        );
        t.fact(
            "mark tone",
            format!("{:.1} Hz ({:+.1} Hz from 1200)", r.mark, r.mark - 1200.0),
        );
        t.fact(
            "space tone",
            format!("{:.1} Hz ({:+.1} Hz from 2200)", r.space, r.space - 2200.0),
        );
        t.fact("twist (space over mark)", format!("{:+.1} dB", r.twist));
        t.fact(
            "peak deviation of the burst",
            format!("{:.2} kHz", r.peak / 1000.0),
        );
        t.fact(
            "deviation seen so far",
            format!(
                "{:.2} to {:.2} kHz over {} bursts",
                self.pk_min / 1000.0,
                self.pk_max / 1000.0,
                self.n_bursts
            ),
        );
        t.fact(
            "last burst",
            format!("{:.2} s long, {:.1} s after the one before", r.len, r.gap),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(AfskDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// FM carrier with AFSK bursts: random bits at 1200 Bd, mark `mark` Hz and space `space` Hz (phase continuous), the mark at
/// `dev` Hz peak deviation and the space `twist` dB over it; a burst of `len` s every `period` s, plain carrier between;
/// noise for `cnr` dB in fs.
pub struct AfskSig {
    pub fs: f64,
    pub mark: f64,
    pub space: f64,
    pub dev: f64,
    pub twist: f64,
    pub len: f64,
    pub period: f64,
    pub cnr: f64,
}

impl AfskSig {
    pub fn make(self, seed: u64) -> Box<dyn Generator> {
        let mut m = FmMod::default();
        let mut n = 0u64;
        let mut r = Rng::new(seed);
        let mut bits = Rng::new(seed ^ 0x55);
        let sigma = (0.5 * 10f64.powf(-self.cnr / 10.0)).sqrt();
        let sp = 10f64.powf(self.twist / 20.0);
        let mut ph = 0.0f64;
        let mut bit = 1u8;
        let spb = self.fs / 1200.0;
        let mut next_bit = 0.0f64;
        Box::new(FnGen {
            id: ID,
            f: move || {
                let t = n as f64 / self.fs;
                let tb = t % self.period;
                let audio = if tb < self.len {
                    if n as f64 >= next_bit {
                        bit = bits.bit();
                        next_bit += spb;
                    }
                    let (f, a) = if bit == 1 {
                        (self.mark, 1.0)
                    } else {
                        (self.space, sp)
                    };
                    ph += 2.0 * PI * f / self.fs;
                    if ph > PI {
                        ph -= 2.0 * PI;
                    }
                    a * ph.sin()
                } else {
                    next_bit = n as f64 + 1.0;
                    0.0
                };
                n += 1;
                m.step(self.dev * audio, self.fs) + r.cnoise(sigma)
            },
        })
    }
}

pub fn generator() -> Box<dyn Generator> {
    AfskSig {
        fs: RATE,
        mark: 1200.0,
        space: 2200.0,
        dev: 3000.0,
        twist: -3.0,
        len: 0.6,
        period: 2.0,
        cnr: 30.0,
    }
    .make(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn last_fields(o: &onair_core::RxOutput) -> (f64, f64, f64, f64) {
        (
            fact_num(o, "mark tone"),
            fact_num(o, "space tone"),
            fact_num(o, "twist (space over mark)"),
            fact_num(o, "peak deviation of the burst"),
        )
    }

    #[test]
    fn bursts_tones_twist_deviation() {
        for (mark, space, twist, dev) in [
            (1200.0, 2200.0, -3.0, 3000.0),
            (1180.0, 2230.0, 2.0, 2000.0),
        ] {
            let mut g = AfskSig {
                fs: RATE,
                mark,
                space,
                dev,
                twist,
                len: 0.8,
                period: 2.0,
                cnr: 30.0,
            }
            .make(3);
            let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 9.0) as usize, 4096);
            let ev = events(&o);
            assert!(ev.len() >= 3 && ev.len() <= 5, "{ev:?}");
            let (m, s, tw, pk) = last_fields(&o);
            assert!((m - mark).abs() < 25.0, "mark {m}");
            assert!((s - space).abs() < 40.0, "space {s}");
            assert!((tw - twist).abs() < 1.5, "twist {tw}");
            // the peak of the louder tone, about dev * max(1, 10^(twist/20))
            let want = dev * 10f64.powf(twist.max(0.0) / 20.0) / 1000.0;
            assert!((pk - want).abs() < 0.2 * want, "peak {pk} want {want}");
            assert!(fact(&o, "last burst").contains("s after the one before"));
        }
    }

    #[test]
    fn carrier_only_no_burst() {
        let mut g = AfskSig {
            fs: RATE,
            mark: 1200.0,
            space: 2200.0,
            dev: 3000.0,
            twist: 0.0,
            len: 0.0,
            period: 2.0,
            cnr: 25.0,
        }
        .make(4);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 8.0) as usize, 4096);
        assert!(o.text.is_empty(), "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = AfskSig {
            fs: RATE,
            mark: 1200.0,
            space: 2200.0,
            dev: 3000.0,
            twist: 0.0,
            len: 0.5,
            period: 1.5,
            cnr: 20.0,
        }
        .make(5);
        let x = gen_samples(g.as_mut(), (RATE * 5.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.text.is_empty());
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
