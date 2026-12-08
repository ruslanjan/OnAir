// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FSK parameter analyser (port of `core/src/x40/x40_fskan.cpp`) for an unknown FSK or GFSK signal: every 2 s of the
//! FM-demodulated signal (about 125 ksps, in Hz) the symbol rate (the line of the squared demodulated signal), the timing
//! (the phase with the largest mean |y| after a T / 4 smoothing), the symbol values clustered into 2 or 4 levels (4 when
//! that leaves under a quarter of the 2-level residual), the shift, the modulation index, the centre, the level spacing and
//! the eye signal to noise. Each of up to three line candidates is tried and the best eye kept. It does not decode.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fsk_analyser");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 100_000.0;
const CUT: f64 = 45_000.0;
const BLOCK_SEC: f64 = 2.0;
const MIN_BAUD: f64 = 100.0;

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    levels: usize,
    baud: f64,
    shift: f64,
    outer: f64,
    h: f64,
    centre: f64,
    snr: f64,
    ratio: f64,
    lv: Vec<f64>,
}

/// k-means in one dimension: the centres sorted and the residual sum of squares.
fn kmeans(s: &[f32], k: usize) -> (Vec<f64>, f64) {
    let mut t = s.to_vec();
    t.sort_by(f32::total_cmp);
    let mut c: Vec<f64> = (0..k)
        .map(|i| t[((i as f64 + 0.5) / k as f64 * (t.len() - 1) as f64) as usize] as f64)
        .collect();
    let mut res = 0.0;
    for _ in 0..30 {
        let mut sum = vec![0.0; k];
        let mut cnt = vec![0usize; k];
        res = 0.0;
        for &v in s {
            let v = v as f64;
            let (mut b, mut bd) = (0, f64::MAX);
            for (i, &ci) in c.iter().enumerate() {
                let d = (v - ci).abs();
                if d < bd {
                    bd = d;
                    b = i;
                }
            }
            sum[b] += v;
            cnt[b] += 1;
            res += bd * bd;
        }
        for i in 0..k {
            if cnt[i] > 0 {
                c[i] = sum[i] / cnt[i] as f64;
            }
        }
    }
    c.sort_by(f64::total_cmp);
    (c, res)
}

#[derive(Default)]
pub struct FskDec {
    dec: Decimator,
    rate: f64,
    block_n: usize,
    nf: usize,
    y: Vec<f32>,
    prev: C32,
    skip: usize,
    have: bool,
    t: f64,
    last_row: f64,
    last_levels: usize,
    last_baud: f64,
    res: Res,
}

impl FskDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        let y = &self.y;
        let n = y.len();
        let mean = y.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
        // 1. the symbol rate: the line of the squared demodulated signal
        let sq: Vec<f64> = y.iter().map(|&v| (v as f64 - mean).powi(2)).collect();
        let ms = sq.iter().sum::<f64>() / n as f64;
        if ms < 1.0 {
            self.res = Res::default();
            out.bad();
            return;
        }
        let mut d = vec![C32::default(); self.nf];
        for i in 0..n {
            let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos();
            d[i] = C32::new(((sq[i] - ms) * w) as f32, 0.0);
        }
        fftx(&mut d);
        let e: Vec<f32> = d[..self.nf / 2].iter().map(|v| v.norm_sqr()).collect();
        let bh = self.rate / self.nf as f64;
        let k_lo = ((MIN_BAUD / bh) as usize).max(3);
        let k_hi = ((self.rate / 5.0 / bh) as usize).min(e.len() - 2);
        if k_hi <= k_lo + 1 {
            return;
        }
        // a line is judged against the local background (the median of its 64-bin block and the two beside it): the
        // C++ took the strongest bins of the band, which for 4-FSK are the main lobe of the data spectrum, not the line
        const B: usize = 64;
        let nb = (k_hi - k_lo).div_ceil(B);
        let bmed: Vec<f32> = (0..nb)
            .map(|b| median_f32(&e[k_lo + b * B..(k_lo + (b + 1) * B).min(k_hi)]).max(1e-30))
            .collect();
        let bg = |k: usize| {
            let b = (k - k_lo) / B;
            let mut v = [
                bmed[b.saturating_sub(1)],
                bmed[b],
                bmed[(b + 1).min(nb - 1)],
            ];
            v.sort_by(f32::total_cmp);
            v[1]
        };
        let mut cand: Vec<usize> = Vec::new();
        for _ in 0..3 {
            let mut kb: Option<(usize, f32)> = None;
            for k in k_lo..k_hi {
                if cand.iter().any(|&c| (k as i64 - c as i64).abs() < 20) {
                    continue;
                }
                let q = e[k] / bg(k);
                if kb.is_none_or(|b| q > b.1) {
                    kb = Some((k, q));
                }
            }
            match kb {
                Some((b, q)) if q >= 8.0 => cand.push(b),
                _ => break,
            }
        }
        // the strongest line is usually the baud and the others its sub-harmonics: try each, keep the best eye
        let mut best = Res {
            snr: -1e9,
            ..Res::default()
        };
        for &kc in &cand {
            let baud =
                (kc as f64 + parabola(e[kc - 1] as f64, e[kc] as f64, e[kc + 1] as f64)) * bh;
            let tt = self.rate / baud;
            if tt < 6.0 {
                continue;
            }
            // smooth y over T / 4, then the timing phase with the largest mean |y|
            let w = ((tt / 4.0) as usize).max(1);
            let mut sm = vec![0f32; n];
            let mut acc = 0.0;
            for i in 0..n {
                acc += y[i] as f64 - mean;
                if i >= w {
                    acc -= y[i - w] as f64 - mean;
                }
                sm[i] = (acc / (i + 1).min(w) as f64) as f32;
            }
            let interp = |p: f64| {
                let i = p as usize;
                let u = p - i as f64;
                sm[i] as f64 * (1.0 - u) + sm[i + 1] as f64 * u
            };
            let (mut best_e, mut tau) = (-1.0, 0.0);
            for s in 0..16 {
                let t0 = tt + tt * s as f64 / 16.0;
                let (mut en, mut c) = (0.0, 0);
                let mut p = t0;
                while p < n as f64 - 2.0 && c < 600 {
                    en += interp(p).powi(2);
                    c += 1;
                    p += tt;
                }
                if c > 0 && en / c as f64 > best_e {
                    best_e = en / c as f64;
                    tau = t0;
                }
            }
            let mut syms = Vec::new();
            let mut p = tau;
            while p < n as f64 - 2.0 {
                syms.push(interp(p) as f32);
                p += tt;
            }
            if syms.len() < 200 {
                continue;
            }
            let (c2, r2) = kmeans(&syms, 2);
            let (c4, r4) = kmeans(&syms, 4);
            let ns = syms.len() as f64;
            let four = r4 < 0.25 * r2 && c4[1] > c4[0] && c4[2] > c4[1] && c4[3] > c4[2];
            let mut q = Res {
                baud,
                ..Res::default()
            };
            if four {
                let (o1, o2, o3) = (c4[1] - c4[0], c4[2] - c4[1], c4[3] - c4[2]);
                q.levels = 4;
                q.lv = c4.iter().map(|c| c + mean).collect();
                q.shift = (o1 + o2 + o3) / 3.0;
                q.outer = c4[3] - c4[0];
                q.ratio = 0.5 * (o1 + o3) / o2.max(1e-9);
                q.centre = 0.25 * c4.iter().sum::<f64>() + mean;
                q.h = q.outer / baud;
                q.snr = 10.0 * (q.shift * q.shift / 12.0 / (r4 / ns).max(1e-12)).log10();
            } else {
                q.levels = 2;
                q.lv = c2.iter().map(|c| c + mean).collect();
                q.shift = c2[1] - c2[0];
                q.outer = q.shift;
                q.centre = 0.5 * (c2[0] + c2[1]) + mean;
                q.h = q.shift / baud;
                q.snr = 10.0 * (q.shift * q.shift / 4.0 / (r2 / ns).max(1e-12)).log10();
            }
            q.ok = q.snr > 6.0 && q.shift > 4.0 * bh;
            if q.ok && q.snr > best.snr {
                best = q;
            }
        }
        if !best.ok {
            self.res = Res::default();
            out.energy();
            return;
        }
        out.good(best.snr as f32, best.centre);
        let changed = best.levels != self.last_levels
            || (best.baud - self.last_baud).abs() > 0.02 * self.last_baud
            || self.t - self.last_row > 30.0;
        if changed {
            self.last_levels = best.levels;
            self.last_baud = best.baud;
            self.last_row = self.t;
            out.row(
                "FSK",
                format!("{}-FSK {:.0} Bd", best.levels, best.baud),
                format!(
                    "shift {:.0} Hz, h {:.2}, centre {:+.0} Hz, eye {:.1} dB",
                    best.shift, best.h, best.centre, best.snr
                ),
                best.snr as f32,
            );
        }
        self.res = best;
    }
}

impl Decoder for FskDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = (BLOCK_SEC * self.rate) as usize;
        self.nf = self.block_n.next_power_of_two();
        if self.block_n < 1000 || self.nf > 1 << 20 {
            return false;
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.y.clear();
        self.prev = C32::new(1.0, 0.0);
        self.skip = (0.1 * self.rate) as usize;
        self.have = false;
        self.res = Res::default();
        self.last_row = -1e9;
        self.t = 0.0;
        self.last_levels = 0;
        self.last_baud = 0.0;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.t += 1.0 / self.rate;
            let f = fm_hz(a, self.prev, self.rate);
            self.prev = a;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.y.push(f as f32);
            if self.y.len() >= self.block_n {
                self.analyse(out);
                self.y.clear();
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
            t.headline =
                "no FSK found (needs a steady symbol rate and at least two frequency levels)"
                    .into();
            return;
        }
        t.headline = format!(
            "{}-FSK {:.0} Bd, shift {:.2} kHz, h {:.2}, centre {:+.0} Hz",
            r.levels,
            r.baud,
            r.shift / 1000.0,
            r.h,
            r.centre
        );
        t.fact(
            "modulation",
            format!(
                "{}-level FSK{}",
                r.levels,
                if (r.h - 0.5).abs() < 0.06 && r.levels == 2 {
                    " (modulation index 0.5: MSK-like)"
                } else {
                    ""
                }
            ),
        );
        t.fact("symbol rate", format!("{:.1} Bd", r.baud));
        t.fact(
            "shift",
            if r.levels == 2 {
                format!(
                    "{:.0} Hz between the two tones (deviation +-{:.0} Hz)",
                    r.shift,
                    r.shift / 2.0
                )
            } else {
                format!(
                    "{:.0} Hz between neighbouring levels (outer levels +-{:.0} Hz)",
                    r.shift,
                    r.outer / 2.0
                )
            },
        );
        let lv: Vec<String> = r.lv.iter().map(|v| format!("{v:+.0}")).collect();
        t.fact("levels", format!("{} Hz", lv.join(", ")));
        t.fact(
            "modulation index",
            format!("h = {:.2} (outer distance over symbol rate)", r.h),
        );
        t.fact(
            "centre frequency",
            format!("{:+.0} Hz from the tuned frequency", r.centre),
        );
        t.fact(
            "level spacing",
            if r.levels == 4 {
                format!(
                    "{} (outer / inner spacing {:.2})",
                    if (r.ratio - 1.0).abs() < 0.12 {
                        "equal"
                    } else {
                        "unequal"
                    },
                    r.ratio
                )
            } else {
                "-".into()
            },
        );
        t.fact(
            "eye signal to noise",
            format!(
                "{:.1} dB (level spacing over the spread inside a level)",
                r.snr
            ),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(FskDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// Phase-continuous FSK: `levels` (2 or 4) equally spaced tones `shift` Hz apart around `centre`, random symbols at
/// `baud`, the frequency smoothed over `smooth` symbol lengths (0: none; about 0.5 looks like GFSK), noise for `cnr` dB
/// in fs. `clock` scales the symbol rate (1.0 exact).
pub struct FskSig {
    pub fs: f64,
    pub baud: f64,
    pub levels: usize,
    pub shift: f64,
    pub centre: f64,
    pub smooth: f64,
    pub cnr: f64,
}

impl FskSig {
    pub fn make(self, seed: u64) -> Box<dyn Generator> {
        let mut m = FmMod::default();
        let mut r = Rng::new(seed);
        let mut sy = Rng::new(seed ^ 0xabc);
        let sigma = (0.5 * 10f64.powf(-self.cnr / 10.0)).sqrt();
        let spb = self.fs / self.baud;
        let w = ((self.smooth * spb) as usize).max(1);
        let mut hist = vec![0.0f64; w];
        let mut hp = 0usize;
        let mut acc = 0.0f64;
        let mut n = 0u64;
        let mut next = 0.0f64;
        let mut cur = 0.0f64;
        let l = self.levels.max(2);
        Box::new(FnGen {
            id: ID,
            f: move || {
                if n as f64 >= next {
                    let s = (sy.next_u64() % l as u64) as f64;
                    cur = (s - (l as f64 - 1.0) / 2.0) * self.shift;
                    next += spb;
                }
                n += 1;
                acc += cur - hist[hp];
                hist[hp] = cur;
                hp = (hp + 1) % w;
                m.step(self.centre + acc / w as f64, self.fs) + r.cnoise(sigma)
            },
        })
    }
}

pub fn generator() -> Box<dyn Generator> {
    FskSig {
        fs: RATE,
        baud: 9600.0,
        levels: 2,
        shift: 4800.0,
        centre: 0.0,
        smooth: 0.0,
        cnr: 30.0,
    }
    .make(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn analyse(sig: FskSig, secs: f64) -> onair_core::RxOutput {
        let fs = sig.fs;
        let mut g = sig.make(7);
        run_gen(
            receiver_at(fs).as_mut(),
            g.as_mut(),
            (fs * secs) as usize,
            8192,
        )
    }

    #[test]
    fn two_level_msk_and_gfsk() {
        // 9600 Bd, 4.8 kHz shift (h 0.5) with a 3 kHz centre offset, CNR 25 dB in 250 kHz
        let o = analyse(
            FskSig {
                fs: RATE,
                baud: 9600.0,
                levels: 2,
                shift: 4800.0,
                centre: 3000.0,
                smooth: 0.0,
                cnr: 25.0,
            },
            4.5,
        );
        assert!(
            fact(&o, "modulation").starts_with("2-level"),
            "{}",
            fact(&o, "modulation")
        );
        assert!(fact(&o, "modulation").contains("MSK-like"));
        assert!(
            (fact_num(&o, "symbol rate") - 9600.0).abs() < 20.0,
            "{}",
            fact(&o, "symbol rate")
        );
        assert!(
            (fact_num(&o, "shift") - 4800.0).abs() < 300.0,
            "{}",
            fact(&o, "shift")
        );
        assert!((fact_num(&o, "centre frequency") - 3000.0).abs() < 150.0);
        assert_eq!(o.text.len(), 1, "{:?}", o.text);
        // 1200 Bd GFSK-like, 2 kHz shift
        let o = analyse(
            FskSig {
                fs: RATE,
                baud: 1200.0,
                levels: 2,
                shift: 2000.0,
                centre: -1000.0,
                smooth: 0.5,
                cnr: 30.0,
            },
            4.5,
        );
        assert!(
            (fact_num(&o, "symbol rate") - 1200.0).abs() < 5.0,
            "{}",
            fact(&o, "symbol rate")
        );
        let sh = fact_num(&o, "shift");
        assert!(sh > 1600.0 && sh < 2100.0, "{sh}");
    }

    #[test]
    fn four_level() {
        let o = analyse(
            FskSig {
                fs: RATE,
                baud: 4800.0,
                levels: 4,
                shift: 2400.0,
                centre: 0.0,
                smooth: 0.0,
                cnr: 35.0,
            },
            4.5,
        );
        assert!(
            fact(&o, "modulation").starts_with("4-level"),
            "{} / {}",
            fact(&o, "modulation"),
            fact(&o, "levels")
        );
        assert!((fact_num(&o, "symbol rate") - 4800.0).abs() < 10.0);
        assert!(
            (fact_num(&o, "shift") - 2400.0).abs() < 200.0,
            "{}",
            fact(&o, "shift")
        );
        assert!(
            fact(&o, "level spacing").starts_with("equal"),
            "{}",
            fact(&o, "level spacing")
        );
    }

    #[test]
    fn noise_and_carrier_find_nothing() {
        let mut r = Rng::new(3);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.5),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 4.5) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
        let mut r = Rng::new(4);
        let mut g = FnGen {
            id: ID,
            f: move || C32::new(0.5, 0.0) + r.cnoise(0.01),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 4.5) as usize, 8192);
        assert!(o.text.is_empty(), "{:?}", o.text);
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = FskSig {
            fs: RATE,
            baud: 2400.0,
            levels: 2,
            shift: 3000.0,
            centre: 500.0,
            smooth: 0.0,
            cnr: 30.0,
        }
        .make(4);
        let x = gen_samples(g.as_mut(), (RATE * 2.2) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
