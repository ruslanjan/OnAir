// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Occupied bandwidth meter (port of `core/src/x40/x40_occbw.cpp`; ITU-R SM.328, SM.443): a 16384-point Blackman-Harris
//! spectrum averaged over about a second; the floor (median bin) is subtracted before any power is summed. The strongest
//! contiguous region 3 dB over the floor (gaps up to 1 % of the span bridged) is the signal: its 99 % occupied bandwidth,
//! the bandwidths 3, 6, 20 and 26 dB under the peak of a 1 kHz-smoothed spectrum, the centre, the power and SNR, and the
//! adjacent (+-1.25 bandwidths) and alternate (+-2.5) power in bands as wide as the signal.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("occ_bw");
pub const RATE: f64 = 1_000_000.0;

const N: usize = 1 << 14;
const STEP_SEC: f64 = 0.5;

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    obw: f64,
    bw3: f64,
    bw6: f64,
    bw20: f64,
    bw26: f64,
    centre: f64,
    lo: f64,
    hi: f64,
    pw_db: f64,
    snr: f64,
    adj_lo: f64,
    adj_hi: f64,
    alt_lo: f64,
    alt_hi: f64,
}

fn lv(v: f64) -> String {
    if v > 900.0 {
        "-".into()
    } else {
        format!("{v:.1} dB")
    }
}

#[derive(Default)]
pub struct OccBwDec {
    fs: f64,
    bin_hz: f64,
    sw2: f64,
    win: Vec<f32>,
    buf: Vec<C32>,
    acc: Vec<f64>,
    n_acc: usize,
    frames_per: usize,
    have: bool,
    res: Res,
    t: f64,
    last_row: f64,
    centre: f64,
    spec: Vec<(f64, f64)>,
}

impl OccBwDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 4, 2)
    }

    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        for (acc, v) in self.acc.iter_mut().zip(&a) {
            *acc += v.norm_sqr() as f64;
        }
        self.n_acc += 1;
        if self.n_acc < self.frames_per {
            return;
        }
        self.have = true;
        self.t += self.n_acc as f64 * N as f64 / self.fs;
        self.evaluate(out);
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.n_acc = 0;
    }

    fn evaluate(&mut self, out: &mut Sink) {
        // power per bin (sums are powers), in bin order from -N/2
        let s: Vec<f64> = (0..N)
            .map(|i| self.acc[(i + N / 2) % N] / (self.n_acc as f64 * N as f64 * self.sw2))
            .collect();
        // the median of an average of K periodograms is (1 - 1 / 9K)^3 of the mean (the C++ divided by 0.693, the
        // factor of a single periodogram, and read the floor 1.6 dB high)
        let k = self.n_acc.max(1) as f64;
        let floor_p = median_f64(&s).max(1e-30) / (1.0 - 1.0 / (9.0 * k)).powi(3);
        let p: Vec<f64> = s.iter().map(|v| (v - floor_p).max(0.0)).collect();
        // the spectrum for the picture: 512 points, the largest of each group, dB over the floor
        self.spec = s
            .chunks(N / 512)
            .enumerate()
            .map(|(i, c)| {
                let m = c.iter().copied().fold(0.0, f64::max);
                (
                    ((i * (N / 512)) as f64 - (N / 2) as f64) * self.bin_hz / 1000.0,
                    10.0 * (m / floor_p).max(1e-3).log10(),
                )
            })
            .collect();
        let mut hot = vec![false; N];
        for k in 2..N - 2 {
            hot[k] = s[k - 2..=k + 2].iter().sum::<f64>() / 5.0 > 2.0 * floor_p;
        }
        let bridge = (N / 100).max(4);
        let mut best: Option<(usize, usize, f64)> = None;
        let mut k = 0;
        while k < N {
            if !hot[k] {
                k += 1;
                continue;
            }
            let (a, mut b, mut gap) = (k, k, 0);
            let mut q = k;
            while q < N && gap <= bridge {
                if hot[q] {
                    b = q;
                    gap = 0;
                } else {
                    gap += 1;
                }
                q += 1;
            }
            let pw: f64 = p[a..=b].iter().sum();
            if best.is_none_or(|g| pw > g.2) {
                best = Some((a, b, pw));
            }
            k = b + 1;
        }
        let Some((ga, gb, _)) = best.filter(|g| g.1 - g.0 >= 3) else {
            self.res = Res::default();
            out.energy();
            return;
        };
        let pad = ((gb - ga) / 4).max(8);
        let (a0, b0) = (ga.saturating_sub(pad), (gb + pad).min(N - 1));
        let tot: f64 = p[a0..=b0].iter().sum();
        if !(tot > 0.0) {
            self.res = Res::default();
            return;
        }
        // 99 %: 0.5 % below, 0.5 % above
        let mut c = 0.0;
        let mut lo = a0;
        for i in a0..=b0 {
            c += p[i];
            if c >= 0.005 * tot {
                lo = i;
                break;
            }
        }
        c = 0.0;
        let mut hi = b0;
        for i in (a0..=b0).rev() {
            c += p[i];
            if c >= 0.005 * tot {
                hi = i;
                break;
            }
        }
        let fhz = |idx: f64| (idx - (N / 2) as f64) * self.bin_hz;
        let mut r = Res {
            lo: fhz(lo as f64),
            hi: fhz(hi as f64 + 1.0),
            ..Res::default()
        };
        r.obw = r.hi - r.lo;
        r.centre = 0.5 * (r.lo + r.hi);
        // x-dB bandwidths on a 1 kHz boxcar of the denoised spectrum
        let w = ((1000.0 / self.bin_hz) as usize).max(1) | 1;
        let mut sm = vec![0.0; N];
        let mut acc = 0.0;
        for i in 0..N {
            acc += p[i];
            if i >= w {
                acc -= p[i - w];
            }
            sm[i] = acc / w as f64;
        }
        let mut pk = a0;
        for i in a0..=b0 {
            if sm[i] > sm[pk] {
                pk = i;
            }
        }
        let bw_at = |db: f64| {
            let th = sm[pk] * 10f64.powf(-db / 10.0);
            let (mut l, mut h) = (pk, pk);
            for i in (a0..=pk).rev() {
                if sm[i] >= th {
                    l = i;
                }
            }
            for i in pk..=b0 {
                if sm[i] >= th {
                    h = i;
                }
            }
            (h - l + 1) as f64 * self.bin_hz
        };
        r.bw3 = bw_at(3.0);
        r.bw6 = bw_at(6.0);
        r.bw20 = bw_at(20.0);
        r.bw26 = bw_at(26.0);
        let sig: f64 = p[lo..=hi].iter().sum();
        let sig_plus: f64 = s[lo..=hi].iter().sum();
        r.pw_db = 10.0 * sig.max(1e-30).log10();
        r.snr = 10.0 * (sig / (floor_p * (hi - lo + 1) as f64)).max(1e-9).log10();
        let wd = (hi - lo + 1) as i64;
        let band = |ci: i64| {
            let a = ci - wd / 2;
            let b = a + wd - 1;
            if a < 1 || b >= N as i64 - 1 {
                return 999.0;
            }
            let sum: f64 = s[a as usize..=b as usize].iter().sum();
            10.0 * (sig_plus.max(1e-30) / sum.max(1e-30)).log10()
        };
        let ci = ((lo + hi) / 2) as i64;
        let gd = (1.25 * wd as f64).round() as i64;
        r.adj_lo = band(ci - gd);
        r.adj_hi = band(ci + gd);
        r.alt_lo = band(ci - 2 * gd);
        r.alt_hi = band(ci + 2 * gd);
        r.ok = true;
        self.res = r;
        out.good(r.snr as f32, r.centre);
        if self.t - self.last_row >= 10.0 {
            self.last_row = self.t;
            out.row_at(
                "Bandwidth",
                format!("{:.2} kHz", r.obw / 1000.0),
                format!(
                    "99 % {:.3} kHz, -26 dB {:.3} kHz, centre {}, {:.0} dB over the noise, adjacent {} / {}",
                    r.obw / 1000.0,
                    r.bw26 / 1000.0,
                    self.f(r.centre),
                    r.snr,
                    lv(r.adj_lo),
                    lv(r.adj_hi)
                ),
                r.pw_db as f32,
                r.centre,
            );
        }
    }
}

impl Decoder for OccBwDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.bin_hz = fs / N as f64;
        self.win = blackman_harris(N);
        self.sw2 = self.win.iter().map(|&w| (w as f64) * (w as f64)).sum();
        self.frames_per = ((STEP_SEC * 2.0 * fs / N as f64).round() as usize).max(1);
        self.reset();
        fs > 0.0
    }
    fn reset(&mut self) {
        self.buf.clear();
        self.acc = vec![0.0; N];
        self.n_acc = 0;
        self.have = false;
        self.res = Res::default();
        self.t = 0.0;
        self.last_row = -1e9;
        self.spec.clear();
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            self.buf.push(v);
            if self.buf.len() == N {
                self.frame(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "averaging".into();
            return;
        }
        if self.spec.len() > 1 {
            let mut p = Plot::new(
                "Averaged spectrum",
                "kHz from the centre",
                "dB over the floor",
            );
            p.add("", self.spec.clone());
            t.plots.push(p);
        }
        let r = &self.res;
        if !r.ok {
            t.headline = "no signal 3 dB over the noise floor".into();
            return;
        }
        t.headline = format!(
            "99 % bandwidth {:.2} kHz, -26 dB bandwidth {:.2} kHz, centre {}, {:.0} dB over the noise",
            r.obw / 1000.0,
            r.bw26 / 1000.0,
            self.f(r.centre),
            r.snr
        );
        t.fact(
            "occupied bandwidth (99 %)",
            format!(
                "{:.3} kHz (from {} to {})",
                r.obw / 1000.0,
                self.f(r.lo),
                self.f(r.hi)
            ),
        );
        t.fact(
            "bandwidth at -3 / -6 dB",
            format!("{:.3} / {:.3} kHz", r.bw3 / 1000.0, r.bw6 / 1000.0),
        );
        t.fact(
            "bandwidth at -20 / -26 dB",
            format!(
                "{:.3} / {:.3} kHz (the x dB of an emission designator is 26)",
                r.bw20 / 1000.0,
                r.bw26 / 1000.0
            ),
        );
        t.fact(
            "centre of the signal",
            format!(
                "{} ({:+.0} Hz from the tuned frequency)",
                self.f(r.centre),
                r.centre
            ),
        );
        t.fact(
            "signal power",
            format!(
                "{:.1} dB re full scale, {:.1} dB over the noise in the same bandwidth",
                r.pw_db, r.snr
            ),
        );
        t.fact(
            "adjacent power, lower / upper",
            format!(
                "{} / {} under the signal (bands as wide as the occupied bandwidth, centred 1.25 bandwidths away)",
                lv(r.adj_lo),
                lv(r.adj_hi)
            ),
        );
        t.fact(
            "alternate power, lower / upper",
            format!(
                "{} / {} (centred 2.5 bandwidths away)",
                lv(r.alt_lo),
                lv(r.alt_hi)
            ),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(OccBwDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A band of noise `bw` Hz wide at `offset` Hz, `snr` dB over white noise of power 1 per `fs` (so the SNR in its own band
/// is snr + 10 log(fs / bw)); optionally a neighbour `nb_db` dB under it, as wide, centred `nb_off` Hz away.
pub fn occbw_gen(
    fs: f64,
    bw: f64,
    offset: f64,
    snr: f64,
    nb: Option<(f64, f64)>,
    seed: u64,
) -> Box<dyn Generator> {
    let mut s = BandNoise::new(fs, bw, offset, 10f64.powf(snr / 10.0), seed);
    let mut nbs =
        nb.map(|(o, d)| BandNoise::new(fs, bw, offset + o, 10f64.powf((snr - d) / 10.0), seed + 1));
    let mut r = Rng::new(seed + 2);
    let sigma = 0.5f64.sqrt() * 0.01;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let mut v = s.sample() * 0.01 + r.cnoise(sigma);
            if let Some(n) = nbs.as_mut() {
                v += n.sample() * 0.01;
            }
            v
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    occbw_gen(RATE, 25_000.0, 100_000.0, 10.0, None, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn bandwidths_centre_snr() {
        // 25 kHz wide at +120 kHz, 25 dB over the noise in its band
        let mut rx = receiver();
        rx.set_tuning(145e6, 0.0);
        let mut g = occbw_gen(RATE, 25_000.0, 120_000.0, 25.0 - 16.0, None, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (RATE * 2.2) as usize, 65536);
        let obw = fact_num(&o, "occupied bandwidth (99 %)");
        assert!(
            obw > 23.0 && obw < 26.5,
            "{}",
            fact(&o, "occupied bandwidth (99 %)")
        );
        let c = fact(&o, "centre of the signal");
        let off: f64 = c
            .split('(')
            .nth(1)
            .unwrap()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!((off - 120_000.0).abs() < 600.0, "{c}");
        assert!(c.starts_with("145.12"), "{c}");
        let b26 = fact(&o, "bandwidth at -20 / -26 dB");
        let w26: f64 = b26
            .split(" / ")
            .nth(1)
            .unwrap()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!(w26 > 24.0 && w26 < 30.0, "{b26}");
        let snr: f64 = fact(&o, "signal power")
            .split(", ")
            .nth(1)
            .unwrap()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!((snr - 25.0).abs() < 1.5, "{snr}");
        assert_eq!(o.text.len(), 1);
        assert!(o.images.iter().any(|i| i.key == "occ_bw-plot0"));
    }

    #[test]
    fn neighbour_in_alternate_band() {
        // a neighbour as wide, 20 dB under, 2.5 bandwidths up (a neighbour closer than 1 % of the span is bridged into the signal)
        let mut g = occbw_gen(
            RATE,
            20_000.0,
            -50_000.0,
            30.0 - 17.0,
            Some((50_000.0, 20.0)),
            2,
        );
        let o = run_gen(
            receiver().as_mut(),
            g.as_mut(),
            (RATE * 2.2) as usize,
            65536,
        );
        let num2 = |a: &str| -> (f64, f64) {
            let lo: f64 = a.split(' ').next().unwrap().parse().unwrap();
            let hi: f64 = a
                .split(" / ")
                .nth(1)
                .unwrap()
                .split(' ')
                .next()
                .unwrap()
                .parse()
                .unwrap();
            (lo, hi)
        };
        let a = fact(&o, "alternate power, lower / upper");
        let (lo, hi) = num2(&a);
        assert!((hi - 20.0).abs() < 2.0, "{a}");
        assert!(lo > 27.0, "{a}");
        let a = fact(&o, "adjacent power, lower / upper");
        let (lo, hi) = num2(&a);
        assert!(lo > 27.0 && hi > 25.0, "{a}");
    }

    #[test]
    fn noise_only_and_blocks() {
        let mut r = Rng::new(3);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.1),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 2.2) as usize, 65536);
        assert!(o.text.is_empty(), "{:?}", o.text);
        let fs = 250_000.0;
        let mut g = occbw_gen(fs, 12_500.0, 30_000.0, 15.0, None, 4);
        let x = gen_samples(g.as_mut(), (fs * 1.2) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
