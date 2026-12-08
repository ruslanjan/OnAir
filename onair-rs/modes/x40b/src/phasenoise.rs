// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Phase noise meter (port of `core/src/x40/x40_phasenoise.cpp`). Blocks of 2^18 samples (about 1 s at 250 ksps) are
//! mixed so the carrier sits at 0 Hz (followed from block to block), windowed with a four-term Blackman-Harris window and
//! their power spectra averaged (up to 16). The carrier power C is all the power in the channel; L(f) is the power per Hz
//! at +f and -f averaged over C, at 10 Hz - 100 kHz, plus a curve (8 points per decade), the integrated jitter from 100 Hz
//! to 100 kHz and the spurs. The radio's own oscillator and noise floor are part of the reading.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("phase_noise");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 250_000.0;
const CUT: f64 = 100_000.0;
const N: usize = 1 << 18;
const AVG: usize = 16;
const MIN_BLOCKS: usize = 4;
const OFFSETS: [f64; 5] = [10.0, 100.0, 1000.0, 10_000.0, 100_000.0];

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    curve: Vec<(f64, f64)>,
    l: [f64; 5],
    jitter_rad: f64,
    jitter_ps: f64,
    cnr: f64,
    spurs: Vec<(f64, f64)>,
}

#[derive(Default)]
pub struct PhaseNoiseDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    sw2: f64,
    enbw_bins: f64,
    fc: f64,
    ph: f64,
    t: f64,
    last_row: f64,
    centre: f64,
    skip: usize,
    n_avg: usize,
    win: Vec<f32>,
    buf: Vec<C32>,
    acc: Vec<f64>,
    have_fc: bool,
    have: bool,
    lost: bool,
    res: Res,
}

fn median(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    let m = s.len() / 2;
    s.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    s[m]
}

impl PhaseNoiseDec {
    pub fn new() -> Self {
        PhaseNoiseDec::default()
    }
    fn block(&mut self, out: &mut Sink) {
        self.have = true;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f64> = a.iter().map(|v| v.norm_sqr() as f64).collect();
        let range = if self.have_fc {
            (300.0 / self.bin_hz) as i64
        } else {
            (N / 2) as i64
        };
        let (mut kp, mut pk) = (0usize, 0f64);
        for d in -range..=range {
            let k = ((d + N as i64) % N as i64) as usize;
            if p[k] > pk {
                pk = p[k];
                kp = k;
            }
        }
        let med = median(&p).max(1e-30);
        if pk < 1e5 * med {
            if !self.lost {
                self.lost = true;
                self.res = Res::default();
                self.n_avg = 0;
                self.acc.iter_mut().for_each(|v| *v = 0.0);
                out.row("Carrier", "lost", "no carrier in the channel", -120.0);
            }
            self.have_fc = false;
            out.energy();
            return;
        }
        let la = (p[(kp + N - 1) % N] + 1e-30).ln();
        let lb = (p[kp] + 1e-30).ln();
        let lc = (p[(kp + 1) % N] + 1e-30).ln();
        let den = la - 2.0 * lb + lc;
        let dl = if den < -1e-12 {
            0.5 * (la - lc) / den
        } else {
            0.0
        };
        let ks = if kp < N / 2 {
            kp as f64
        } else {
            kp as f64 - N as f64
        };
        let off = (ks + dl) * self.bin_hz;
        if !self.have_fc {
            // the first block only finds the carrier; the next ones are mixed to it
            self.fc = off;
            self.have_fc = true;
            self.ph = 0.0;
            return;
        }
        self.fc += 0.5 * off;
        self.lost = false;
        let (keep, add) = if self.n_avg >= AVG {
            (1.0 - 1.0 / AVG as f64, 1.0 / AVG as f64)
        } else {
            (
                self.n_avg as f64 / (self.n_avg + 1) as f64,
                1.0 / (self.n_avg + 1) as f64,
            )
        };
        for k in 0..N {
            self.acc[k] = self.acc[k] * keep + p[(k + kp) % N] * add;
        }
        if self.n_avg < AVG {
            self.n_avg += 1;
        }
        if self.n_avg >= MIN_BLOCKS {
            self.evaluate(out);
        }
        out.good(0.0, self.fc);
    }
    fn evaluate(&mut self, out: &mut Sink) {
        let s = &self.acc;
        let bh = self.bin_hz;
        let norm = N as f64 * self.sw2;
        let lim = (0.45 * self.rate / bh) as i64;
        let c: f64 = (-lim..=lim)
            .map(|d| s[((d + N as i64) % N as i64) as usize])
            .sum::<f64>()
            / norm;
        let mut r = Res {
            ok: true,
            ..Default::default()
        };
        let band = |f: f64| -> Option<f64> {
            if f > 0.8 * self.rate / 2.0 || f < 3.0 * bh {
                return None;
            }
            let k0 = (f * 0.85 / bh).round() as usize;
            let k1 = ((f * 1.15 / bh).round() as usize).max(k0 + 1);
            let (mut sum, mut cnt) = (0.0, 0);
            for k in k0..=k1 {
                if k >= N / 2 {
                    break;
                }
                sum += s[k] + s[N - k];
                cnt += 2;
            }
            if cnt == 0 {
                return None;
            }
            Some(10.0 * ((sum / cnt as f64).max(1e-30) / norm / bh / c).log10())
        };
        for (i, f) in OFFSETS.iter().enumerate() {
            r.l[i] = band(*f).unwrap_or(f64::NAN);
        }
        let mut f = 10.0;
        while f <= 100_000.0 * 1.001 {
            if let Some(v) = band(f) {
                r.curve.push((f, v));
            }
            f *= 10f64.powf(0.125);
        }
        let k_lo = (100.0 / bh).round() as usize;
        let k_hi = (N / 2 - 1).min(((100_000.0f64).min(0.4 * self.rate) / bh).round() as usize);
        let mut integ = 0.0;
        for k in k_lo..=k_hi {
            integ += 0.5 * (s[k] + s[N - k]) / norm / c;
        }
        r.jitter_rad = (2.0 * integ).sqrt();
        r.jitter_ps = if self.centre > 0.0 {
            r.jitter_rad / (2.0 * PI * self.centre) * 1e12
        } else {
            0.0
        };
        // spurs: peaks over 8 times the median of the neighbouring bins, outside 30 Hz
        let mut sp = Vec::new();
        let mut k = (k_lo / 2).max((30.0 / bh) as usize).max(1);
        while k < N / 2 - 1 {
            if s[k] < s[k - 1] || s[k] < s[k + 1] {
                k += 1;
                continue;
            }
            let nb: Vec<f64> = (-60i64..=60)
                .step_by(4)
                .filter(|d| d.abs() > 8)
                .map(|d| k as i64 + d)
                .filter(|&kk| kk > 0 && kk < N as i64)
                .map(|kk| s[kk as usize])
                .collect();
            if s[k] > 8.0 * median(&nb) {
                let pw: f64 = (-4i64..=4)
                    .map(|d| s[((k as i64 + d + N as i64) % N as i64) as usize])
                    .sum();
                sp.push((k as f64 * bh, 10.0 * (pw / norm / c).log10()));
                k += 6;
            }
            k += 1;
        }
        sp.sort_by(|a, b| b.1.total_cmp(&a.1));
        sp.truncate(6);
        r.spurs = sp;
        let n_per_hz = median(s) / 0.693 / norm / bh;
        r.cnr = 10.0 * (c / (n_per_hz * 200_000.0)).max(1e-9).log10();
        if self.t - self.last_row >= 8.0 {
            self.last_row = self.t;
            out.row(
                "Phase noise",
                format!("L(1 kHz) {:.1} dBc/Hz", r.l[2]),
                format!(
                    "10 Hz {:.1}, 100 Hz {:.1}, 1 kHz {:.1}, 10 kHz {:.1}, 100 kHz {:.1} dBc/Hz; jitter {:.2} mrad; {} spurs",
                    r.l[0],
                    r.l[1],
                    r.l[2],
                    r.l[3],
                    r.l[4],
                    r.jitter_rad * 1000.0,
                    r.spurs.len()
                ),
                r.l[2] as f32,
            );
        }
        self.res = r;
    }
}

impl Decoder for PhaseNoiseDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        let (mut s1, mut s2) = (0.0, 0.0);
        self.win = (0..N)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / N as f64;
                let w = (0.35875 - 0.48829 * a.cos() + 0.14128 * (2.0 * a).cos()
                    - 0.01168 * (3.0 * a).cos()) as f32;
                s1 += w as f64;
                s2 += (w as f64) * (w as f64);
                w
            })
            .collect();
        self.sw2 = s2;
        self.enbw_bins = N as f64 * s2 / (s1 * s1);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.3 * self.rate) as usize;
        self.acc = vec![0.0; N];
        self.n_avg = 0;
        self.fc = 0.0;
        self.have_fc = false;
        self.ph = 0.0;
        self.have = false;
        self.res = Res::default();
        self.lost = true;
        self.last_row = -1e9;
        self.t = 0.0;
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(mut a) = self.dec.push(s) else {
                continue;
            };
            self.t += 1.0 / self.rate;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            if self.have_fc {
                self.ph -= 2.0 * PI * self.fc / self.rate;
                self.ph = (self.ph + PI).rem_euclid(2.0 * PI) - PI;
                a *= C32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            }
            self.buf.push(a);
            if self.buf.len() >= N {
                self.block(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if self.lost {
            t.headline = "no carrier in the channel".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = format!("averaging: {} of {MIN_BLOCKS} blocks", self.n_avg);
            return;
        }
        t.headline = format!(
            "L(1 kHz) {:.1}, L(10 kHz) {:.1}, L(100 kHz) {:.1} dBc/Hz; jitter {:.2} ps RMS",
            r.l[2], r.l[3], r.l[4], r.jitter_ps
        );
        let nm = ["10 Hz", "100 Hz", "1 kHz", "10 kHz", "100 kHz"];
        for i in 0..5 {
            t.fact(
                &format!("phase noise at {}", nm[i]),
                if r.l[i].is_nan() {
                    "-".into()
                } else {
                    format!("{:.1} dBc/Hz", r.l[i])
                },
            );
        }
        t.fact(
            "integrated phase jitter, 100 Hz - 100 kHz",
            format!(
                "{:.2} mrad RMS, {:.2} ps at the carrier frequency{}",
                r.jitter_rad * 1000.0,
                r.jitter_ps,
                if self.centre > 0.0 {
                    ""
                } else {
                    " (no tuned frequency: ps not valid)"
                }
            ),
        );
        for (i, sp) in r.spurs.iter().take(4).enumerate() {
            t.fact(
                &format!("spur {}", i + 1),
                format!("{:+.0} Hz from the carrier, {:.1} dBc", sp.0, sp.1),
            );
        }
        if r.curve.len() >= 2 {
            t.plots.push(Plot {
                title: "Phase noise".into(),
                x: "offset Hz".into(),
                y: "L(f) dBc/Hz".into(),
                pts: r.curve.clone(),
            });
        }
        t.fact(
            "carrier",
            format!(
                "{:+.2} Hz from the tuned frequency, {:.1} dB over the noise in the channel",
                self.fc, r.cnr
            ),
        );
        t.fact(
            "measurement",
            format!(
                "{} blocks of {:.2} s averaged, bins of {:.2} Hz, window ENBW {:.2} bins",
                self.n_avg,
                N as f64 / self.rate,
                self.bin_hz,
                self.enbw_bins
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(PhaseNoiseDec::new()),
    ))
}

/// An oscillator with a Lorentzian line of width `dnu` Hz (random-walk phase), a white phase floor `floor_db` dBc/Hz, a
/// carrier offset `hz` with `drift` Hz/s, a phase-modulation spur (`spur_hz`, `spur_dbc`) and additive noise power `noise`.
pub struct Osc {
    pub fs: f64,
    pub dnu: f64,
    pub floor_db: f64,
    pub hz: f64,
    pub drift: f64,
    pub noise: f64,
    pub spur_hz: f64,
    pub spur_dbc: f64,
    rng: Rng,
    phi: f64,
    ph: f64,
    ps: f64,
    t: f64,
}

impl Osc {
    pub fn new(
        fs: f64,
        dnu: f64,
        floor_db: f64,
        hz: f64,
        drift: f64,
        noise: f64,
        seed: u64,
    ) -> Self {
        Osc {
            fs,
            dnu,
            floor_db,
            hz,
            drift,
            noise,
            spur_hz: 0.0,
            spur_dbc: -200.0,
            rng: Rng::new(seed),
            phi: 0.0,
            ph: 0.0,
            ps: 0.0,
            t: 0.0,
        }
    }
    pub fn sample(&mut self) -> C32 {
        let sw = (2.0 * PI * self.dnu / self.fs).sqrt();
        let sfl = (2.0 * 10f64.powf(self.floor_db / 10.0) * self.fs / 2.0).sqrt();
        let spur = 2.0 * 10f64.powf(self.spur_dbc / 20.0);
        self.phi += sw * self.rng.gauss();
        self.ps += 2.0 * PI * self.spur_hz / self.fs;
        let total = self.phi + sfl * self.rng.gauss() + spur * self.ps.sin();
        self.ph += 2.0 * PI * (self.hz + self.drift * self.t) / self.fs;
        self.ph %= 2.0 * PI;
        self.phi %= 2.0 * PI;
        self.ps %= 2.0 * PI;
        self.t += 1.0 / self.fs;
        let a = self.ph + total;
        C32::new(a.cos() as f32, a.sin() as f32) + self.rng.cnoise((self.noise / 2.0).sqrt())
    }
    pub fn take(&mut self, seconds: f64) -> Vec<C32> {
        (0..(self.fs * seconds) as usize)
            .map(|_| self.sample())
            .collect()
    }
}

pub fn generator() -> Box<dyn Generator> {
    let mut o = Osc::new(RATE, 20.0, -125.0, 1500.0, 0.0, 1e-9, 1);
    Box::new(FnGen {
        id: ID,
        f: move || o.sample(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn theory(dnu: f64, floor: f64, f: f64) -> f64 {
        10.0 * (dnu / (2.0 * PI * f * f) + 10f64.powf(floor / 10.0)).log10()
    }
    fn go(x: &[C32]) -> onair_core::RxOutput {
        let mut rx = receiver();
        rx.set_tuning(10e6, 0.0);
        run(rx.as_mut(), x, 4096)
    }

    #[test]
    fn lorentzian_and_floor() {
        let x = Osc::new(RATE, 20.0, -125.0, 12_345.6, 2.0, 1e-9, 9).take(10.0);
        let o = go(&x);
        for (k, f) in [
            ("100 Hz", 100.0),
            ("1 kHz", 1000.0),
            ("10 kHz", 1e4),
            ("100 kHz", 1e5),
        ] {
            let got = fact_num(&o, &format!("phase noise at {k}"));
            let want = theory(20.0, -125.0, f);
            assert!((got - want).abs() < 1.5, "{k}: {got} want {want}");
        }
        let curve = last_table(&o, "-plot0").unwrap();
        assert!(curve.rows.len() >= 20);
        // jitter against the integral of the theory
        let want = (2.0
            * (20.0 / (2.0 * PI) * (1.0 / 100.0 - 1.0 / 1e5) + 10f64.powf(-12.5) * (1e5 - 100.0)))
            .sqrt();
        let got = fact_num(&o, "integrated phase jitter, 100 Hz - 100 kHz") / 1000.0;
        assert!((got - want).abs() < 0.15 * want, "{got} want {want}");
    }

    #[test]
    fn spur_and_additive_noise() {
        let mut osc = Osc::new(RATE, 0.2, -130.0, 500.0, 0.0, 1e-9, 9);
        osc.spur_hz = 1500.0;
        osc.spur_dbc = -62.0;
        let o = go(&osc.take(8.0));
        let found = (1..=4).any(|i| {
            let s = fact(&o, &format!("spur {i}"));
            let hz: f64 = s.split(' ').next().unwrap_or("0").parse().unwrap_or(0.0);
            let dbc = s
                .split(", ")
                .nth(1)
                .and_then(|v| v.split(' ').next())
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(0.0);
            (hz.abs() - 1500.0).abs() < 10.0 && (dbc + 62.0).abs() < 2.0
        });
        assert!(found, "{:?}", last_table(&o, "-facts"));
        // 50 dB carrier to noise in 200 kHz sets the far floor
        let noise = 10f64.powf(-5.0) * RATE / 200_000.0;
        let o = go(&Osc::new(RATE, 0.01, -150.0, 500.0, 0.0, noise, 3).take(8.0));
        let want = 10.0 * (1e-5 / 200_000.0 + 0.01 / (2.0 * PI * 1e10) + 1e-15f64).log10();
        assert!((fact_num(&o, "phase noise at 100 kHz") - want).abs() < 1.5);
    }

    #[test]
    fn noise_only_blocks_robust() {
        let mut r = Rng::new(4);
        let z: Vec<C32> = (0..(RATE * 8.0) as usize).map(|_| r.cnoise(0.7)).collect();
        assert!(go(&z).text.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 7.0) as usize);
        let a = run(receiver().as_mut(), &x, 37);
        let b = run(receiver().as_mut(), &x, 4096);
        assert_eq!(events(&a), events(&b));
        assert_eq!(
            fact(&a, "phase noise at 1 kHz"),
            fact(&b, "phase noise at 1 kHz")
        );
        assert!((fact_num(&a, "phase noise at 1 kHz") - theory(20.0, -125.0, 1000.0)).abs() < 1.5);
        robustness(receiver(), RATE);
    }
}
