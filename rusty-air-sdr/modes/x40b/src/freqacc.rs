// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Carrier frequency accuracy meter (port of `core/src/x40/x40_freqacc.cpp`). Tune a carrier of a known frequency and read
//! the radio's error. Every window (a Hann FFT of about 1 s, log-parabolic peak) the carrier is found within ±2.8 kHz with
//! its C/N0; from the readings: the mean and scatter of the last ten, the drift (straight line over up to 120 readings, ppm
//! per hour), the Allan deviation at 1 - 16 windows, frequency steps and loss / return of the carrier. ppm needs the tuned
//! frequency (`set_tuning`); without it the numbers are in Hz. The reading is the radio's error plus the transmitter's.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("freq_acc");
pub const RATE: f64 = 16_000.0;

const WORK: f64 = 16_000.0;
const CUT: f64 = 3_000.0;
const WIN_SEC: f64 = 2.0;
const SEARCH_HZ: f64 = 2_800.0;
const KEEP: usize = 120;

/// Allan deviation of `y` with non-overlapping averages of `tau` readings; -1 with fewer than 4 averages.
pub fn adev(y: &[f64], tau: usize) -> f64 {
    let groups = y.len().checked_div(tau).unwrap_or(0);
    if groups < 4 {
        return -1.0;
    }
    let a: Vec<f64> = (0..groups)
        .map(|g| y[g * tau..(g + 1) * tau].iter().sum::<f64>() / tau as f64)
        .collect();
    let s2: f64 = a.windows(2).map(|w| (w[1] - w[0]) * (w[1] - w[0])).sum();
    (s2 / (2.0 * (groups - 1) as f64)).sqrt()
}

#[derive(Default)]
pub struct FreqAccDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    centre: f64,
    last_row: f64,
    win_sec: f64,
    n: usize,
    n_miss: u32,
    n_read: u32,
    skip: usize,
    cn0: f32,
    win: Vec<f32>,
    buf: Vec<C32>,
    rd: Vec<(f64, f64)>,
    lost: bool,
    have: bool,
}

impl FreqAccDec {
    pub fn new() -> Self {
        FreqAccDec::default()
    }
    fn sigma(&self) -> f64 {
        let m = self.rd.len();
        let k = m.min(10);
        if k < 3 {
            return 0.1;
        }
        let s = &self.rd[m - k..];
        let mean = s.iter().map(|r| r.1).sum::<f64>() / k as f64;
        (s.iter().map(|r| (r.1 - mean).powi(2)).sum::<f64>() / (k - 1) as f64).sqrt()
    }
    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        let n = self.n;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let bh = self.rate / n as f64;
        let p: Vec<f32> = a.iter().map(|v| v.norm_sqr()).collect();
        let hw = (SEARCH_HZ / bh) as i64;
        let ni = n as i64;
        let (mut kp, mut pk) = (0usize, 0f32);
        for d in -hw..=hw {
            let k = ((d + ni) % ni) as usize;
            if p[k] > pk {
                pk = p[k];
                kp = k;
            }
        }
        let cb = (CUT / bh) as i64;
        let mut nb: Vec<f32> = Vec::new();
        for d in -cb..=cb {
            let k = (d + ni) % ni;
            let dk = (((k - kp as i64 + ni / 2) % ni + ni) % ni - ni / 2).abs();
            if dk > 8 {
                nb.push(p[k as usize]);
            }
        }
        if nb.is_empty() {
            return;
        }
        let mid = nb.len() / 2;
        nb.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let noise = (nb[mid] as f64).max(1e-30) / 0.693;
        let present = pk as f64 > 40.0 * noise;
        if !present {
            if !self.lost {
                self.n_miss += 1;
                if self.n_miss >= 2 {
                    self.lost = true;
                    out.row("Carrier", "lost", "no carrier in the window", -120.0);
                }
            } else {
                out.energy();
            }
            return;
        }
        self.n_miss = 0;
        let la = (p[(kp + n - 1) % n] as f64 + 1e-30).ln();
        let lb = (p[kp] as f64 + 1e-30).ln();
        let lc = (p[(kp + 1) % n] as f64 + 1e-30).ln();
        let den = la - 2.0 * lb + lc;
        let dl = if den < -1e-12 {
            0.5 * (la - lc) / den
        } else {
            0.0
        };
        let mut fb = (kp as f64 + dl) * bh;
        if fb > self.rate / 2.0 {
            fb -= self.rate;
        }
        let lpk = lb - 0.25 * (la - lc) * dl;
        let ratio = lpk.exp() / noise;
        let cn0 = ratio * 1.5 * self.rate / n as f64;
        self.cn0 = (10.0 * cn0.max(1e-9).log10()) as f32;
        let was_lost = self.lost;
        if !self.rd.is_empty() && !was_lost {
            let m = self.rd.len();
            let mut last: Vec<f64> = self.rd[m.saturating_sub(5)..].iter().map(|r| r.1).collect();
            last.sort_by(|a, b| a.total_cmp(b));
            let mdn = last[last.len() / 2];
            let thr = (8.0 * self.sigma()).max(0.5);
            if (fb - mdn).abs() > thr && last.len() >= 5 {
                out.row(
                    "Step",
                    format!("{:+.2} Hz", fb - mdn),
                    format!("the carrier moved from {mdn:+.2} to {fb:+.2} Hz"),
                    self.cn0,
                );
            }
        }
        self.lost = false;
        if was_lost && !self.rd.is_empty() {
            out.row(
                "Carrier",
                "returned",
                format!("{fb:+.2} Hz, C/N0 {:.0} dB-Hz", self.cn0),
                self.cn0,
            );
        }
        self.rd.push((self.t, fb));
        self.n_read += 1;
        if self.rd.len() > 4000 {
            self.rd.drain(..1000);
        }
        out.good(self.cn0, fb);
        if self.t - self.last_row >= 10.0 || self.n_read == 1 {
            self.last_row = self.t;
            let txt = if self.centre > 0.0 {
                format!(
                    "{:+.3} ppm, C/N0 {:.0} dB-Hz",
                    fb / self.centre * 1e6,
                    self.cn0
                )
            } else {
                format!("C/N0 {:.0} dB-Hz", self.cn0)
            };
            out.row("Frequency", format!("{fb:+.2} Hz"), txt, self.cn0);
        }
    }
}

impl Decoder for FreqAccDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.n = 1;
        while (self.n * 2) as f64 <= WIN_SEC * self.rate && self.n < 1 << 20 {
            self.n *= 2;
        }
        self.win_sec = self.n as f64 / self.rate;
        let n = self.n;
        self.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.2 * self.rate) as usize;
        self.rd.clear();
        self.lost = true;
        self.have = false;
        self.t = 0.0;
        self.n_miss = 0;
        self.n_read = 0;
        self.cn0 = 0.0;
        self.last_row = -1e9;
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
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
        if self.lost {
            t.headline = "no carrier in +-2.8 kHz of the tuned frequency".into();
            return;
        }
        let m = self.rd.len();
        let k = m.min(10);
        let s = &self.rd[m - k..];
        let mean = s.iter().map(|r| r.1).sum::<f64>() / k as f64;
        let sd = if k > 1 {
            (s.iter().map(|r| (r.1 - mean).powi(2)).sum::<f64>() / (k - 1) as f64).sqrt()
        } else {
            0.0
        };
        let c = self.centre;
        t.headline = if c > 0.0 {
            format!(
                "carrier {mean:+.2} Hz = {:+.3} ppm from the tuned frequency (C/N0 {:.0} dB-Hz)",
                mean / c * 1e6,
                self.cn0
            )
        } else {
            format!(
                "carrier {mean:+.2} Hz from the tuned frequency (C/N0 {:.0} dB-Hz)",
                self.cn0
            )
        };
        t.fact(
            "offset",
            format!("{mean:+.2} Hz (mean of the last {k} readings, scatter {sd:.2} Hz)"),
        );
        if c > 0.0 {
            t.fact(
                "error",
                format!("{:+.3} ppm of {:.6} MHz", mean / c * 1e6, c / 1e6),
            );
        }
        t.fact("carrier to noise density", format!("{:.1} dB-Hz", self.cn0));
        if m >= 8 {
            let j0 = m.saturating_sub(KEEP);
            let cnt = (m - j0) as f64;
            let (mut st, mut sy, mut stt, mut sty) = (0.0, 0.0, 0.0, 0.0);
            for r in &self.rd[j0..] {
                let tt = r.0 - self.rd[j0].0;
                st += tt;
                sy += r.1;
                stt += tt * tt;
                sty += tt * r.1;
            }
            let den = cnt * stt - st * st;
            let slope = if den > 0.0 {
                (cnt * sty - st * sy) / den
            } else {
                0.0
            };
            t.fact(
                "drift",
                if c > 0.0 {
                    format!(
                        "{:+.3} ppm per hour ({slope:+.4} Hz/s)",
                        slope * 3600.0 / c * 1e6
                    )
                } else {
                    format!("{slope:+.4} Hz/s")
                },
            );
        }
        let yv: Vec<f64> = self.rd.iter().map(|r| r.1).collect();
        let mut av = String::new();
        let mut pts = Vec::new();
        let mut tau = 1;
        while tau <= 16 {
            let a = adev(&yv, tau);
            if a < 0.0 {
                break;
            }
            if !av.is_empty() {
                av += ", ";
            }
            let ts = tau as f64 * self.win_sec;
            av += &if c > 0.0 {
                format!("{ts:.1} s: {:.2e}", a / c)
            } else {
                format!("{ts:.1} s: {a:.3} Hz")
            };
            if a > 0.0 {
                pts.push((ts, if c > 0.0 { a / c } else { a }));
            }
            tau *= 2;
        }
        if pts.len() >= 2 {
            t.plots.push(Plot {
                title: "Allan deviation".into(),
                x: "averaging time s".into(),
                y: if c > 0.0 {
                    "Allan deviation".into()
                } else {
                    "Allan deviation Hz".into()
                },
                pts,
            });
        }
        t.fact(
            "Allan deviation",
            if av.is_empty() {
                "after about 15 readings".into()
            } else {
                av
            },
        );
        t.fact(
            "readings",
            format!("{} (one every {:.2} s)", self.n_read, self.win_sec),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(FreqAccDec::new()),
    ))
}

/// Carrier schedule: (Hz, drift Hz/s, from s, to s); noise power per sample.
pub fn tones(fs: f64, seconds: f64, t: &[(f64, f64, f64, f64)], noise: f64, seed: u64) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let sg = (noise / 2.0).sqrt();
    let mut ph = vec![0f64; t.len()];
    (0..(fs * seconds) as usize)
        .map(|i| {
            let tt = i as f64 / fs;
            let mut v = r.cnoise(sg);
            for (k, &(hz, drift, from, to)) in t.iter().enumerate() {
                ph[k] += 2.0 * std::f64::consts::PI * (hz + drift * tt) / fs;
                if tt >= from && tt < to {
                    v += C32::new(ph[k].cos() as f32, ph[k].sin() as f32);
                }
            }
            v
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    // 60 dB-Hz carrier at +125 Hz: a whole number of cycles in the 8 s loop
    let x = tones(RATE, 8.0, &[(125.0, 0.0, 0.0, 1e9)], 0.0, 1);
    Box::new(LoopGen::new(ID, x, (RATE / 1e6 / 2.0).sqrt(), 3))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn go(x: &[C32]) -> rusty_air_sdr_core::RxOutput {
        let mut rx = receiver();
        rx.set_tuning(10e6, 0.0);
        run(rx.as_mut(), x, 4096)
    }
    fn count(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
        events(o).iter().filter(|e| e.starts_with(k)).count()
    }

    #[test]
    fn offsets_ppm_cn0() {
        for off in [0.0, 12.34, -1730.5, 2400.0] {
            // C/N0 60 dB-Hz
            let x = tones(RATE, 20.0, &[(off, 0.0, 0.0, 1e9)], RATE / 1e6, 3);
            let o = go(&x);
            assert!(
                (fact_num(&o, "offset") - off).abs() < 0.1,
                "{off}: {}",
                fact(&o, "offset")
            );
            assert!((fact_num(&o, "error") - off / 10e6 * 1e6).abs() < 0.01);
            assert!((fact_num(&o, "carrier to noise density") - 60.0).abs() < 2.0);
        }
        // 35 dB-Hz still within 0.3 Hz
        let x = tones(
            RATE,
            60.0,
            &[(37.0, 0.0, 0.0, 1e9)],
            RATE / 10f64.powf(3.5),
            8,
        );
        assert!((fact_num(&go(&x), "offset") - 37.0).abs() < 0.3);
    }

    #[test]
    fn drift_step_lost() {
        let x = tones(RATE, 120.0, &[(100.0, 1.0, 0.0, 1e9)], RATE / 1e6, 4);
        let o = go(&x);
        let want = 3600.0 / 10e6 * 1e6;
        assert!(
            (fact_num(&o, "drift") - want).abs() < 0.05 * want + 0.01,
            "{}",
            fact(&o, "drift")
        );
        assert!(last_table(&o, "-plot0").is_some());
        let x = tones(
            RATE,
            80.0,
            &[(50.0, 0.0, 0.0, 40.0), (53.0, 0.0, 40.0, 1e9)],
            RATE / 1e6,
            5,
        );
        assert_eq!(count(&go(&x), "Step"), 1);
        let x = tones(
            RATE,
            80.0,
            &[(50.0, 0.0, 0.0, 30.0), (50.0, 0.0, 50.0, 1e9)],
            RATE / 1e6,
            6,
        );
        let o = go(&x);
        assert_eq!(count(&o, "Carrier"), 2, "{:?}", events(&o));
    }

    #[test]
    fn adev_white_noise() {
        let mut r = Rng::new(7);
        let y: Vec<f64> = (0..1 << 16).map(|_| r.gauss()).collect();
        assert!((adev(&y, 1) - 1.0).abs() < 0.02);
        let a = adev(&y, 1).ln();
        let b = adev(&y, 64).ln();
        assert!(((b - a) / 64f64.ln() + 0.5).abs() < 0.08);
        assert!(adev(&[1.0; 7], 2) < 0.0);
    }

    #[test]
    fn noise_only_blocks_robust() {
        let x = tones(RATE, 200.0, &[], 1.0, 2);
        assert!(go(&x).text.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 12.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&a), events(&b));
        assert!((fact_num(&a, "offset") - 125.0).abs() < 0.1);
        robustness(receiver(), RATE);
    }
}
