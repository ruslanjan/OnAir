// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FM SINAD meter (port of `core/src/x40/x40_sinad.cpp`): a carrier frequency-modulated with a test tone through the radio.
//! The FM-demodulated audio (24 ksps, in Hz) is analysed in windows of 2^15 samples (1.4 s, Blackman-Harris). The tone is the
//! strongest line between 300 and 3000 Hz (20 dB over the median of the band); SINAD = P(300 - 3000 Hz) / (P(band) - P(tone)),
//! flat-weighted. THD is the RMS sum of harmonics 2 to 5 (below 8 kHz) over the tone, peak deviation the tone's amplitude in Hz,
//! carrier offset the mean of the demodulated signal. The 12 dB SINAD crossing is logged.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("sinad");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 24_000.0;
const CUT: f64 = 8_000.0;
const BAND_LO: f64 = 300.0;
const BAND_HI: f64 = 3_000.0;
const N: usize = 1 << 15;

#[derive(Clone, Copy, Default)]
struct Res {
    ok: bool,
    sinad: f64,
    tone: f64,
    dev: f64,
    thd: f64,
    thdn: f64,
    off: f64,
}

#[derive(Default)]
pub struct SinadDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    sw2: f64,
    win: Vec<f32>,
    buf: Vec<f32>,
    prev: C32,
    skip: usize,
    have: bool,
    below12: bool,
    n_win: u64,
    res: Res,
}

impl SinadDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn window(&mut self, out: &mut Sink) {
        self.have = true;
        self.n_win += 1;
        let mean = self.buf.iter().map(|&v| v as f64).sum::<f64>() / N as f64;
        let mut a: Vec<C32> = (0..N)
            .map(|i| {
                C32::new(
                    ((self.buf[i] as f64 - mean) * self.win[i] as f64) as f32,
                    0.0,
                )
            })
            .collect();
        fftx(&mut a);
        let p: Vec<f64> = (0..N / 2)
            .map(|k| a[k].norm_sqr() as f64 * 2.0 / (N as f64 * self.sw2))
            .collect();
        let k_lo = (BAND_LO / self.bin_hz).ceil() as usize;
        let k_hi = (BAND_HI / self.bin_hz).floor() as usize;
        let med = median_f64(&p[k_lo..k_hi]).max(1e-30);
        let mut kp = k_lo;
        for k in k_lo..k_hi {
            if p[k] > p[kp] {
                kp = k;
            }
        }
        let s: f64 = p[kp - 3..=kp + 3].iter().sum();
        if p[kp] < 100.0 * med || !s.is_finite() {
            self.res = Res::default();
            out.energy();
            return;
        }
        let tot: f64 = p[k_lo..=k_hi].iter().sum();
        let mut r = Res {
            ok: true,
            tone: (kp as f64 + parabola(p[kp - 1], p[kp], p[kp + 1])) * self.bin_hz,
            sinad: 10.0 * (tot / (tot - s).max(1e-30)).log10(),
            dev: (2.0 * s).sqrt(),
            off: mean,
            ..Res::default()
        };
        let mut h = 0.0;
        for n in 2..=5 {
            let f = n as f64 * r.tone;
            if f > 8000.0 {
                break;
            }
            let k = (f / self.bin_hz).round() as i64;
            for d in -3..=3 {
                let kk = k + d;
                if kk >= 0 && (kk as usize) < N / 2 {
                    h += p[kk as usize];
                }
            }
        }
        r.thd = 100.0 * (h / s).sqrt();
        r.thdn = 100.0 * ((tot - s).max(0.0) / s).sqrt();
        self.res = r;
        out.good(r.sinad as f32, r.off);
        let below = r.sinad < 12.0;
        if self.n_win == 1 || below != self.below12 {
            let text = if below {
                format!(
                    "under 12 dB (tone {:.0} Hz, deviation {:.2} kHz)",
                    r.tone,
                    r.dev / 1000.0
                )
            } else {
                format!(
                    "12 dB or better (tone {:.0} Hz, deviation {:.2} kHz, THD {:.1} %)",
                    r.tone,
                    r.dev / 1000.0,
                    r.thd
                )
            };
            out.row("SINAD", format!("{:.1} dB", r.sinad), text, r.sinad as f32);
            self.below12 = below;
        } else if self.n_win.is_multiple_of(8) {
            out.row(
                "SINAD",
                format!("{:.1} dB", r.sinad),
                format!(
                    "tone {:.0} Hz, deviation {:.2} kHz, THD {:.1} %",
                    r.tone,
                    r.dev / 1000.0,
                    r.thd
                ),
                r.sinad as f32,
            );
        }
    }
}

impl Decoder for SinadDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        self.win = blackman_harris(N);
        self.sw2 = self.win.iter().map(|&w| (w as f64) * (w as f64)).sum();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.prev = C32::new(1.0, 0.0);
        self.skip = (0.2 * self.rate) as usize;
        self.have = false;
        self.res = Res::default();
        self.below12 = true;
        self.n_win = 0;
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
            self.buf.push(f as f32);
            if self.buf.len() >= N {
                self.window(out);
                self.buf.clear();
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
            t.headline = "no test tone in 300 - 3000 Hz (20 dB over the noise needed)".into();
            return;
        }
        t.headline = format!(
            "SINAD {:.1} dB, tone {:.0} Hz, deviation {:.2} kHz, THD {:.1} %",
            r.sinad,
            r.tone,
            r.dev / 1000.0,
            r.thd
        );
        t.fact(
            "SINAD",
            format!(
                "{:.1} dB (300 - 3000 Hz, flat weighting){}",
                r.sinad,
                if r.sinad >= 12.0 {
                    ""
                } else {
                    ", under the 12 dB figure"
                }
            ),
        );
        t.fact("test tone", format!("{:.1} Hz", r.tone));
        t.fact("peak deviation", format!("{:.2} kHz", r.dev / 1000.0));
        t.fact("THD", format!("{:.2} % (harmonics 2 to 5)", r.thd));
        t.fact(
            "THD + noise",
            format!("{:.1} % (everything in 300 - 3000 Hz but the tone)", r.thdn),
        );
        t.fact(
            "carrier offset",
            format!("{:+.1} Hz from the tuned frequency", r.off),
        );
        t.fact(
            "window",
            format!("{} windows of {:.1} s", self.n_win, N as f64 / self.rate),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(SinadDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// An FM carrier (amplitude 1) at `offset` Hz modulated by a tone of `tone` Hz with `dev` Hz peak deviation and a
/// second harmonic of `h2` (share of the tone's amplitude); complex noise of total power 10^(-cnr/10) in the whole rate.
pub fn sinad_gen(
    fs: f64,
    offset: f64,
    tone: f64,
    dev: f64,
    h2: f64,
    cnr_db: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut m = FmMod::default();
    let mut n = 0u64;
    let mut r = Rng::new(seed);
    let sigma = (0.5 * 10f64.powf(-cnr_db / 10.0)).sqrt();
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let a = (2.0 * PI * tone * t).sin() + h2 * (4.0 * PI * tone * t).sin();
            m.step(offset + dev * a, fs) + r.cnoise(sigma)
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    sinad_gen(RATE, 0.0, 1000.0, 3000.0, 0.0, 25.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn clean_tone_reads_tone_deviation_offset() {
        let mut g = sinad_gen(RATE, 400.0, 1000.0, 3000.0, 0.0, 40.0, 1);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 6.0) as usize, 4096);
        assert!(
            (fact_num(&o, "test tone") - 1000.0).abs() < 1.0,
            "{}",
            fact(&o, "test tone")
        );
        assert!(
            (fact_num(&o, "peak deviation") - 3.0).abs() < 0.05,
            "{}",
            fact(&o, "peak deviation")
        );
        assert!(
            (fact_num(&o, "carrier offset") - 400.0).abs() < 5.0,
            "{}",
            fact(&o, "carrier offset")
        );
        assert!(fact_num(&o, "SINAD") > 30.0, "{}", fact(&o, "SINAD"));
        assert!(fact_num(&o, "THD") < 1.0, "{}", fact(&o, "THD"));
    }

    #[test]
    fn distortion_and_low_cnr() {
        // 10 % second harmonic: THD about 10 %
        let mut g = sinad_gen(RATE, 0.0, 1000.0, 3000.0, 0.1, 40.0, 2);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 4.0) as usize, 4096);
        let thd = fact_num(&o, "THD");
        assert!((thd - 10.0).abs() < 1.0, "{thd}");
        // CNR 0 dB in 48 kHz (5 dB in the 16 kHz channel): under 12 dB SINAD and logged as such
        let mut g = sinad_gen(RATE, 0.0, 1000.0, 3000.0, 0.0, 0.0, 3);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 4.0) as usize, 4096);
        let ev = events(&o);
        assert!(ev.iter().any(|e| e.contains("under 12 dB")), "{ev:?}");
    }

    #[test]
    fn noise_has_no_tone() {
        let mut r = Rng::new(9);
        let mut g = FnGen {
            id: ID,
            f: move || r.cnoise(0.7),
        };
        let o = run_gen(receiver().as_mut(), &mut g, (RATE * 4.0) as usize, 4096);
        assert!(o.text.is_empty(), "{:?}", o.text);
        assert!(
            status_text(&o).starts_with("no test tone"),
            "{}",
            status_text(&o)
        );
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = sinad_gen(RATE, 0.0, 1000.0, 3000.0, 0.0, 20.0, 4);
        let x = gen_samples(g.as_mut(), (RATE * 3.2) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.text.is_empty());
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
