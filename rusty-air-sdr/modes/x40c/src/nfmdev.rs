// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Narrowband FM deviation and CTCSS meter (port of `core/src/x40/x40_nfmdev.cpp`): the FM-demodulated audio (24 ksps, in Hz)
//! in windows of 2^15 samples (1.4 s). The voice peak deviation is the 99.9th percentile of |audio| after a raised-cosine
//! 300 - 3000 Hz filter made in the frequency domain; the CTCSS tone is the strongest line in 60 - 260 Hz, 15 dB over the
//! median of the bins around it, with its nearest standard tone (the 50 EIA / TIA-603 tones) and its deviation. Over-deviation
//! (2.5 and 5 kHz) and a tone appearing, changing or going are logged. DCS is not measured.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("nfm_dev");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 24_000.0;
const CUT: f64 = 8_000.0;
const N: usize = 1 << 15;
/// The 50 standard CTCSS tones (EIA / TIA-603), Hz.
pub const TONES: [f64; 50] = [
    67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4, 100.0, 103.5, 107.2,
    110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 151.4, 156.7, 159.8, 162.2,
    165.5, 167.9, 171.3, 173.8, 177.3, 179.9, 183.5, 186.2, 189.9, 192.8, 196.6, 199.5, 203.5,
    206.5, 210.7, 218.1, 225.7, 229.1, 233.6, 241.8, 250.3, 254.1,
];

#[derive(Clone, Copy, Default)]
struct Res {
    voice_peak: f64,
    tone: f64,
    tone_near: f64,
    tone_dev: f64,
    off: f64,
}

#[derive(Default)]
pub struct NfmDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    sw2: f64,
    win: Vec<f32>,
    buf: Vec<f32>,
    prev: C32,
    skip: usize,
    have: bool,
    n_win: u32,
    last_tone: i64,
    over25: u32,
    over5: u32,
    peak_max: f64,
    res: Res,
}

impl NfmDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn window(&mut self, out: &mut Sink) {
        self.have = true;
        self.n_win += 1;
        let mean = self.buf.iter().map(|&v| v as f64).sum::<f64>() / N as f64;
        let mut a = Vec::with_capacity(N);
        let mut w = Vec::with_capacity(N);
        for i in 0..N {
            let v = self.buf[i] as f64 - mean;
            a.push(C32::new((v * self.win[i] as f64) as f32, 0.0));
            w.push(C32::new(v as f32, 0.0));
        }
        fftx(&mut a);
        fftx(&mut w);
        // the voice band: a raised-cosine pass 300 - 3000 Hz (50 Hz skirts), back to the time domain
        for (k, v) in w.iter_mut().enumerate() {
            let f = (if k < N / 2 {
                k as f64
            } else {
                k as f64 - N as f64
            } * self.bin_hz)
                .abs();
            let g = if (300.0..=3000.0).contains(&f) {
                1.0
            } else if (250.0..300.0).contains(&f) {
                0.5 - 0.5 * (PI * (f - 250.0) / 50.0).cos()
            } else if f > 3000.0 && f <= 3050.0 {
                0.5 + 0.5 * (PI * (f - 3000.0) / 50.0).cos()
            } else {
                0.0
            };
            *v = (*v * g as f32).conj();
        }
        fftx(&mut w);
        let mut ab: Vec<f32> = w.iter().map(|v| v.re.abs() / N as f32).collect();
        let k999 = (0.999 * N as f64) as usize;
        let mut r = Res {
            voice_peak: rank_f32(&mut ab, k999) as f64,
            off: mean,
            ..Res::default()
        };
        // the CTCSS tone: the strongest line in 60 - 260 Hz, 15 dB over the median of the 40 - 500 Hz bins away from it
        let p: Vec<f64> = (0..N / 2)
            .map(|k| a[k].norm_sqr() as f64 * 2.0 / (N as f64 * self.sw2))
            .collect();
        let k0 = (60.0 / self.bin_hz).ceil() as usize;
        let k1 = (260.0 / self.bin_hz).floor() as usize;
        let mut kp = k0;
        for k in k0..=k1 {
            if p[k] > p[kp] {
                kp = k;
            }
        }
        let mut nb = Vec::new();
        let mut k = (40.0 / self.bin_hz) as usize;
        while k <= (500.0 / self.bin_hz) as usize {
            if (k as i64 - kp as i64).abs() > 12 {
                nb.push(p[k]);
            }
            k += 3;
        }
        let med = median_f64(&nb).max(1e-30);
        let s: f64 = p[kp - 3..=kp + 3].iter().sum();
        if p[kp] > 30.0 * med && s > 0.0 {
            r.tone = (kp as f64 + parabola(p[kp - 1], p[kp], p[kp + 1])) * self.bin_hz;
            r.tone_dev = (2.0 * s).sqrt();
            let mut bd = 1e9;
            for &c in TONES.iter() {
                if (c - r.tone).abs() < bd {
                    bd = (c - r.tone).abs();
                    r.tone_near = c;
                }
            }
        }
        self.res = r;
        self.peak_max = self.peak_max.max(r.voice_peak);
        if r.voice_peak > 2500.0 {
            self.over25 += 1;
        }
        if r.voice_peak > 5000.0 {
            self.over5 += 1;
        }
        out.good((r.voice_peak / 100.0) as f32, r.off);
        let tn = if r.tone > 0.0 {
            (r.tone_near * 10.0).round() as i64
        } else {
            0
        };
        if tn != self.last_tone && (self.last_tone >= 0 || tn != 0) {
            if tn != 0 {
                out.row(
                    "CTCSS",
                    format!("{:.1} Hz", r.tone_near),
                    format!(
                        "{:.2} Hz measured ({:+.2} Hz from the standard tone), deviation {:.0} Hz = {:.0} % of 2.5 kHz",
                        r.tone,
                        r.tone - r.tone_near,
                        r.tone_dev,
                        100.0 * r.tone_dev / 2500.0
                    ),
                    r.tone_dev as f32,
                );
            } else {
                out.row("CTCSS", "gone", "no tone any more", 0.0);
            }
        }
        self.last_tone = tn;
        if r.voice_peak > 5000.0 {
            out.row(
                "Over-deviation",
                format!("{:.2} kHz", r.voice_peak / 1000.0),
                format!("voice peak {:.2} kHz, over 5.0 kHz", r.voice_peak / 1000.0),
                r.voice_peak as f32,
            );
        } else if r.voice_peak > 2500.0 && self.n_win.is_multiple_of(2) {
            out.row(
                "Over-deviation",
                format!("{:.2} kHz", r.voice_peak / 1000.0),
                format!(
                    "voice peak {:.2} kHz, over 2.5 kHz (12.5 kHz channel limit)",
                    r.voice_peak / 1000.0
                ),
                r.voice_peak as f32,
            );
        }
    }
}

impl Decoder for NfmDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        if 500.0 / self.bin_hz >= (N / 2) as f64 || 60.0 / self.bin_hz < 4.0 {
            return false;
        }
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
        self.n_win = 0;
        self.last_tone = -1;
        self.over25 = 0;
        self.over5 = 0;
        self.peak_max = 0.0;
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
        t.headline = format!(
            "voice peak {:.2} kHz, {}, carrier {:+.0} Hz",
            r.voice_peak / 1000.0,
            if r.tone > 0.0 {
                format!(
                    "CTCSS {:.1} Hz at {:.2} kHz",
                    r.tone_near,
                    r.tone_dev / 1000.0
                )
            } else {
                "no CTCSS tone".to_owned()
            },
            r.off
        );
        t.fact(
            "voice peak deviation",
            format!(
                "{:.2} kHz (300 - 3000 Hz, 99.9th percentile of the window; largest so far {:.2} kHz)",
                r.voice_peak / 1000.0,
                self.peak_max / 1000.0
            ),
        );
        t.fact(
            "over-deviation",
            format!(
                "{} windows over 2.5 kHz, {} over 5.0 kHz (of {})",
                self.over25, self.over5, self.n_win
            ),
        );
        if r.tone > 0.0 {
            t.fact(
                "CTCSS tone",
                format!(
                    "{:.2} Hz (nearest standard tone {:.1} Hz, error {:+.2} Hz)",
                    r.tone,
                    r.tone_near,
                    r.tone - r.tone_near
                ),
            );
            t.fact(
                "CTCSS deviation",
                format!(
                    "{:.0} Hz peak ({:.0} % of 2.5 kHz, {:.0} % of 5.0 kHz)",
                    r.tone_dev,
                    100.0 * r.tone_dev / 2500.0,
                    100.0 * r.tone_dev / 5000.0
                ),
            );
        } else {
            t.fact("CTCSS tone", "none seen (60 - 260 Hz)");
        }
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
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(NfmDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// An NFM carrier at `offset` Hz: "voice" (a sum of three tones in 300 - 3000 Hz with peak deviation `voice` Hz, the
/// sum's peak), a CTCSS tone of `ctcss` Hz (0: none) at `ctcss_dev` Hz, noise for a carrier to noise of `cnr` dB in `fs`.
pub fn nfm_gen(
    fs: f64,
    offset: f64,
    voice: f64,
    ctcss: f64,
    ctcss_dev: f64,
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
            let v = ((2.0 * PI * 700.0 * t).sin()
                + (2.0 * PI * 1130.0 * t).sin()
                + (2.0 * PI * 1790.0 * t).sin())
                / 3.0;
            let c = if ctcss > 0.0 {
                ctcss_dev * (2.0 * PI * ctcss * t).sin()
            } else {
                0.0
            };
            m.step(offset + voice * v + c, fs) + r.cnoise(sigma)
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    nfm_gen(RATE, 0.0, 2000.0, 88.5, 300.0, 30.0, 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn tone_and_voice() {
        let mut g = nfm_gen(RATE, -700.0, 2000.0, 127.3, 400.0, 30.0, 1);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 5.0) as usize, 4096);
        let ct = fact(&o, "CTCSS tone");
        assert!(ct.contains("nearest standard tone 127.3"), "{ct}");
        assert!((fact_num(&o, "CTCSS tone") - 127.3).abs() < 0.2, "{ct}");
        let d = fact_num(&o, "CTCSS deviation");
        assert!((d - 400.0).abs() < 25.0, "{d}");
        let v = fact_num(&o, "voice peak deviation");
        assert!(v > 1.75 && v < 2.1, "{v}");
        assert!((fact_num(&o, "carrier offset") + 700.0).abs() < 5.0);
        let ev = events(&o);
        assert_eq!(
            ev.iter().filter(|e| e.starts_with("CTCSS 127.3")).count(),
            1,
            "{ev:?}"
        );
        assert!(!ev.iter().any(|e| e.contains("Over-deviation")), "{ev:?}");
    }

    #[test]
    fn over_deviation_and_no_tone() {
        let mut g = nfm_gen(RATE, 0.0, 6000.0, 0.0, 0.0, 30.0, 2);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 5.0) as usize, 4096);
        assert_eq!(fact(&o, "CTCSS tone"), "none seen (60 - 260 Hz)");
        let ev = events(&o);
        assert!(ev.iter().any(|e| e.contains("over 5.0 kHz")), "{ev:?}");
        assert!(!ev.iter().any(|e| e.starts_with("CTCSS")), "{ev:?}");
    }

    #[test]
    fn every_standard_tone_at_low_deviation() {
        for (i, &tone) in TONES.iter().enumerate().step_by(7) {
            let mut g = nfm_gen(RATE, 0.0, 1500.0, tone, 250.0, 20.0, 10 + i as u64);
            let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 3.2) as usize, 4096);
            assert!(
                fact(&o, "CTCSS tone").contains(&format!("nearest standard tone {tone:.1}")),
                "{tone}: {}",
                fact(&o, "CTCSS tone")
            );
        }
    }

    #[test]
    fn blocks_and_robust() {
        let mut g = nfm_gen(RATE, 0.0, 2000.0, 100.0, 300.0, 25.0, 4);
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
