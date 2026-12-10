// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Speech-like SSB test signals (port of `synth.cpp`, deterministic):
//! voiced syllables on a pitch with vibrato and formants, fricative bursts,
//! word gaps, stations that talk and pause, drift and fading, and decoys
//! (ALE 8-FSK, RTTY, FT8, a carrier, AM). For the tests and the Demo of the
//! panel. It is not a model of real speech.

use super::{Cf, Side};
use std::f64::consts::PI;

const AR: f64 = 8000.0;

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng(seed
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
            .wrapping_add(0x123_4567))
    }
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn u(&mut self) -> f64 {
        (self.next() >> 11) as f64 / 9_007_199_254_740_992.0
    }
    fn g(&mut self) -> f64 {
        let (a, b) = (self.u() + 1e-12, self.u());
        (-2.0 * a.ln()).sqrt() * (2.0 * PI * b).cos()
    }
}

const VOWELS: [(f64, f64, f64); 6] = [
    (730.0, 1090.0, 2440.0),
    (270.0, 2290.0, 3010.0),
    (300.0, 870.0, 2240.0),
    (530.0, 1840.0, 2480.0),
    (660.0, 1720.0, 2410.0),
    (440.0, 1020.0, 2240.0),
];

fn gate(x: &mut [Cf], talk: f64, sil: f64, start: f64) {
    let period = talk + sil;
    for (k, v) in x.iter_mut().enumerate() {
        let tt = k as f64 / AR - start;
        let g = if tt >= 0.0 {
            let ph = tt % period;
            if ph < talk {
                (ph / 0.04).min((talk - ph) / 0.04).min(1.0)
            } else {
                0.0
            }
        } else {
            0.0
        };
        *v *= g as f32;
    }
}

/// Analytic audio (tones at +f) of a talking voice.
fn voice_analytic(seconds: f64, f0: f64, seed: u64, talk: f64, sil: f64, start: f64) -> Vec<Cf> {
    let n = (seconds * AR) as usize;
    let mut out = vec![Cf::new(0.0, 0.0); n];
    let mut r = Rng::new(seed);
    let (mut t, mut phase) = (0.0, 0.0);
    let (vib1, vib2) = (r.u() * 2.0 * PI, r.u() * 2.0 * PI);
    let mut i = 0;
    while i < n {
        let dur_s = 0.17 + 0.09 * r.u();
        let len = (n - i).min((dur_s * AR) as usize);
        let v = VOWELS[(r.next() % 6) as usize];
        let f0s = f0 * (0.9 + 0.2 * r.u());
        let voiced = r.u() < 0.85;
        let amp = 0.55 + 0.45 * r.u();
        let hmax = (2800.0 / f0s) as usize;
        let a: Vec<f64> = (0..=hmax)
            .map(|h| {
                let f = h as f64 * f0s;
                if h == 0 || !(300.0..=2700.0).contains(&f) {
                    return 0.0;
                }
                let lor = |c: f64, bw: f64| 1.0 / (1.0 + ((f - c) / bw).powi(2));
                (lor(v.0, 90.0) + 0.55 * lor(v.1, 130.0) + 0.3 * lor(v.2, 180.0))
                    * (300.0 / f).powf(1.3)
            })
            .collect();
        let mut ff = [0.0; 10];
        let mut fp = [0.0; 10];
        let mut fa = [1.0; 10];
        for q in 0..10 {
            ff[q] = 1800.0 + 900.0 * r.u();
            fp[q] = 2.0 * PI * r.u();
        }
        for k in 0..len {
            let x = k as f64 / len as f64;
            let env = amp * (PI * x).sin().powf(1.5);
            let tt = t + k as f64 / AR;
            let fi = f0s
                * (1.0
                    + 0.06 * (2.0 * PI * 0.8 * tt + vib1).sin()
                    + 0.025 * (2.0 * PI * 3.3 * tt + vib2).sin());
            phase += 2.0 * PI * fi / AR;
            let mut s = Cf::new(0.0, 0.0);
            if voiced {
                for (h, &ah) in a.iter().enumerate().filter(|(_, a)| **a != 0.0) {
                    let ph = h as f64 * phase;
                    s += Cf::new((ah * ph.cos()) as f32, (ah * ph.sin()) as f32);
                }
                s *= 0.6;
            } else {
                let tg = i as f64 / AR;
                for q in 0..10 {
                    if i & 63 == 0 {
                        fa[q] = 0.7 * fa[q] + 0.3 * r.g().abs();
                    }
                    let ph = 2.0 * PI * ff[q] * tg + fp[q];
                    s += Cf::new((fa[q] * ph.cos()) as f32, (fa[q] * ph.sin()) as f32);
                }
                s *= 0.12;
            }
            out[i] = s * env as f32;
            i += 1;
        }
        t += dur_s;
        if r.u() < 0.22 {
            let g = (n - i).min(((0.12 + 0.3 * r.u()) * AR) as usize);
            i += g;
            t += g as f64 / AR;
        }
    }
    if sil > 0.0 || start > 0.0 {
        gate(&mut out, talk, sil, start);
    }
    out
}

fn normalise(x: &mut [Cf]) {
    let (mut p, mut c) = (0.0, 0usize);
    for s in x.iter() {
        let e = f64::from(s.norm_sqr());
        if e > 1e-9 {
            p += e;
            c += 1;
        }
    }
    if c > 0 {
        let g = (1.0 / (p / c as f64).sqrt()) as f32;
        x.iter_mut().for_each(|s| *s *= g);
    }
}

fn fsk_tones(seconds: f64, baud: f64, tones: &[f64], seed: u64) -> Vec<Cf> {
    let n = (seconds * AR) as usize;
    let mut r = Rng::new(seed);
    let sym = ((AR / baud) as usize).max(1);
    let (mut ph, mut cur) = (0.0, 0);
    (0..n)
        .map(|i| {
            if i % sym == 0 {
                cur = (r.next() % tones.len() as u64) as usize;
            }
            ph += 2.0 * PI * tones[cur] / AR;
            Cf::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

/// What a test station sends.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StationKind {
    Voice,
    Ale8Fsk,
    Rtty,
    Ft8,
    Tone,
    Am,
}

/// One station of a test scene.
#[derive(Debug, Clone)]
pub struct Station {
    /// The dial (suppressed carrier) from the capture centre.
    pub offset_hz: f64,
    pub side: Side,
    pub f0: f64,
    pub gain: f64,
    pub drift_hz_per_sec: f64,
    pub fade_depth_db: f64,
    pub fade_rate_hz: f64,
    pub talk_sec: f64,
    pub silence_sec: f64,
    pub start_sec: f64,
    pub end_sec: f64,
    pub seed: u64,
    pub kind: StationKind,
}

impl Default for Station {
    fn default() -> Self {
        Station {
            offset_hz: 0.0,
            side: Side::Usb,
            f0: 120.0,
            gain: 1.0,
            drift_hz_per_sec: 0.0,
            fade_depth_db: 0.0,
            fade_rate_hz: 0.3,
            talk_sec: 8.0,
            silence_sec: 6.0,
            start_sec: 0.0,
            end_sec: 1e9,
            seed: 1,
            kind: StationKind::Voice,
        }
    }
}

/// `seconds` of IQ at `rate` centred on 0 with the stations and complex
/// white noise of the given power (linear, per sample).
pub fn make(rate: f64, seconds: f64, st: &[Station], noise_power: f64, seed: u64) -> Vec<Cf> {
    let n = (seconds * rate) as usize;
    let mut out = vec![Cf::new(0.0, 0.0); n];
    let l = ((rate / AR).round() as usize).max(1);
    let tpp = 24;
    let taps = tpp * l;
    let fc = 3900.0 / rate;
    let mut h: Vec<f64> = (0..taps)
        .map(|k| {
            let m = k as f64 - (taps - 1) as f64 / 2.0;
            let v = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            let d = (taps - 1) as f64;
            v * (0.42 - 0.5 * (2.0 * PI * k as f64 / d).cos()
                + 0.08 * (4.0 * PI * k as f64 / d).cos())
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v *= l as f64 / s);
    for st in st {
        let secs = seconds + 1.0;
        let mut a = match st.kind {
            StationKind::Voice => {
                let mut a = voice_analytic(
                    secs,
                    st.f0,
                    st.seed,
                    st.talk_sec,
                    st.silence_sec,
                    st.start_sec,
                );
                normalise(&mut a);
                a
            }
            StationKind::Ale8Fsk => fsk_tones(
                secs,
                125.0,
                &(0..8)
                    .map(|k| 750.0 + 250.0 * f64::from(k))
                    .collect::<Vec<_>>(),
                st.seed,
            ),
            StationKind::Rtty => fsk_tones(secs, 45.45, &[1500.0, 1670.0], st.seed),
            StationKind::Ft8 => fsk_tones(
                secs,
                6.25,
                &(0..8)
                    .map(|k| 1000.0 + 6.25 * f64::from(k))
                    .collect::<Vec<_>>(),
                st.seed,
            ),
            StationKind::Tone => vec![Cf::new(1.0, 0.0); (secs * AR) as usize],
            StationKind::Am => {
                let mut v = voice_analytic(secs, st.f0, st.seed, 1e9, 0.0, 0.0);
                normalise(&mut v);
                v.iter().map(|x| Cf::new(1.0 + 0.42 * x.re, 0.0)).collect()
            }
        };
        if matches!(
            st.kind,
            StationKind::Ale8Fsk | StationKind::Rtty | StationKind::Ft8
        ) {
            gate(&mut a, st.talk_sec, st.silence_sec, st.start_sec);
        }
        let mirror =
            st.side == Side::Lsb && matches!(st.kind, StationKind::Voice | StationKind::Ale8Fsk);
        let mut fr = Rng::new(st.seed.wrapping_mul(31).wrapping_add(5));
        let (fp1, fp2) = (fr.u() * 2.0 * PI, fr.u() * 2.0 * PI);
        let mut ph = 0.0;
        let dt = 1.0 / rate;
        let end = if st.end_sec >= 1e8 {
            n
        } else {
            ((st.end_sec * rate) as usize).min(n)
        };
        for (i, o) in out.iter_mut().enumerate().take(end) {
            let (phase, base) = (i % l, i / l);
            let mut s = Cf::new(0.0, 0.0);
            for k in 0..tpp.min(base + 1) {
                if let Some(&v) = a.get(base - k) {
                    s += v * h[phase + k * l] as f32;
                }
            }
            if mirror {
                s = s.conj();
            }
            let tt = i as f64 * dt;
            ph += 2.0 * PI * (st.offset_hz + st.drift_hz_per_sec * tt) * dt;
            let mut g = st.gain;
            if st.fade_depth_db > 0.0 {
                let f = 0.5
                    * ((2.0 * PI * st.fade_rate_hz * tt + fp1).sin()
                        + 0.6 * (2.0 * PI * st.fade_rate_hz * 2.3 * tt + fp2).sin())
                    / 1.3
                    + 0.5;
                g *= 10f64.powf(-st.fade_depth_db * (1.0 - f) / 20.0);
            }
            *o += s * Cf::new((g * ph.cos()) as f32, (g * ph.sin()) as f32);
        }
    }
    let mut nr = Rng::new(seed);
    let sg = (noise_power / 2.0).sqrt();
    for o in &mut out {
        *o += Cf::new((nr.g() * sg) as f32, (nr.g() * sg) as f32);
    }
    out
}

/// The scene of the Demo: a capture (centre 14.200 MHz) with a QSO of two
/// stations on one frequency, an LSB station that drifts, a net of four
/// voices that ends early, a single call, a weak station and decoys.
pub struct Demo {
    pub rate: f64,
    pub centre_hz: f64,
    pub noise_power: f64,
    pub stations: Vec<Station>,
}

pub fn demo(rate: f64) -> Demo {
    let v =
        |off: f64, side: Side, f0: f64, seed: u64, talk: f64, sil: f64, start: f64, gain: f64| {
            Station {
                offset_hz: off,
                side,
                f0,
                seed,
                talk_sec: talk,
                silence_sec: sil,
                start_sec: start,
                gain,
                ..Station::default()
            }
        };
    // the offsets fit a 48 kHz capture too
    let mut st = vec![
        Station {
            fade_depth_db: 8.0,
            ..v(12000.0, Side::Usb, 115.0, 11, 9.0, 11.0, 0.0, 0.45)
        },
        Station {
            fade_depth_db: 8.0,
            fade_rate_hz: 0.4,
            ..v(12055.0, Side::Usb, 190.0, 12, 9.0, 11.0, 10.0, 0.40)
        },
        Station {
            drift_hz_per_sec: 1.5,
            ..v(-18000.0, Side::Lsb, 135.0, 13, 12.0, 6.0, 3.0, 0.55)
        },
    ];
    for (k, p) in [105.0, 160.0, 210.0, 135.0].into_iter().enumerate() {
        st.push(Station {
            end_sec: 55.0,
            ..v(
                3000.0 + 15.0 * k as f64,
                Side::Usb,
                p,
                20 + k as u64,
                3.0,
                9.0,
                3.0 * k as f64,
                0.35,
            )
        });
    }
    st.push(Station {
        end_sec: 30.0,
        ..v(-10000.0, Side::Usb, 125.0, 31, 7.0, 99.0, 18.0, 0.5)
    });
    st.push(Station {
        kind: StationKind::Ale8Fsk,
        offset_hz: 19000.0,
        seed: 41,
        gain: 0.35,
        talk_sec: 10.0,
        silence_sec: 3.0,
        ..Station::default()
    });
    st.push(Station {
        kind: StationKind::Rtty,
        offset_hz: -4000.0,
        seed: 43,
        gain: 0.3,
        talk_sec: 10.0,
        silence_sec: 3.0,
        ..Station::default()
    });
    Demo {
        rate,
        centre_hz: 14.2e6,
        noise_power: 0.05,
        stations: st,
    }
}
