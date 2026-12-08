// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSB transmitter test meter (port of `core/src/x40/x40_ssbtest.cpp`). Tune the transmitter's dial frequency while it
//! sends one or two test tones. Windows of 2^15 samples at the 12 ksps working rate (about 2.7 s), four-term
//! Blackman-Harris. The sideband is the side with the tones. One tone (100 - 3500 Hz): carrier leak, opposite sideband,
//! harmonics 2 - 5, in dB under the tone. Two tones within 10 dB: IMD3, IMD5, IMD7 (worst of each pair) under the weaker
//! tone and under PEP (6.02 dB more), carrier and opposite sideband. A product under the noise is "under -X dB". The
//! carrier position is the leak when it stands 6 dB over the noise, else the tuned frequency.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("ssb_test");
pub const RATE: f64 = 12_000.0;

const WORK: f64 = 12_000.0;
const CUT: f64 = 4_200.0;
const N: usize = 1 << 15;

#[derive(Clone, Copy, Default)]
struct Lv {
    db: f64,
    under: bool,
}

const ABSENT: Lv = Lv {
    db: 99.0,
    under: true,
};

#[derive(Clone, Default)]
struct Res {
    kind: u8,
    usb: bool,
    carrier_found: bool,
    f1: f64,
    f2: f64,
    d_level: f64,
    floor_db: f64,
    carrier: Lv,
    opp: Lv,
    h: [Lv; 4],
    im: [Lv; 3],
}

fn lvl(v: Lv, pep: f64) -> String {
    if v.under {
        format!("under -{:.0} dB", v.db + pep)
    } else {
        format!("-{:.1} dB", v.db + pep)
    }
}

#[derive(Default)]
pub struct SsbTestDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    skip: usize,
    n_win: u32,
    last_kind: i32,
    have: bool,
    win: Vec<f32>,
    buf: Vec<C32>,
    res: Res,
}

impl SsbTestDec {
    pub fn new() -> Self {
        SsbTestDec::default()
    }
    fn window(&mut self, out: &mut Sink) {
        self.have = true;
        self.n_win += 1;
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f64> = a.iter().map(|v| v.norm_sqr() as f64).collect();
        let n = N as i64;
        let bh = self.bin_hz;
        let bin = |hz: f64| (((hz / bh).round() as i64) % n + n) % n;
        let at = |k: i64| p[((k % n + n) % n) as usize];
        let peak_at = |hz: f64, tol: f64| -> (f64, f64) {
            let k0 = bin(hz);
            let w = ((tol / bh).round() as i64).max(2);
            let (mut best, mut kb) = (0.0, k0);
            for d in -w..=w {
                let k = (k0 + d + n) % n;
                if at(k) > best {
                    best = at(k);
                    kb = k;
                }
            }
            let where_ = if kb < n / 2 { kb } else { kb - n } as f64 * bh;
            let sum: f64 = (-3..=3).map(|d| at(kb + d)).sum();
            (sum, where_)
        };
        let mut nb = Vec::new();
        let mut f = 200.0;
        while f < 3800.0 {
            nb.push(at(bin(f)));
            nb.push(at(bin(-f)));
            f += 7.3;
        }
        let m = nb.len() / 2;
        nb.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let noise = nb[m].max(1e-30) / 0.693;
        let noise7 = noise * 7.0;
        // tones: local maxima within 100 - 3500 Hz on either side, 25 dB over the noise
        let mut peaks: Vec<(f64, f64)> = Vec::new();
        let (mut side_up, mut side_dn) = (0.0, 0.0);
        for k in 3..(n / 2 - 3) {
            let fu = k as f64 * bh;
            if fu > 3500.0 {
                break;
            }
            if fu < 100.0 {
                continue;
            }
            for sgn in [1i64, -1] {
                let kk = if sgn > 0 { k } else { n - k };
                let v = at(kk);
                if v < 316.0 * noise {
                    continue;
                }
                if (-4..=4).any(|d| d != 0 && at(kk + d) > v) {
                    continue;
                }
                let sum: f64 = (-3..=3).map(|d| at(kk + d)).sum();
                peaks.push((sgn as f64 * fu, 10.0 * sum.log10()));
                if sgn > 0 {
                    side_up += sum;
                } else {
                    side_dn += sum;
                }
            }
        }
        let mut r = Res {
            usb: side_up >= side_dn,
            ..Default::default()
        };
        let mut side: Vec<(f64, f64)> =
            peaks.into_iter().filter(|t| (t.0 > 0.0) == r.usb).collect();
        side.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut strong: Vec<(f64, f64)> = Vec::new();
        for t in &side {
            if t.1 > side[0].1 - 30.0
                && !(!strong.is_empty() && (t.0.abs() - strong[0].0.abs()).abs() < 40.0)
            {
                strong.push(*t);
            }
        }
        if strong.is_empty() {
            self.res = Res::default();
            self.finish(0, out);
            return;
        }
        let t1 = strong[0];
        let mut t2 = t1;
        let mut n_tones = 1;
        for s in &strong[1..] {
            if s.1 > t1.1 - 10.0 && (s.0.abs() - t1.0.abs()).abs() > 40.0 {
                t2 = *s;
                n_tones = 2;
                break;
            }
        }
        let (cl, fc_where) = peak_at(0.0, 60.0);
        r.carrier_found = cl > noise7 * 4.0;
        let fc = if r.carrier_found { fc_where } else { 0.0 };
        let reference = 10f64.powf(t1.1 / 10.0);
        r.floor_db = 10.0 * (reference / noise7).log10();
        let level = |hz: f64, ref_pow: f64| -> Lv {
            let pw = peak_at(hz, 2.5).0;
            let under = pw < noise7 * 4.0;
            let used = if under { noise7 * 4.0 } else { pw };
            Lv {
                db: 10.0 * (ref_pow / used).log10(),
                under,
            }
        };
        r.carrier = level(fc, reference);
        let sgn = if r.usb { 1.0 } else { -1.0 };
        let absf = |aud: f64| fc + sgn * aud;
        if n_tones == 1 {
            r.kind = 1;
            r.f1 = (t1.0 - fc).abs();
            r.opp = level(fc - sgn * r.f1, reference);
            for i in 0..4 {
                let af = (i + 2) as f64 * r.f1;
                r.h[i] = if af < 3900.0 {
                    level(absf(af), reference)
                } else {
                    ABSENT
                };
            }
        } else {
            r.kind = 2;
            let f1 = (t1.0 - fc).abs();
            let f2 = (t2.0 - fc).abs();
            r.f1 = f1.min(f2);
            r.f2 = f1.max(f2);
            r.d_level = (t1.1 - t2.1).abs();
            let (lo, hi) = (r.f1, r.f2);
            let weak = 10f64.powf(t1.1.min(t2.1) / 10.0);
            let prod = [
                [2.0 * lo - hi, 2.0 * hi - lo],
                [3.0 * lo - 2.0 * hi, 3.0 * hi - 2.0 * lo],
                [4.0 * lo - 3.0 * hi, 4.0 * hi - 3.0 * lo],
            ];
            for i in 0..3 {
                let mut worst: Option<Lv> = None;
                for &af in &prod[i] {
                    if !(30.0..=3900.0).contains(&af) {
                        continue;
                    }
                    let v = level(absf(af), weak);
                    if worst.is_none_or(|w| v.db < w.db) {
                        worst = Some(v);
                    }
                }
                r.im[i] = worst.unwrap_or(ABSENT);
            }
            r.opp = level(fc - sgn * lo, weak);
            r.carrier = level(fc, weak);
        }
        let kind = r.kind;
        self.res = r;
        self.finish(kind, out);
    }
    fn finish(&mut self, kind: u8, out: &mut Sink) {
        if kind == 0 {
            out.energy();
            return;
        }
        out.good(0.0, 0.0);
        if kind as i32 != self.last_kind || self.n_win % 4 == 1 {
            self.last_kind = kind as i32;
            let r = &self.res;
            if kind == 1 {
                out.row(
                    "One tone",
                    format!("{:.0} Hz", r.f1),
                    format!(
                        "carrier {}, opposite sideband {}, harmonics {} {} {} {}",
                        lvl(r.carrier, 0.0),
                        lvl(r.opp, 0.0),
                        lvl(r.h[0], 0.0),
                        lvl(r.h[1], 0.0),
                        lvl(r.h[2], 0.0),
                        lvl(r.h[3], 0.0)
                    ),
                    0.0,
                );
            } else {
                out.row(
                    "Two tones",
                    format!("{:.0} + {:.0} Hz", r.f1, r.f2),
                    format!(
                        "IMD3 {}, IMD5 {}, IMD7 {} under one tone (PEP: {}, {}, {}); carrier {}",
                        lvl(r.im[0], 0.0),
                        lvl(r.im[1], 0.0),
                        lvl(r.im[2], 0.0),
                        lvl(r.im[0], 6.02),
                        lvl(r.im[1], 6.02),
                        lvl(r.im[2], 6.02),
                        lvl(r.carrier, 0.0)
                    ),
                    0.0,
                );
            }
        }
    }
}

impl Decoder for SsbTestDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / N as f64;
        self.win = (0..N)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / N as f64;
                (0.35875 - 0.48829 * a.cos() + 0.14128 * (2.0 * a).cos()
                    - 0.01168 * (3.0 * a).cos()) as f32
            })
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.2 * self.rate) as usize;
        self.have = false;
        self.res = Res::default();
        self.n_win = 0;
        self.last_kind = -1;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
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
        if r.kind == 0 {
            t.headline = "no clean test tone (one tone, or two tones within 10 dB, 100 - 3500 Hz from the carrier)".into();
            return;
        }
        let sb = if r.usb { "USB" } else { "LSB" };
        t.headline = if r.kind == 1 {
            format!(
                "one tone {:.0} Hz ({sb}): carrier {}, opposite sideband {}, 2nd harmonic {}",
                r.f1,
                lvl(r.carrier, 0.0),
                lvl(r.opp, 0.0),
                lvl(r.h[0], 0.0)
            )
        } else {
            format!(
                "two tones {:.0} and {:.0} Hz ({sb}): IMD3 {}, IMD5 {}, IMD7 {} under one tone",
                r.f1,
                r.f2,
                lvl(r.im[0], 0.0),
                lvl(r.im[1], 0.0),
                lvl(r.im[2], 0.0)
            )
        };
        t.fact(
            "sideband",
            if r.usb {
                "upper (the tones are above the carrier)"
            } else {
                "lower (the tones are below the carrier)"
            },
        );
        t.fact(
            "tone",
            if r.kind == 1 {
                format!("{:.1} Hz", r.f1)
            } else {
                format!(
                    "{:.1} Hz and {:.1} Hz ({:.1} dB apart in level)",
                    r.f1, r.f2, r.d_level
                )
            },
        );
        t.fact(
            "carrier leak",
            lvl(r.carrier, 0.0)
                + if r.carrier_found {
                    ""
                } else {
                    " (carrier assumed at the tuned frequency)"
                },
        );
        t.fact("opposite sideband", lvl(r.opp, 0.0));
        if r.kind == 1 {
            for i in 0..4 {
                t.fact(
                    &format!("harmonic {} of the audio tone", i + 2),
                    lvl(r.h[i], 0.0),
                );
            }
        } else {
            for (i, nm) in ["IMD3", "IMD5", "IMD7"].iter().enumerate() {
                t.fact(
                    nm,
                    format!(
                        "{} under one tone, {} under PEP (worst of the two products)",
                        lvl(r.im[i], 0.0),
                        lvl(r.im[i], 6.02)
                    ),
                );
            }
        }
        t.fact(
            "measurement floor",
            format!("{:.0} dB under the tone", r.floor_db),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(SsbTestDec::new()),
    ))
}

/// Tones (Hz from the dial, dB re the main tone) plus noise of the given power per sample.
pub fn scene(fs: f64, seconds: f64, tones: &[(f64, f64)], noise: f64, seed: u64) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let sg = (noise / 2.0).sqrt();
    let amps: Vec<f64> = tones.iter().map(|t| 10f64.powf(t.1 / 20.0)).collect();
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut v = r.cnoise(sg);
            for (k, &(hz, _)) in tones.iter().enumerate() {
                let p = 2.0 * PI * hz * t;
                v += C32::new((amps[k] * p.cos()) as f32, (amps[k] * p.sin()) as f32);
            }
            v
        })
        .collect()
}

/// Noise power per sample for a tone of amplitude 1 at `cnr` dB over the noise in `bw` Hz.
pub fn noise_for(cnr: f64, bw: f64, fs: f64) -> f64 {
    10f64.powf(-cnr / 10.0) * fs / bw
}

pub fn generator() -> Box<dyn Generator> {
    // two tones 1000 / 1700 Hz with -31 dB IMD3 products and a -48 dB carrier (whole cycles in 6 s)
    let x = scene(
        RATE,
        6.0,
        &[
            (0.0, -48.0),
            (1000.0, 0.0),
            (1700.0, 0.0),
            (300.0, -31.0),
            (2400.0, -34.0),
        ],
        0.0,
        1,
    );
    Box::new(LoopGen::new(
        ID,
        x,
        (noise_for(80.0, 3000.0, RATE) / 2.0).sqrt(),
        1,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    /// "-31.0 dB" or "under -70 dB": the number and whether it is a floor.
    fn lv(s: &str) -> (f64, bool) {
        if let Some(r) = s.strip_prefix("under -") {
            return (r.split(' ').next().unwrap().parse().unwrap(), true);
        }
        (
            s.trim_start_matches('-')
                .split(' ')
                .next()
                .unwrap()
                .parse()
                .unwrap_or(-1.0),
            false,
        )
    }

    #[test]
    fn one_and_two_tones() {
        for usb in [true, false] {
            let sg = if usb { 1.0 } else { -1.0 };
            let d = if usb { 35.0 } else { -20.0 };
            let nz = noise_for(95.0, 3000.0, RATE);
            let x = scene(
                RATE,
                10.0,
                &[
                    (d, -50.0),
                    (d + sg * 1000.0, 0.0),
                    (d - sg * 1000.0, -55.0),
                    (d + sg * 2000.0, -60.0),
                    (d + sg * 3000.0, -58.0),
                ],
                nz,
                4,
            );
            let o = run(receiver().as_mut(), &x, 4096);
            let (v, u) = lv(&fact(&o, "carrier leak"));
            assert!(!u && (v - 50.0).abs() < 1.5, "{}", fact(&o, "carrier leak"));
            assert!((lv(&fact(&o, "opposite sideband")).0 - 55.0).abs() < 1.5);
            assert!((lv(&fact(&o, "harmonic 2 of the audio tone")).0 - 60.0).abs() < 1.5);
            assert!((lv(&fact(&o, "harmonic 3 of the audio tone")).0 - 58.0).abs() < 1.5);
            assert!(fact(&o, "sideband").starts_with(if usb { "upper" } else { "lower" }));
            assert!(
                status_text(&o).starts_with("one tone 1000 Hz"),
                "{}",
                status_text(&o)
            );

            let x = scene(
                RATE,
                10.0,
                &[
                    (d, -48.0),
                    (d + sg * 1000.0, 0.0),
                    (d + sg * 1700.0, 0.0),
                    (d + sg * 300.0, -31.0),
                    (d + sg * 2400.0, -34.0),
                    (d + sg * 3100.0, -47.0),
                    (d - sg * 1000.0, -52.0),
                ],
                nz,
                5,
            );
            let o = run(receiver().as_mut(), &x, 4096);
            let (v, u) = lv(&fact(&o, "IMD3"));
            assert!(!u && (v - 31.0).abs() < 1.5, "{}", fact(&o, "IMD3"));
            assert!(
                fact(&o, "IMD3").contains("-37.0 dB under PEP")
                    || fact(&o, "IMD3").contains("-36.9")
                    || fact(&o, "IMD3").contains("-37.1"),
                "{}",
                fact(&o, "IMD3")
            );
            let (v, u) = lv(&fact(&o, "IMD5"));
            assert!(!u && (v - 47.0).abs() < 1.5);
            assert!(lv(&fact(&o, "IMD7")).1);
            assert!((lv(&fact(&o, "carrier leak")).0 - 48.0).abs() < 1.5);
            assert!((lv(&fact(&o, "opposite sideband")).0 - 52.0).abs() < 1.5);
            assert!(status_text(&o).starts_with("two tones 1000 and 1700 Hz"));
        }
    }

    #[test]
    fn noise_floor_and_no_tone() {
        // 70 dB tone to noise in 3 kHz still reads a -50 dB harmonic
        let x = scene(
            RATE,
            10.0,
            &[(1000.0, 0.0), (2000.0, -50.0)],
            noise_for(70.0, 3000.0, RATE),
            7,
        );
        let (v, u) = lv(&fact(
            &run(receiver().as_mut(), &x, 4096),
            "harmonic 2 of the audio tone",
        ));
        assert!(!u && (v - 50.0).abs() < 1.5);
        let x = scene(RATE, 10.0, &[], 1.0, 3);
        assert!(run(receiver().as_mut(), &x, 4096).text.is_empty());
        let x = scene(RATE, 10.0, &[(5.0, 0.0)], noise_for(60.0, 3000.0, RATE), 3);
        assert!(run(receiver().as_mut(), &x, 4096).text.is_empty());
    }

    #[test]
    fn blocks_robust() {
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 7.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&a), events(&b));
        assert!(fact(&a, "IMD3").starts_with("-31"), "{}", fact(&a, "IMD3"));
        robustness(receiver(), RATE);
    }
}
