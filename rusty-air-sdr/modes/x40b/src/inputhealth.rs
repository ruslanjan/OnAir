// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SDR input health meter (port of `core/src/x40/x40_inputhealth.cpp`). Once a second, from the samples as they arrive:
//! RMS and peak level in dB re full scale (±1.0 per component), crest factor, clipping (ppm of samples within 1.5 % of
//! full scale), the DC offset, and the IQ gain and phase mismatch read blind from the second-order statistics with the
//! image rejection they cause; a verdict (too low, good, high, overload). The blind IQ reading assumes the signals are
//! spread over both sides of the centre. In this port the samples reach the meter after the engine's resampler, so a
//! narrow resampled channel shows the level of that channel, not of the whole radio band.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("input_health");
pub const RATE: f64 = 250_000.0;

const BLOCK_SEC: f64 = 1.0;

#[derive(Clone, Default)]
struct Res {
    rms_db: f64,
    peak_db: f64,
    clip_ppm: f64,
    dc_i: f64,
    dc_q: f64,
    dc_pct: f64,
    dc_rel: f64,
    gain_db: f64,
    phase_deg: f64,
    irr: f64,
}

#[derive(Default)]
pub struct InputHealthDec {
    block_n: usize,
    n: usize,
    si: f64,
    sq: f64,
    sii: f64,
    sqq: f64,
    siq: f64,
    pk: f64,
    clip: usize,
    t: f64,
    last_clip_row: f64,
    have: bool,
    verdict: i32,
    res: Res,
}

fn verdict_text(v: i32) -> &'static str {
    match v {
        0 => "level too low: the radio's own noise floor is not reached, raise the gain",
        1 => "level good",
        2 => "level high: little headroom for a strong signal, consider lowering the gain",
        3 => "overload: samples at full scale, lower the gain",
        _ => "-",
    }
}

impl InputHealthDec {
    pub fn new() -> Self {
        InputHealthDec::default()
    }
    fn block(&mut self, out: &mut Sink) {
        let n = self.n as f64;
        let mi = self.si / n;
        let mq = self.sq / n;
        let pi = self.sii / n - mi * mi;
        let pq = self.sqq / n - mq * mq;
        let ciq = self.siq / n - mi * mq;
        let ptot = self.sii / n + self.sqq / n;
        let rho = (ciq / (pi * pq).max(1e-30).sqrt()).clamp(-1.0, 1.0);
        let e = (pi / pq.max(1e-30)).sqrt() - 1.0;
        let p = rho.asin();
        let r = Res {
            rms_db: 10.0 * ptot.max(1e-20).log10(),
            peak_db: 20.0 * self.pk.max(1e-10).log10(),
            clip_ppm: 1e6 * self.clip as f64 / n,
            dc_i: mi,
            dc_q: mq,
            dc_pct: 100.0 * mi.hypot(mq),
            dc_rel: 10.0 * ((mi * mi + mq * mq).max(1e-20) / ptot.max(1e-20)).log10(),
            gain_db: 10.0 * (pq.max(1e-20) / pi.max(1e-20)).log10(),
            phase_deg: p.to_degrees(),
            irr: -10.0 * ((e * e + p * p) / 4.0).max(1e-12).log10(),
        };
        self.have = true;
        self.t += BLOCK_SEC;
        let v = if r.clip_ppm > 100.0 {
            3
        } else if r.rms_db > -10.0 {
            2
        } else if r.rms_db < -50.0 {
            0
        } else {
            1
        };
        if v != self.verdict {
            self.verdict = v;
            out.row(
                "Verdict",
                ["low", "good", "high", "overload"][v as usize],
                verdict_text(v),
                r.rms_db as f32,
            );
        }
        if r.clip_ppm > 100.0 && self.t - self.last_clip_row >= 10.0 {
            self.last_clip_row = self.t;
            out.row(
                "Clipping",
                format!("{:.0} ppm", r.clip_ppm),
                format!("peak {:.1} dBFS, RMS {:.1} dBFS", r.peak_db, r.rms_db),
                r.rms_db as f32,
            );
        }
        if v == 3 {
            out.bad();
        } else {
            out.good(-r.rms_db as f32, 0.0);
        }
        self.res = r;
        self.n = 0;
        self.si = 0.0;
        self.sq = 0.0;
        self.sii = 0.0;
        self.sqq = 0.0;
        self.siq = 0.0;
        self.pk = 0.0;
        self.clip = 0;
    }
}

impl Decoder for InputHealthDec {
    fn configure(&mut self, fs: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.block_n = ((BLOCK_SEC * fs) as usize).max(1);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.n = 0;
        self.si = 0.0;
        self.sq = 0.0;
        self.sii = 0.0;
        self.sqq = 0.0;
        self.siq = 0.0;
        self.pk = 0.0;
        self.clip = 0;
        self.have = false;
        self.verdict = -1;
        self.res = Res::default();
        self.t = 0.0;
        self.last_clip_row = -1e9;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for v in x {
            let (a, b) = (v.re as f64, v.im as f64);
            self.si += a;
            self.sq += b;
            self.sii += a * a;
            self.sqq += b * b;
            self.siq += a * b;
            let m = a.abs().max(b.abs());
            self.pk = self.pk.max(m);
            if m >= 0.985 {
                self.clip += 1;
            }
            self.n += 1;
            if self.n >= self.block_n {
                self.block(out);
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
            "RMS {:.1} dBFS, peak {:.1} dBFS, clipping {:.0} ppm, DC {:.2} %, IQ image {}",
            r.rms_db,
            r.peak_db,
            r.clip_ppm,
            r.dc_pct,
            if r.irr > 60.0 {
                ">60 dB down".to_owned()
            } else {
                format!("{:.0} dB down", r.irr)
            }
        );
        t.fact("level (RMS)", format!("{:.1} dB re full scale", r.rms_db));
        t.fact(
            "peak",
            format!(
                "{:.1} dB re full scale (crest factor {:.1} dB)",
                r.peak_db,
                r.peak_db - r.rms_db
            ),
        );
        t.fact(
            "clipping",
            format!(
                "{:.0} ppm of the samples within 1.5 % of full scale{}",
                r.clip_ppm,
                if r.clip_ppm > 100.0 {
                    " : overload, lower the gain"
                } else {
                    ""
                }
            ),
        );
        t.fact(
            "DC offset",
            format!(
                "I {:+.3} %, Q {:+.3} % of full scale ({:.1} dB under the RMS level)",
                r.dc_i * 100.0,
                r.dc_q * 100.0,
                -r.dc_rel
            ),
        );
        t.fact(
            "IQ gain mismatch (Q against I)",
            format!("{:+.2} dB", r.gain_db),
        );
        t.fact("IQ phase error", format!("{:+.2} degrees", r.phase_deg));
        t.fact(
            "image rejection (from the mismatch)",
            if r.irr > 80.0 {
                "above 80 dB".to_owned()
            } else {
                format!("{:.0} dB", r.irr)
            },
        );
        t.fact("verdict", verdict_text(self.verdict));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(InputHealthDec::new()),
    ))
}

/// Complex noise of RMS `rms` (per sample, both components) through an IQ mismatch (gain dB of Q against I, phase
/// degrees) with a DC offset, optionally clipped at ±1.
pub fn input(
    fs: f64,
    seconds: f64,
    rms: f64,
    gain_db: f64,
    phase_deg: f64,
    dc: (f64, f64),
    seed: u64,
) -> Vec<C32> {
    let mut r = Rng::new(seed);
    let g = 10f64.powf(gain_db / 20.0);
    let ph = phase_deg.to_radians();
    let s = rms / 2f64.sqrt();
    (0..(fs * seconds) as usize)
        .map(|_| {
            let (a, b) = (s * r.gauss(), s * r.gauss());
            let i = a;
            let q = g * (b * ph.cos() + a * ph.sin());
            C32::new(
                (i + dc.0).clamp(-1.0, 1.0) as f32,
                (q + dc.1).clamp(-1.0, 1.0) as f32,
            )
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let x = input(RATE, 2.0, 0.05, 0.5, 2.0, (0.003, -0.002), 1);
    Box::new(LoopGen::new(ID, x, 0.0, 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    #[test]
    fn level_dc_mismatch() {
        let x = input(RATE, 3.0, 0.05, 0.5, 2.0, (0.01, -0.005), 1);
        let o = run(receiver().as_mut(), &x, 4096);
        assert!(
            (fact_num(&o, "level (RMS)") - 20.0 * 0.05f64.log10() - 0.25).abs() < 0.6,
            "{}",
            fact(&o, "level (RMS)")
        );
        assert!((fact_num(&o, "IQ gain mismatch (Q against I)") - 0.5).abs() < 0.05);
        assert!(
            (fact_num(&o, "IQ phase error") - 2.0).abs() < 0.2,
            "{}",
            fact(&o, "IQ phase error")
        );
        let dc = fact(&o, "DC offset");
        assert!(
            dc.starts_with("I +1.00") && (dc.contains("Q -0.50") || dc.contains("Q -0.49")),
            "{dc}"
        );
        assert!(dc.contains("(13."), "{dc}");
        // image rejection of 0.5 dB / 2 degrees is about 29.6 dB
        let irr = fact_num(&o, "image rejection (from the mismatch)");
        assert!((irr - 29.6).abs() < 1.5, "{irr}");
        assert_eq!(fact(&o, "verdict"), "level good");
    }

    #[test]
    fn verdicts_and_clipping() {
        let o = run(
            receiver().as_mut(),
            &input(RATE, 2.0, 0.001, 0.0, 0.0, (0.0, 0.0), 2),
            4096,
        );
        assert!(fact(&o, "verdict").starts_with("level too low"));
        let o = run(
            receiver().as_mut(),
            &input(RATE, 2.0, 0.6, 0.0, 0.0, (0.0, 0.0), 3),
            4096,
        );
        assert!(fact(&o, "verdict").starts_with("overload"));
        let ev = events(&o);
        assert!(ev.iter().any(|e| e.starts_with("Clipping")), "{ev:?}");
        let o = run(
            receiver().as_mut(),
            &input(RATE, 2.0, 0.33, 0.0, 0.0, (0.0, 0.0), 4),
            4096,
        );
        assert!(
            fact(&o, "verdict").starts_with("level high"),
            "{}",
            fact(&o, "verdict")
        );
    }

    #[test]
    fn blocks_robust() {
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 3.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a).len(), 1);
        robustness(receiver(), RATE);
    }
}
