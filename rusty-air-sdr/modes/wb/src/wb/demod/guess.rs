// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modulation guess.

use super::*;

/// A modulation guess with the reasons.
#[derive(Clone, Debug, Default)]
pub struct Guess {
    pub kind: Option<Kind>,
    pub confidence: f64,
    pub why: String,
}

/// Guess the modulation of the baseband `x` (rate `rate`, the signal at DC,
/// occupied width `obw`) at symbol rate `baud` (if known). `band_snr`: the
/// linear SNR in 1.2 `obw` (for the envelope test); `es_snr_db`: the spectral
/// top over the floor (about Es / N0 of a root-raised-cosine carrier, for C42).
///
/// Constant envelope: FM family (2-FSK, 4-FSK, MSK from the deviation). Else
/// ASK when the symbol amplitudes have a level near zero, else BPSK / QPSK /
/// 8PSK from the strongest line of x^2, x^4, x^8, and QPSK against 16-QAM from
/// the fourth-order cumulant C42 (-1 for QPSK, -0.68 for 16-QAM). Without a
/// symbol rate: CW (a narrow line), FM, AM.
pub fn guess(
    x: &[Complex32],
    rate: f64,
    obw: f64,
    band_snr: f64,
    es_snr_db: f64,
    baud: Option<f64>,
) -> Guess {
    let n = x.len();
    if n < 1024 || !(rate > 0.0) {
        return Guess {
            why: "too short".into(),
            ..Guess::default()
        };
    }
    // the envelope over the band only (a low-pass at the occupied width)
    let fc = (0.6 * obw / rate).clamp(0.01, 0.45);
    let y = filter_c(
        &x[..n.min(1 << 18)],
        &rusty_air_sdr_dsp::fir::lowpass_taps(fc as f32, (fc * 0.5) as f32),
    );
    let y = &y[y.len() / 16..y.len() - y.len() / 16];
    let a: Vec<f64> = y.iter().map(|v| v.norm() as f64).collect();
    let am = a.iter().sum::<f64>() / a.len() as f64;
    let cv =
        (a.iter().map(|v| (v - am).powi(2)).sum::<f64>() / a.len() as f64).sqrt() / am.max(1e-20);
    // the noise alone makes the envelope move: about 1 / sqrt(2 snr)
    let cv_noise = (1.0 / (2.0 * band_snr.max(1e-3))).sqrt();
    let snr = 10f64.powf(es_snr_db / 10.0).max(1e-3);
    let constant = cv < 0.12 + 1.2 * cv_noise;
    let Some(baud) = baud.filter(|b| b.is_finite() && *b > 0.0 && rate / b >= 3.5) else {
        let (_, carrier) = mth_power_cfo(x, rate, 1, true);
        return if obw < rate / 200.0 && constant {
            Guess {
                kind: Some(Kind::Cw),
                confidence: 0.6,
                why: "a narrow steady line".into(),
            }
        } else if constant {
            Guess {
                kind: Some(Kind::Fm),
                confidence: 0.4,
                why: format!("constant envelope (cv {cv:.2}), no symbol rate"),
            }
        } else if carrier > 30.0 {
            Guess {
                kind: Some(Kind::Am),
                confidence: 0.4,
                why: format!("a carrier line {carrier:.0} dB and a moving envelope"),
            }
        } else {
            Guess {
                kind: None,
                confidence: 0.0,
                why: format!("no symbol rate, envelope cv {cv:.2}"),
            }
        };
    };
    if constant {
        // FM family: the levels of the frequency at the symbol instants
        let mut p = DemodParams {
            kind: Kind::Fsk2,
            baud,
            bw_hz: obw * 1.2,
            ..DemodParams::default()
        };
        let r2 = demodulate(x, rate, &p);
        p.kind = Kind::Fsk4;
        let r4 = demodulate(x, rate, &p);
        if !r2.ok {
            return Guess {
                kind: Some(Kind::Fsk2),
                confidence: 0.3,
                why: "constant envelope".into(),
            };
        }
        // 4 levels: the 4-level fit is much tighter than the 2-level one, and the levels are evenly spread
        let even = r4.ok && {
            let c = &r4.levels;
            let (d1, d2, d3) = (c[1] - c[0], c[2] - c[1], c[3] - c[2]);
            let mean = (d1 + d2 + d3) / 3.0;
            [d1, d2, d3].iter().all(|d| (d - mean).abs() < 0.35 * mean)
        };
        if even && r4.snr_db > r2.snr_db + 3.0 {
            return Guess {
                kind: Some(Kind::Fsk4),
                confidence: 0.7,
                why: format!(
                    "constant envelope, 4 even frequency levels (outer deviation {:.0} Hz)",
                    r4.dev_hz
                ),
            };
        }
        let h = 2.0 * r2.dev_hz / baud;
        if (h - 0.5).abs() < 0.12 {
            return Guess {
                kind: Some(Kind::Msk),
                confidence: 0.7,
                why: format!(
                    "constant envelope, 2 frequency levels, index h = {h:.2} (MSK / GMSK)"
                ),
            };
        }
        return Guess {
            kind: Some(Kind::Fsk2),
            confidence: 0.7,
            why: format!(
                "constant envelope, 2 frequency levels, deviation {:.0} Hz (h = {h:.2})",
                r2.dev_hz
            ),
        };
    }
    // ASK: symbol amplitudes with a level near zero
    let p = DemodParams {
        kind: Kind::Ask,
        baud,
        bw_hz: obw * 1.2,
        ..DemodParams::default()
    };
    let ra = demodulate(x, rate, &p);
    if ra.ok {
        let mut lv: Vec<f32> = ra.soft.clone();
        let c = level_centres(&lv, 2);
        let mean = lv.iter().map(|&v| v as f64).sum::<f64>() / lv.len().max(1) as f64;
        // soft values have the mean taken out: the low level near zero amplitude sits at -mean of the amplitude
        let amp_mean = a.iter().sum::<f64>() / a.len() as f64;
        let (lo, hi) = (c[0] as f64 + amp_mean - mean, c[1] as f64 + amp_mean - mean);
        let low_frac = lv
            .iter_mut()
            .filter(|v| (**v - c[0]).abs() < (**v - c[1]).abs())
            .count() as f64
            / ra.soft.len() as f64;
        if lo < 0.3 * hi && (0.15..0.85).contains(&low_frac) && ra.snr_db > 6.0 {
            return Guess {
                kind: Some(Kind::Ask),
                confidence: 0.7,
                why: format!("on-off amplitude levels ({:.2} of {:.2})", lo.max(0.0), hi),
            };
        }
    }
    // PSK / QAM: lines of x^M
    let (_, s2) = mth_power_cfo(x, rate, 2, true);
    let (_, s4) = mth_power_cfo(x, rate, 4, true);
    let (_, s8) = mth_power_cfo(x, rate, 8, true);
    let line = 15.0;
    if s2 > line {
        return Guess {
            kind: Some(Kind::Bpsk),
            confidence: 0.75,
            why: format!("a line in x^2 ({s2:.0} dB)"),
        };
    }
    if s4 > line {
        // C42 of the symbols, corrected for the noise
        let p = DemodParams {
            kind: Kind::Qpsk,
            baud,
            ..DemodParams::default()
        };
        let r = demodulate(x, rate, &p);
        if r.ok && r.constellation.len() > 64 {
            let s = &r.constellation;
            let nn = s.len() as f64;
            let p2 = s.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / nn;
            let p4 = s.iter().map(|v| (v.norm_sqr() as f64).powi(2)).sum::<f64>() / nn;
            let m2: Complex32 = s.iter().map(|v| v * v).sum::<Complex32>() / nn as f32;
            let c42 = (p4 - m2.norm_sqr() as f64 - 2.0 * p2 * p2) / (p2 * p2);
            let corr = ((snr + 1.0) / snr).powi(2);
            let c42 = c42 * corr;
            return if c42 > -0.84 {
                Guess {
                    kind: Some(Kind::Qam16),
                    confidence: 0.6,
                    why: format!("a line in x^4 ({s4:.0} dB), C42 {c42:.2} (16-QAM -0.68)"),
                }
            } else {
                Guess {
                    kind: Some(Kind::Qpsk),
                    confidence: 0.7,
                    why: format!("a line in x^4 ({s4:.0} dB), C42 {c42:.2} (QPSK -1)"),
                }
            };
        }
        return Guess {
            kind: Some(Kind::Qpsk),
            confidence: 0.5,
            why: format!("a line in x^4 ({s4:.0} dB)"),
        };
    }
    if s8 > line {
        return Guess {
            kind: Some(Kind::Psk8),
            confidence: 0.6,
            why: format!("a line in x^8 ({s8:.0} dB)"),
        };
    }
    Guess {
        kind: None,
        confidence: 0.0,
        why: format!(
            "no line in x^2 / x^4 / x^8 ({s2:.0} / {s4:.0} / {s8:.0} dB), envelope cv {cv:.2}"
        ),
    }
}
