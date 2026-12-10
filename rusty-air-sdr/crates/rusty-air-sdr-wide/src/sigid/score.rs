// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The scores of the rows of the table against the features in `res.f`; the
/// rows that score 20 or more go into `res.cands`.
pub(super) fn score(
    res: &mut IdResult,
    sigs: &[Signature],
    o: &Options,
    pocsag_hits: Option<usize>,
    ais_hits: Option<usize>,
    ssb_ok: bool,
) {
    let f = &res.f;
    let rf = f.rf_hz / 1e6;
    let at_usual = |s: &Signature| {
        o.rf_hz > 0.0 && s.def_mhz > 0.0 && (rf - s.def_mhz).abs() <= (0.003 * s.def_mhz).max(0.025)
    };
    for s in sigs {
        let k = &s.k;
        if k.sync == Sync::Ros || (k.sync == Sync::Ssb && !ssb_ok) {
            continue;
        }
        let mut c = Candidate {
            name: k.name.to_owned(),
            mode: s.mode,
            family: k.family.to_owned(),
            why: k.note.to_owned(),
            source: k.source,
            ..Candidate::default()
        };
        if k.source == 2 {
            if !at_usual(s) {
                continue;
            }
            c.evidence.push(format!(
                "{:.3} MHz is its usual frequency; nothing is known about its signal (30 of 100)",
                s.def_mhz
            ));
            c.score = 30.0;
            res.cands.push(c);
            continue;
        }
        let (mut sc, mut mx) = (0.0, 0.0);
        let mut rule = |c: &mut Candidate, got: f64, best: f64, text: String| {
            sc += got;
            mx += best;
            c.evidence.push(format!("{text} ({got:+.0} of {best:.0})"));
        };
        let mn = f.module.name();
        let accepted = (k.mods >> f.module as u32) & 1 == 1;
        if f.module == k.module {
            rule(&mut c, 35.0, 35.0, format!("modulation {mn} fits"));
        } else if accepted {
            rule(
                &mut c,
                25.0,
                35.0,
                format!("modulation {mn} is one it can show as"),
            );
        } else if related(f.module, k.module) {
            rule(
                &mut c,
                8.0,
                35.0,
                format!("modulation {mn} is related to its own"),
            );
        } else {
            rule(
                &mut c,
                -25.0,
                35.0,
                format!("modulation {mn} is not what it uses"),
            );
        }
        if !k.rates.is_empty() {
            if k.module == Mod::Ofdm {
                if f.module == Mod::Ofdm && f.ofdm_tu_sec > 0.0 {
                    let e = k
                        .rates
                        .iter()
                        .map(|r| (f.ofdm_tu_sec / r - 1.0).abs())
                        .fold(f64::MAX, f64::min);
                    let tu = f.ofdm_tu_sec * 1e6;
                    if e < 0.03 {
                        rule(
                            &mut c,
                            30.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us matches"),
                        );
                    } else if e < 0.08 {
                        rule(
                            &mut c,
                            12.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us is close"),
                        );
                    } else {
                        rule(
                            &mut c,
                            -12.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us does not match"),
                        );
                    }
                }
            } else if f.sym_rate > 0.0 {
                let e = k
                    .rates
                    .iter()
                    .map(|r| (f.sym_rate / r - 1.0).abs())
                    .fold(f64::MAX, f64::min);
                let r = f.sym_rate;
                if e < 0.02 {
                    rule(&mut c, 25.0, 25.0, format!("symbol rate {r:.0} Bd matches"));
                } else if e < 0.06 {
                    rule(
                        &mut c,
                        12.0,
                        25.0,
                        format!("symbol rate {r:.0} Bd is close"),
                    );
                } else {
                    rule(
                        &mut c,
                        -15.0,
                        25.0,
                        format!("symbol rate {r:.0} Bd does not match"),
                    );
                }
            } else {
                rule(
                    &mut c,
                    0.0,
                    25.0,
                    "no symbol rate found, one was expected".into(),
                );
            }
        }
        if !k.bw.is_empty() && f.obw_hz > 0.0 {
            let analog = k.rates.is_empty() && matches!(k.module, Mod::Am | Mod::Fm | Mod::Carrier);
            let lr =
                k.bw.iter()
                    .map(|b| (f.obw_hz / b).ln().abs())
                    .fold(f64::MAX, f64::min);
            let wd = f.obw_hz;
            if analog {
                if wd > 1.5 * k.bw[0] {
                    rule(&mut c, -10.0, 10.0, format!("width {wd:.0} Hz is too wide"));
                } else if wd < 0.15 * k.bw[0] && k.module == Mod::Fm {
                    rule(
                        &mut c,
                        -10.0,
                        10.0,
                        format!("width {wd:.0} Hz is far narrower than this mode"),
                    );
                } else {
                    rule(&mut c, 10.0, 10.0, format!("width {wd:.0} Hz fits"));
                }
            } else if lr < 0.07 {
                rule(&mut c, 15.0, 15.0, format!("width {wd:.0} Hz fits"));
            } else if lr < 0.18 {
                rule(&mut c, 8.0, 15.0, format!("width {wd:.0} Hz is close"));
            } else if lr < 0.4 {
                rule(
                    &mut c,
                    0.0,
                    15.0,
                    format!("width {wd:.0} Hz is roughly right"),
                );
            } else if lr < 1.0 {
                rule(&mut c, -8.0, 15.0, format!("width {wd:.0} Hz is off"));
            } else {
                rule(
                    &mut c,
                    -18.0,
                    15.0,
                    format!("width {wd:.0} Hz does not fit"),
                );
            }
        }
        if f.module == k.module && k.module == Mod::Fm && f.fm_pilot {
            rule(&mut c, 20.0, 20.0, "stereo pilot at 19 kHz".into());
        }
        if k.dev_outer > 0.0 && f.fsk_levels > 0 {
            let outer = f.dev_hz[0].abs().max(f.dev_hz[f.fsk_levels - 1].abs());
            let e = (outer / k.dev_outer - 1.0).abs();
            if e < 0.15 {
                rule(
                    &mut c,
                    12.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz matches"),
                );
            } else if e < 0.3 {
                rule(
                    &mut c,
                    5.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz is close"),
                );
            } else {
                rule(
                    &mut c,
                    -8.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz does not match"),
                );
            }
        }
        match k.duty {
            1 if f.duty < 0.7 => rule(&mut c, -8.0, 6.0, "bursty, the mode is continuous".into()),
            1 => rule(&mut c, 6.0, 6.0, "continuous like the mode".into()),
            2 if f.duty > 0.97 => rule(&mut c, -6.0, 6.0, "continuous, the mode is bursty".into()),
            2 => rule(&mut c, 6.0, 6.0, "bursty like the mode".into()),
            _ => {}
        }
        if k.burst_ms > 0.0 && f.bursts >= 3 {
            if (f.burst_ms / k.burst_ms).ln().abs() < 0.35 {
                rule(
                    &mut c,
                    10.0,
                    10.0,
                    format!("bursts of {:.3} ms match", f.burst_ms),
                );
            } else {
                rule(
                    &mut c,
                    -6.0,
                    10.0,
                    format!("bursts of {:.3} ms do not match", f.burst_ms),
                );
            }
        }
        if k.period_ms > 0.0 && f.burst_period_ms > 0.0 {
            if (f.burst_period_ms / k.period_ms).ln().abs() < 0.1 {
                rule(
                    &mut c,
                    10.0,
                    10.0,
                    format!("burst period {:.3} ms matches", f.burst_period_ms),
                );
            } else {
                rule(
                    &mut c,
                    -6.0,
                    10.0,
                    format!("burst period {:.3} ms does not match", f.burst_period_ms),
                );
            }
        }
        if !k.bands.is_empty() && o.rf_hz > 0.0 {
            let inb = k
                .bands
                .chunks(2)
                .any(|b| b.len() == 2 && rf >= b[0] && rf <= b[1]);
            if inb {
                rule(&mut c, 12.0, 12.0, format!("{rf:.3} MHz is in its band"));
            } else if k.family == "Satellite" {
                // a satellite sends only in its allocation, and a pass is
                // short: a carrier keyed all the time outside the band is a
                // ground station (finding N5: a SmartNet control channel on
                // 428.85 MHz was "CubeSat telemetry")
                let cont = f.duty >= 0.97;
                rule(
                    &mut c,
                    if cont { -20.0 } else { -12.0 },
                    12.0,
                    format!(
                        "{rf:.3} MHz is outside the satellite band{}",
                        if cont {
                            " and the carrier is continuous"
                        } else {
                            ""
                        }
                    ),
                );
            } else {
                rule(
                    &mut c,
                    -3.0,
                    12.0,
                    format!("{rf:.3} MHz is outside its band"),
                );
            }
        }
        if k.bands.is_empty() && at_usual(s) {
            rule(
                &mut c,
                12.0,
                12.0,
                format!("{rf:.3} MHz is the mode's usual frequency"),
            );
        }
        let hits = match k.sync {
            Sync::Pocsag => pocsag_hits,
            Sync::Ais => ais_hits,
            _ => None,
        };
        if k.sync == Sync::Ssb {
            c.sync_tried = true;
            c.sync_hits = 2;
            rule(&mut c, 40.0, 40.0, "speech-like envelope".into());
        } else if let Some(h) = hits {
            c.sync_tried = true;
            c.sync_hits = h;
            if h >= 2 {
                rule(&mut c, 40.0, 40.0, format!("frame sync found {h} times"));
            } else if h == 1 {
                rule(&mut c, 15.0, 40.0, "frame sync found once".into());
            } else {
                rule(&mut c, -10.0, 40.0, "frame sync not found".into());
            }
        }
        c.score = (100.0 * sc / mx.max(70.0)).clamp(0.0, 100.0);
        if c.score >= 20.0 {
            res.cands.push(c);
        }
    }
}

/// Scores to probabilities (the C++ logistic fit) and the verdict.
pub(super) fn calibrate(r: &mut IdResult) {
    r.verdict = Verdict::Unknown;
    if r.cands.is_empty() {
        return;
    }
    let s1 = r.cands[0].score;
    let s2 = r.cands.get(1).map_or(0.0, |c| c.score);
    let mut sum = 0.0;
    for (i, c) in r.cands.iter_mut().enumerate() {
        let z = B0 + B1 * c.score / 100.0 - B2 * (s1 - c.score) / 100.0
            + if i == 0 { B3 * (s1 - s2) / 100.0 } else { 0.0 };
        c.confidence = 1.0 / (1.0 + (-z).exp());
        if c.source == 2 {
            c.confidence = c.confidence.min(0.2);
        }
        sum += c.confidence;
    }
    if sum > 1.0 {
        r.cands.iter_mut().for_each(|c| c.confidence /= sum);
    }
    let t = &r.cands[0];
    let p2 = r.cands.get(1).map_or(0.0, |c| c.confidence);
    let tied: f64 = r
        .cands
        .iter()
        .filter(|c| c.score >= t.score - 3.0 && c.source != 2)
        .map(|c| c.confidence)
        .sum();
    if t.confidence < UNKNOWN_BELOW
        && tied >= 0.55
        && t.score >= 50.0
        && r.cands.len() > 1
        && r.cands[1].score >= t.score - 3.0
    {
        r.verdict = Verdict::Ambiguous;
        return;
    }
    if t.confidence < UNKNOWN_BELOW {
        return;
    }
    r.verdict = if t.confidence >= LIKELY_FROM && p2 < 0.5 * t.confidence {
        Verdict::Likely
    } else {
        Verdict::Ambiguous
    };
}

/// "4800 Bd", "1.2 kBd".
pub fn rate_text(rs: f64) -> String {
    if rs >= 1e6 {
        format!("{:.3} MBd", rs / 1e6)
    } else if rs >= 1e3 {
        format!("{:.4} kBd", rs / 1e3)
    } else {
        format!("{rs:.4} Bd")
    }
}

/// "12.5 kHz".
pub fn hz_text(hz: f64) -> String {
    if hz.abs() >= 1e6 {
        format!("{:.3} MHz", hz / 1e6)
    } else if hz.abs() >= 1e3 {
        format!("{:.3} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

pub(super) fn summary(f: &Features) -> String {
    if !f.valid {
        return f.why.clone();
    }
    let mut s = f.module.name().to_owned();
    if f.sym_rate > 0.0 {
        s += &format!(", {}", rate_text(f.sym_rate));
    }
    if f.fsk_levels == 4 {
        s += &format!(", +-{:.0} / +-{:.0} Hz", f.dev_hz[2], f.dev_hz[3]);
    } else if f.fsk_levels == 2 {
        s += &format!(", +-{:.0} Hz", f.dev_hz[1]);
    }
    if f.ofdm_tu_sec > 0.0 {
        s += &format!(", Tu {:.4} us", f.ofdm_tu_sec * 1e6);
    }
    s += &format!(", {} wide", hz_text(f.obw_hz));
    if f.duty >= 0.97 {
        s += ", continuous";
    } else {
        s += &format!(
            ", bursts ({:.0} % on, {:.3} ms)",
            f.duty * 100.0,
            f.burst_ms
        );
    }
    s
}

pub(super) fn headline(r: &IdResult) -> String {
    if !r.f.valid {
        return format!("{}.", r.summary);
    }
    let names = |n: usize| {
        r.cands
            .iter()
            .take(n)
            .map(|c| c.name.as_str())
            .collect::<Vec<_>>()
            .join(" or ")
    };
    match r.verdict {
        Verdict::Likely => format!(
            "{}. Most likely {}, {:.0} % sure.",
            r.summary,
            names(1),
            r.cands[0].confidence * 100.0
        ),
        Verdict::Ambiguous => format!("{}. Perhaps {}.", r.summary, names(3)),
        Verdict::Unknown => format!("{}. Not known.", r.summary),
    }
}

/// The result as plain text (for the clipboard and bug reports).
pub fn to_text(r: &IdResult) -> String {
    let f = &r.f;
    let mut s = format!("{}\n\n", r.headline);
    if f.valid {
        s += &format!(
            "centre {}  width 99 % {}  -3 dB {}  -20 dB {}  SNR {:.1} dB\n",
            hz_text(f.centre_hz),
            hz_text(f.obw_hz),
            hz_text(f.bw3_hz),
            hz_text(f.bw20_hz),
            f.snr_db
        );
        s += &format!(
            "envelope kurtosis {:.2}  carrier line {:.1} dB  lines x^1 x^2 x^4 x^8: {:.0} {:.0} {:.0} {:.0} dB\n",
            f.env_kurt, f.carrier_db, f.line_db[0], f.line_db[1], f.line_db[2], f.line_db[3]
        );
    }
    for c in r.cands.iter().take(8) {
        s += &format!(
            "\n{} ({:.0}, {:.0} %){}\n",
            c.name,
            c.score,
            c.confidence * 100.0,
            c.mode.map(|m| format!(" -> mode {m}")).unwrap_or_default()
        );
        for e in &c.evidence {
            s += &format!("  {e}\n");
        }
    }
    s
}
