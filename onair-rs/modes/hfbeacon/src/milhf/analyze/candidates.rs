// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Section 6 of `analyze`: ranks the candidate waveforms from the measured features.
pub(super) fn candidates(f: &Features, comb_like: bool) -> Vec<Candidate> {
    let mut cands: Vec<Candidate> = Vec::new();
    let mut add = |name: &str, conf: f64, basis: &str, note: &str, url: &str| {
        if conf < 0.15 {
            return;
        }
        cands.push(Candidate {
            name: name.into(),
            conf: conf.min(0.95) as f32,
            basis: basis.into(),
            note: note.into(),
            url: url.into(),
        });
    };
    let sigid4285 = "https://www.sigidwiki.com/wiki/STANAG_4285";
    let single = f.baud_hz > 0.0
        && f.baud_hz >= f.bw_hz / 2.0
        && f.baud_hz <= f.bw_hz * 1.1
        && f.bw_hz >= 1000.0;
    if single {
        let valid_order = matches!(f.order, 2 | 4 | 8);
        let base = 0.40 * close_to(f.baud_hz, 2400.0, 80.0)
            + 0.20 * close_to(f.centre_hz, 1800.0, 200.0)
            + 0.15
                * if (2000.0..=3300.0).contains(&f.bw_hz) {
                    1.0
                } else {
                    0.0
                }
            + 0.15 * if valid_order { 1.0 } else { 0.0 }
            + 0.10 * if f.baud_db >= 15.0 { 1.0 } else { 0.0 };
        let basis = format!(
            "{:.0} Bd, band {:.0} - {:.0} Hz (centre {:.0}), order {}, repeat {}",
            f.baud_hz,
            f.lo_hz,
            f.hi_hz,
            f.centre_hz,
            if f.order == 99 {
                "high/unclear".to_string()
            } else {
                f.order.to_string()
            },
            if f.frame_lag_sym != 0 {
                format!("{} sym", f.frame_lag_sym)
            } else {
                "none".into()
            }
        );
        if close_to(f.baud_hz, 2400.0, 80.0) > 0.0 {
            let l256 = (f.frame_lag_sym - 256).abs() <= 1;
            let l48 = f.frame_lag_sym == 48 || f.frame_lag_sym == 96;
            add(
                "2400 Bd serial-tone PSK family",
                base * 0.9,
                &basis,
                "Single-carrier 2400 symbols/s on a 1800 Hz sub-carrier: STANAG 4285, MIL-STD-188-110A/B, STANAG 4539 and others share this physical layer; the repeat period and constellation separate them.",
                sigid4285,
            );
            add(
                "STANAG 4285",
                base * if l256 { 1.0 } else { 0.45 },
                &basis,
                "HF modem, 2400 Bd, BPSK/QPSK/8-PSK, 256-symbol frames (80 known + data) at 106.7 ms. STANAG 5066 data-link users often ride on it (identification of the PHY only).",
                sigid4285,
            );
            add(
                "MIL-STD-188-110A serial tone",
                base * if l48 { 1.0 } else { 0.40 },
                &basis,
                "US HF serial-tone modem, 2400 Bd 8-PSK, known probe symbols between data blocks. Also used under STANAG 5066 (PHY only).",
                "https://en.wikipedia.org/wiki/MIL-STD-188",
            );
            add(
                "MIL-STD-188-110B / STANAG 4539 high rate",
                base * if f.order == 99 { 0.80 } else { 0.22 },
                &basis,
                "Same 2400 Bd tone with higher-order QAM for up to 12.8 kbit/s: a constellation that is not 2/4/8-PSK points here.",
                "https://en.wikipedia.org/wiki/MIL-STD-188",
            );
            add(
                "STANAG 4481 burst (unverified match)",
                base * if f.duty < 0.7 { 0.35 } else { 0.12 },
                &basis,
                "NATO HF burst waveform; only the single-tone burst structure is checked here.",
                sigid4285,
            );
            add(
                "3G-ALE burst (8-PSK, 2400 Bd)",
                base * if f.bursts >= 1 && f.duty < 0.85 {
                    0.70
                } else {
                    0.10
                },
                &basis,
                "Third-generation ALE uses the same 2400 Bd 8-PSK in short bursts; see the HF ALE mode for 2G-ALE.",
                "https://en.wikipedia.org/wiki/Automatic_link_establishment",
            );
        }
    }
    if f.pilot605 || (comb_like && (f.tone_spacing_hz - 110.0).abs() < 8.0) {
        let c = 0.35 * if f.pilot605 { 1.0 } else { 0.0 }
            + 0.30 * close_to(f.tone_spacing_hz, 110.0, 12.0)
            + 0.15
                * if (12..=22).contains(&f.n_tones) {
                    1.0
                } else {
                    0.0
                }
            + 0.10 * if comb_like { 1.0 } else { 0.0 }
            + 0.10 * if f.sync2915 { 1.0 } else { 0.0 };
        let b = format!(
            "605 Hz tone {} ({:.0} dB), {} peaks, spacing {:.0} Hz{}",
            if f.pilot605 { "yes" } else { "no" },
            f.pilot605_db,
            f.n_tones,
            f.tone_spacing_hz,
            if f.sync2915 { ", 2915 Hz tone" } else { "" }
        );
        add(
            "Link 11 CLEW (parallel tones)",
            c,
            &b,
            "HF Link 11 conventional waveform: a comb of DPSK tones with a Doppler tone at 605 Hz and a sync tone at 2915 Hz; the single-tone SLEW variant is a different, serial waveform. Tone count and baud are estimates.",
            "https://en.wikipedia.org/wiki/Link_11",
        );
    }
    if comb_like || f.shift_hz > 0.0 {
        if comb_like && (f.tone_spacing_hz - 250.0).abs() < 35.0 {
            let c = 0.40 * close_to(f.tone_spacing_hz, 250.0, 35.0)
                + 0.25
                    * if (6..=9).contains(&f.n_tones) {
                        1.0
                    } else {
                        0.0
                    }
                + 0.15
                    * if (1500.0..=2400.0).contains(&f.bw_hz) {
                        1.0
                    } else {
                        0.0
                    }
                + 0.20 * if f.bursts >= 1 { 1.0 } else { 0.0 };
            let b = format!(
                "{} tones, spacing {:.0} Hz, {} bursts, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bursts, f.bw_hz
            );
            add(
                "2G-ALE (8-FSK, 125 Bd)",
                c,
                &b,
                "Automatic link establishment calls and soundings: 8 tones, 250 Hz apart. The decoder is the HF ALE mode.",
                "https://en.wikipedia.org/wiki/Automatic_link_establishment",
            );
        }
        if comb_like && f.n_tones >= 28 && (f.tone_spacing_hz - 40.0).abs() < 8.0 {
            let b = format!(
                "{} tones, spacing {:.0} Hz, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bw_hz
            );
            add(
                "CIS-36-50 (36-tone MFSK)",
                0.35 + 0.35 * close_to(f.tone_spacing_hz, 40.0, 8.0)
                    + 0.2 * close_to(f.n_tones as f64, 36.0, 10.0),
                &b,
                "Russian-origin 36-tone, 50 Bd MFSK; identified here by tone count and spacing only (unverified figures).",
                "https://www.sigidwiki.com/wiki/CIS-36-50",
            );
        } else if comb_like
            && (8..=16).contains(&f.n_tones)
            && (f.tone_spacing_hz - 110.0).abs() >= 8.0
            && (f.tone_spacing_hz - 250.0).abs() >= 35.0
        {
            let b = format!(
                "{} tones, spacing {:.0} Hz, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bw_hz
            );
            add(
                "Multi-tone MFSK (CIS-12 / Chinese-style, unverified)",
                0.20 + 0.45 * f.comb_score.min(1.0),
                &b,
                "A regular set of 8 to 16 tones. Several state MFSK systems look like this; tone spacing and rate are the only evidence.",
                "https://www.sigidwiki.com/wiki/Category:Military_Signals",
            );
        }
        if f.shift_hz > 0.0 && f.bw_hz < 700.0 {
            let b = format!(
                "two peaks {:.0} Hz apart, band {:.0} Hz",
                f.shift_hz, f.bw_hz
            );
            add(
                "PACTOR-I / 200 Bd FSK (200 Hz shift)",
                0.55 * close_to(f.shift_hz, 200.0, 40.0) + 0.1,
                &b,
                "Two-tone FSK with a 200 Hz shift (PACTOR-I is 100 or 200 Bd); identification by shift only. Open the PACTOR-I mode to try to read it; PACTOR-II, -III and -IV are proprietary and not supported.",
                "https://en.wikipedia.org/wiki/PACTOR",
            );
            if f.baud_hz > 0.0 && (f.baud_hz - 100.0).abs() < 15.0 {
                add(
                    "PACTOR-II-like (100 Bd DPSK, narrow)",
                    0.30 + 0.2 * close_to(f.baud_hz, 100.0, 15.0),
                    &b,
                    "A 100 baud clock in a band of a few hundred Hz; PACTOR-II uses two DPSK carriers 100 Hz apart (unverified match).",
                    "https://en.wikipedia.org/wiki/PACTOR",
                );
            }
        }
    }
    if f.carrier_db >= 15.0 && !single && !comb_like {
        let b = format!(
            "carrier {:.0} Hz ({:.0} dB over its surroundings), envelope modulation {}",
            f.carrier_hz,
            f.carrier_db,
            if f.env_mod_db > 0.0 {
                format!("{} Hz", f.env_mod_hz.round() as i64)
            } else {
                "none".into()
            }
        );
        if f.env_mod_db >= 12.0 && f.env_mod_hz >= 1.0 {
            add(
                "Buzzer (UVB-76 style: carrier with a periodic buzz)",
                0.30 + 0.30 * ((f.carrier_db - 15.0) / 20.0).min(1.0)
                    + 0.15 * ((f.env_mod_db - 12.0) / 15.0).min(1.0),
                &b,
                "AM/USB voice-channel carrier with a steady repetitive buzz or tone; only the carrier and the buzz rate are measured, nothing is decoded.",
                "https://www.sigidwiki.com/wiki/UVB-76",
            );
        }
        add(
            "AM voice / numbers-station style carrier",
            0.30 + 0.2 * ((f.carrier_db - 15.0) / 20.0).min(1.0),
            &b,
            "A steady carrier with voice-band energy and no digital clock. Tones only; voice content is not decoded.",
            "https://www.sigidwiki.com/wiki/Category:Military_Signals",
        );
    }
    if cands.is_empty() && f.signal {
        cands.push(Candidate {
            name: "Unclassified signal".into(),
            conf: 0.10,
            basis: format!(
                "band {:.0} - {:.0} Hz ({:.0} Hz wide), SNR {:.0} dB",
                f.lo_hz, f.hi_hz, f.bw_hz, f.snr_db
            ),
            note: "Something is there, but none of the known physical-layer patterns match.".into(),
            url: String::new(),
        });
    }
    cands.sort_by(|a, b| b.conf.total_cmp(&a.conf));
    cands.truncate(6);
    cands
}
