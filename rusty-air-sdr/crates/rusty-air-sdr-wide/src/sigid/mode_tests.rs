// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests on the modes' own test signals: TETRA off the air, the proof by
//! the decoders, and the survey of every mode.

use super::tests::{noise, of_mode};
use super::*;

/// Every mode's test signal through the identifier: where its own mode
/// lands. Slow (minutes); run it with `--ignored --nocapture` after a
/// change to the classifier or the scores and compare the last line.
#[test]
#[ignore]
fn survey_all_modes() {
    let (mut top1, mut top3, mut n) = (0, 0, 0);
    for d in rusty_air_sdr_modes::registry::all() {
        let id = d.info.id;
        let Some(mut g) = rusty_air_sdr_modes::registry::generator(id) else {
            println!("{:24} no generator", id.0);
            continue;
        };
        let fs = d.info.sample_rate;
        let secs = capture_seconds(fs).max(1.0);
        let mut x = vec![Complex32::default(); (fs * secs) as usize];
        g.generate(&mut x);
        let p: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        let nz = noise(x.len(), (p.sqrt() * 0.03) as f32, 7);
        for (v, q) in x.iter_mut().zip(nz) {
            *v += q;
        }
        let r = identify_verified(
            &x,
            fs,
            &Options {
                rf_hz: d.info.default_frequency,
                ..Options::default()
            },
            MAX_TRIES,
        );
        if let Some(c) = r
            .cands
            .iter()
            .find(|c| c.decodes.is_some_and(|n| n > 0) && c.mode != Some(id))
        {
            println!("{}: decoded by {}", id.0, c.name);
        }
        let pos = r.cands.iter().position(|c| c.mode == Some(id));
        n += 1;
        if pos == Some(0) {
            top1 += 1;
        }
        if pos.is_some_and(|p| p < 3) {
            top3 += 1;
        }
        println!(
            "{:24} pos {:?} verdict {:?} | {} | top: {}",
            id.0,
            pos,
            r.verdict,
            r.summary,
            r.cands
                .iter()
                .take(3)
                .map(|c| format!("{} {:.0}/{:.0}%", c.name, c.score, c.confidence * 100.0))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    println!("top1 {top1} top3 {top3} of {n}");
}

/// The test signal of `mode` as a radio hears it: resampled to a span of
/// `fs`, `off` Hz from the centre, with noise `snr` dB under it (in the
/// signal's own width).
fn in_span(mode: &str, fs: f64, off: f64, snr: f64, secs: f64) -> Vec<Complex32> {
    let id = rusty_air_sdr_modes::registry::lookup(mode).unwrap().info.id;
    let info = rusty_air_sdr_modes::registry::info(id).unwrap();
    let mut g = rusty_air_sdr_modes::registry::generator(id).unwrap();
    let mut x = vec![Complex32::default(); (info.sample_rate * secs) as usize];
    g.generate(&mut x);
    let mut y = Vec::new();
    rusty_air_sdr_dsp::Resampler::new(info.sample_rate, fs).process(&x, &mut y);
    let mut z = Vec::new();
    rusty_air_sdr_dsp::Mixer::new(fs, off).process(&y, &mut z);
    let p: f64 = z.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / z.len().max(1) as f64;
    // noise power in the whole span for `snr` in the mode's width
    let w = info.bandwidth.abs().max(1.0);
    let pn = p / 10f64.powf(snr / 10.0) * fs / w;
    let nz = noise(z.len(), (pn / 2.0).sqrt() as f32, 21);
    for (v, n) in z.iter_mut().zip(nz) {
        *v += n;
    }
    z
}

#[test]
fn tetra_off_the_air() {
    // the report: a TETRA carrier on 392.775 MHz, 25 kHz from the centre of a
    // 2 MHz span, read "FM" and ranked under CODAR and MAC television
    for (fs, off, snr) in [
        (2.4e6, 25e3, 20.0),
        (2.4e6, -300e3, 12.0),
        (2.0e6, 24.751e3, 15.0),
    ] {
        let x = in_span("tetra", fs, off, snr, 1.0);
        // the strongest, the 25 kHz channel, a click with a 200 kHz mode tuned
        for (lo, hi) in [
            (0.0, 0.0),
            (off - 12.5e3, off + 12.5e3),
            (off - 100e3, off + 100e3),
        ] {
            let o = Options {
                rf_hz: 392.75e6,
                lo_hz: lo,
                hi_hz: hi,
            };
            let r = identify(&x, fs, &o);
            assert_eq!(
                r.f.module,
                Mod::Pi4Dqpsk,
                "{fs} {off} {lo}\n{}",
                to_text(&r)
            );
            assert!((r.f.sym_rate - 18e3).abs() < 1.0, "{}", to_text(&r));
            assert!((r.f.obw_hz - 21.5e3).abs() < 2.5e3, "{}", to_text(&r));
            assert_eq!(r.cands[0].mode, Some(ModeId("tetra")), "{}", to_text(&r));
            assert_eq!(r.verdict, Verdict::Likely, "{}", to_text(&r));
        }
    }
}

#[test]
fn a_misread_class_does_not_sink_the_right_row() {
    // TETRA's own rate, width and band with the class read as FM (what the
    // report showed) still puts TETRA first
    let f = Features {
        valid: true,
        module: Mod::Fm,
        sym_rate: 18e3,
        sym_line_db: 20.0,
        obw_hz: 22_266.0,
        duty: 1.0,
        rf_hz: 392.775e6,
        ..Features::default()
    };
    let mut r = IdResult {
        f,
        ..IdResult::default()
    };
    let o = Options {
        rf_hz: 392.75e6,
        ..Options::default()
    };
    score(&mut r, signatures(), &o, None, None, false);
    r.cands.sort_by(|a, b| b.score.total_cmp(&a.score));
    assert_eq!(r.cands[0].name, "TETRA", "{}", to_text(&r));
}

#[test]
fn the_decoder_proves_it() {
    let x = in_span("tetra", 2.0e6, 24.751e3, 15.0, 1.5);
    let o = Options {
        rf_hz: 392.75e6,
        ..Options::default()
    };
    let r = identify_verified(&x, 2.0e6, &o, MAX_TRIES);
    let top = &r.cands[0];
    assert_eq!(top.mode, Some(ModeId("tetra")), "{}", to_text(&r));
    assert!(top.decodes.is_some_and(|n| n > 0), "{}", to_text(&r));
    assert!(top.confidence >= 0.9, "{}", to_text(&r));
    // 4FSK at 4800 Bd is five modes by its looks: the decoder says which
    for mode in ["dmr", "p25", "nxdn", "pocsag"] {
        let id = rusty_air_sdr_modes::registry::lookup(mode).unwrap().info.id;
        let (x, fs, rf) = of_mode(mode, 2.0, 0.001);
        let o = Options {
            rf_hz: rf,
            ..Options::default()
        };
        let r = identify_verified(&x, fs, &o, MAX_TRIES);
        assert_eq!(r.cands[0].mode, Some(id), "{mode}: {}", to_text(&r));
        assert!(
            r.cands[0].decodes.is_some_and(|n| n > 0),
            "{mode}: {}",
            to_text(&r)
        );
    }
    // noise and an unmodulated carrier prove nothing
    let mut r = identify(&noise(96_000, 0.1, 5), 48e3, &Options::default());
    verify(&noise(96_000, 0.1, 5), 48e3, &mut r, MAX_TRIES);
    assert!(r.cands.is_empty());
}

/// A weak GSM cell in a 2 Msps span: one signal of 200 kHz (not the comb
/// of lines its repeating dummy bursts make) that repeats every GSM frame
/// and is named GSM. Off the air such a cell read "AM", "QAM" or a dozen
/// narrow "pulses".
#[test]
fn a_weak_gsm_cell_is_one_gsm_signal() {
    let fs = 2e6;
    let x = in_span("gsmr", fs, 0.0, 0.0, 2.0);
    let regs = find_regions(&x, fs, 12, 8.0);
    let cell = regs[0];
    assert!(cell.bw_hz > 120e3, "{regs:?}");
    // no fragments of it left beside it
    assert!(
        !regs[1..]
            .iter()
            .any(|r| r.centre_hz > cell.lo_hz && r.centre_hz < cell.hi_hz),
        "{regs:?}"
    );
    let r = identify_signal(&x, fs, 926.4e6, &cell);
    assert!(r.f.gsm_frame > 0.0, "{}", r.summary);
    assert_eq!(
        r.cands.first().and_then(|c| c.mode).map(|m| m.0),
        Some("gsmr"),
        "{}",
        r.headline
    );
}
