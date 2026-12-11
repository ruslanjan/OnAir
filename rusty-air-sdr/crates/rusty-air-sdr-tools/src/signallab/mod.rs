// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal Lab: blind analysis of an unknown digital signal, from samples to a
//! frame description. The stages, each a pure function:
//! 1. channel: isolate the signal, measure the bandwidth, the carrier offset,
//!    the bursts and the duty cycle,
//! 2. classify: the modulation family (OOK / ASK, FSK 2/4/8, MSK / GMSK,
//!    PSK 2/4/8, QAM, OFDM, a spread-spectrum hint) with a confidence,
//! 3. rate: the symbol rate by four methods, then symbol recovery with timing
//!    and carrier loops,
//! 4. linecode: NRZ, NRZI, Manchester, differential Manchester, Miller,
//!    differential, LFSR descramblers; polarity and bit order,
//! 5. frame: preamble, sync word, frame length, checksum search,
//! 6. fields: per-column statistics, field boundaries, interpretations.
//!
//! Standard DSP only. Nothing here decrypts anything: encrypted data shows up
//! as bits with high entropy.

pub mod channel;
pub mod checksum;
pub mod classify;
pub mod export;
pub mod fields;
pub mod frame;
pub mod linecode;
pub mod pipeline;
pub mod rate;
pub mod recover;
pub mod testgen;

pub use channel::{Burst, ChannelInfo, ChannelOptions, measure_channel};
pub use checksum::{CHECK_ALGOS, ChecksumHit, find_checksums};
pub use classify::{Mod, ModResult, classify};
pub use fields::{Field, FieldType};
pub use frame::{FrameInfo, SyncCandidate};
pub use linecode::{LineCode, LineCodeGuess, SCRAMBLERS};
pub use pipeline::{Analysis, Options, analyse, analyse_bits, apply_line_code, reframe};

/// One bit (0 or 1) per element.
pub type Bits = Vec<u8>;

pub fn bits_to_string(b: &[u8]) -> String {
    b.iter()
        .map(|v| if v & 1 == 1 { '1' } else { '0' })
        .collect()
}

/// 0 and 1 characters; the others are ignored.
pub fn string_to_bits(s: &str) -> Bits {
    s.bytes()
        .filter(|c| *c == b'0' || *c == b'1')
        .map(|c| c - b'0')
        .collect()
}

/// Bits that the user pasted: one frame or stream for each line, as 0 and
/// 1 characters or as hex digits. Lines with less than 16 bits are ignored.
pub fn parse_pasted(text: &str) -> Vec<Bits> {
    text.lines()
        .map(|line| {
            if line.chars().all(|c| matches!(c, '0' | '1' | ' ' | '\t' | '\r')) {
                string_to_bits(line)
            } else {
                line.chars().filter_map(|c| c.to_digit(16)).flat_map(|v| (0..4).rev().map(move |k| ((v >> k) & 1) as u8)).collect()
            }
        })
        .filter(|b| b.len() >= 16)
        .collect()
}

/// Hex digits, 4 bits each, the last one padded with zeros.
pub fn bits_to_hex(b: &[u8]) -> String {
    b.chunks(4)
        .map(|c| {
            let mut v = 0u32;
            for k in 0..4 {
                v = (v << 1) | c.get(k).map(|x| (x & 1) as u32).unwrap_or(0);
            }
            char::from_digit(v, 16).unwrap_or('0').to_ascii_uppercase()
        })
        .collect()
}

#[cfg(test)]
mod tests_paste;
#[cfg(test)]
mod tests_rates;
#[cfg(test)]
mod tests {
    use super::testgen::{GenSpec, generate};
    use super::*;
    use crate::util::{Cf, Rng};

    fn spec(m: Mod, order: usize, fs: f64, baud: f64) -> GenSpec {
        GenSpec {
            modulation: m,
            order,
            fs,
            baud,
            snr_db: 25.0,
            h: if m == Mod::Fsk {
                if order == 2 { 1.0 } else { 0.8 }
            } else {
                0.5
            },
            sync: string_to_bits("0010110111010100"),
            crc_algo: Some(6),
            frames: 8,
            payload_bytes: 10,
            preamble_bits: 32,
            gap_sec: 0.01,
            ..Default::default()
        }
    }

    fn rand_bits(r: &mut Rng, n: usize) -> Bits {
        (0..n).map(|_| (r.next_u64() & 1) as u8).collect()
    }

    #[test]
    fn channel_finds_bursts_offset_and_width() {
        let mut g = spec(Mod::Fsk, 2, 250_000.0, 9600.0);
        g.offset_hz = 40_000.0;
        let (x, _) = generate(&g);
        let c = measure_channel(&x, g.fs, &ChannelOptions::default());
        assert_eq!(c.bursts.len(), 8);
        assert!((c.offset_hz - 40_000.0).abs() < 3000.0, "{}", c.offset_hz);
        assert!(c.bw99_hz > 9600.0 && c.bw99_hz < 40_000.0, "{}", c.bw99_hz);
        assert!(c.duty_cycle > 0.3 && c.duty_cycle < 0.95);
        assert!(c.snr_db > 10.0);
        assert!(!c.continuous);
        g.gap_sec = 0.0;
        let (x, _) = generate(&g);
        let c2 = measure_channel(&x, g.fs, &ChannelOptions::default());
        assert!(c2.continuous, "{} bursts", c2.bursts.len());
    }

    #[test]
    fn classify_families() {
        let cases = [
            (Mod::Fsk, 2, Mod::Fsk),
            (Mod::Fsk, 4, Mod::Fsk),
            (Mod::Ook, 2, Mod::Ook),
            (Mod::Psk, 2, Mod::Psk),
            (Mod::Psk, 4, Mod::Psk),
            (Mod::Psk, 8, Mod::Psk),
        ];
        for (m, order, want) in cases {
            // as the C++ test: 12500 Bd, then channelise before classify
            let mut g = spec(m, order, 250_000.0, 12_500.0);
            g.gap_sec = 0.0;
            g.frames = 6;
            let (x0, _) = generate(&g);
            let c0 = measure_channel(&x0, g.fs, &ChannelOptions::default());
            let (x, f2) = crate::util::channelise(&x0, g.fs, c0.offset_hz, c0.bw99_hz * 1.25);
            let c = measure_channel(&x, f2, &ChannelOptions::default());
            let r = classify(&x, f2, c.bw99_hz, Some(&c.bursts));
            let b = r.best();
            assert!(
                b.modulation == want && (m == Mod::Ook || b.order == order),
                "{}-{order} classified as {}-{}: clusters {} sep {:.1} env {:.2} low {:.2} lines {:.0}/{:.0}/{:.0} ranked {:?}",
                m.name(),
                b.modulation.name(),
                b.order,
                r.f.freq_clusters,
                r.f.freq_sep,
                r.f.env_cv,
                r.f.low_frac,
                r.f.line[2],
                r.f.line[4],
                r.f.line[8],
                r.ranked
                    .iter()
                    .map(|m| (m.modulation.name(), m.order, m.confidence))
                    .collect::<Vec<_>>()
            );
            assert!(
                b.confidence > 0.3,
                "{} confidence {}",
                m.name(),
                b.confidence
            );
        }
    }

    #[test]
    fn find_frames_bursts_and_continuous() {
        let mut r = Rng::new(7);
        let sync = string_to_bits("0010110111010100");
        let mut st = Vec::new();
        for _ in 0..10 {
            let mut f: Bits = (0..32).map(|k| ((k & 1) ^ 1) as u8).collect();
            f.extend_from_slice(&sync);
            f.extend(rand_bits(&mut r, 80));
            st.push(f);
        }
        let fi = frame::find_frames(&st);
        assert!(fi.sync.pattern.len() >= 12 && sync.ends_with(&fi.sync.pattern));
        assert_eq!(fi.frame_bits, 80);
        assert_eq!(fi.frames.len(), 10);
        assert!(fi.preamble_bits >= 24);
        let mut cont = Vec::new();
        for _ in 0..20 {
            cont.extend_from_slice(&sync);
            cont.extend(rand_bits(&mut r, 104));
        }
        let fc = frame::find_frames(&[cont]);
        assert!(
            fc.frame_bits == 104 && fc.frames.len() >= 18,
            "{} of {}",
            fc.frames.len(),
            fc.frame_bits
        );
        assert!(!fc.autocorr_peaks.is_empty() && fc.autocorr_peaks[0].is_multiple_of(120));
        assert_eq!(
            frame::find_pattern(&string_to_bits("0001011000"), &string_to_bits("1011"), 0, 0).len(),
            1
        );
        assert_eq!(frame::preamble_length(&string_to_bits("1010101100"), 0), 7);
    }

    #[test]
    fn checksum_search_finds_crc() {
        let mut r = Rng::new(3);
        let sync = string_to_bits("0010110111010100");
        for (algo, lsb, inv) in [(6usize, false, false), (12, true, false), (18, false, true)] {
            let mut frames = Vec::new();
            for _ in 0..10 {
                let mut f = rand_bits(&mut r, 16); // a header the check does not cover
                let body: Vec<u8> = (0..10).map(|_| r.int(0, 255) as u8).collect();
                let v = checksum::checksum(algo, &body);
                let w = CHECK_ALGOS[algo].width;
                let mut bytes = body.clone();
                for k in (0..w / 8).rev() {
                    bytes.push((v >> (8 * k)) as u8);
                }
                for b in bytes {
                    for i in 0..8 {
                        f.push(if lsb {
                            (b >> i) & 1
                        } else {
                            (b >> (7 - i)) & 1
                        });
                    }
                }
                frames.push(if inv { linecode::invert(&f) } else { f });
            }
            let h = find_checksums(&frames, &sync, 5);
            assert!(!h.is_empty(), "algo {algo}");
            let h0 = h[0];
            let (got, want) = (CHECK_ALGOS[h0.algo], CHECK_ALGOS[algo]);
            let twin = got.check == want.check;
            // A reflected CRC over LSB-first bits is the same as the plain one
            // over the bits read MSB first: both descriptions are right.
            let mirror = got.poly == want.poly
                && got.init == want.init
                && got.xorout == want.xorout
                && got.refin != want.refin
                && h0.lsb_first != lsb;
            assert!(
                twin || mirror || h0.algo == algo,
                "algo {} want {algo}",
                h0.algo
            );
            assert_eq!(h0.cover_start, 16);
            assert_eq!(h0.cover_end, 96);
            assert_eq!(h0.inverted, inv);
        }
        let rnd: Vec<Bits> = (0..10).map(|_| rand_bits(&mut r, 120)).collect();
        assert!(find_checksums(&rnd, &sync, 5).is_empty());
    }

    fn run_case(m: Mod, order: usize, lc: LineCode, scr: Option<usize>, off: f64, gap: f64) {
        let mut g = spec(m, order, 250_000.0, 10_000.0);
        g.line = lc;
        g.scrambler = scr;
        g.offset_hz = off;
        g.gap_sec = gap;
        if m == Mod::Ook {
            g.baud = 5000.0;
        }
        let (x, t) = generate(&g);
        let a = analyse(&x, g.fs, &Options::default());
        let found = t
            .payloads
            .iter()
            .filter(|p| a.frame.frames.iter().any(|f| f.starts_with(p)))
            .count();
        let what = format!(
            "{}-{order} {}: used {}-{} {:.1} Bd line {} sync {}\n{}",
            m.name(),
            lc.name(),
            a.used_mod.name(),
            a.used_order,
            a.rate.baud,
            a.line.code.name(),
            bits_to_string(&a.frame.sync.pattern),
            a.log.join("\n")
        );
        assert!(
            found * 10 >= t.payloads.len() * 8,
            "{found} of {} frames; {what}",
            t.payloads.len()
        );
        assert!(
            a.checks.first().is_some_and(|h| Some(h.algo) == g.crc_algo),
            "checksum; {what}"
        );
        assert_eq!(a.frame.frame_bits, t.frame_bits, "{what}");
    }

    #[test]
    fn pipeline_fsk2_nrz() {
        run_case(Mod::Fsk, 2, LineCode::Nrz, None, 25_000.0, 0.01);
    }
    #[test]
    fn pipeline_ook_manchester() {
        run_case(Mod::Ook, 2, LineCode::Manchester, None, -30_000.0, 0.02);
    }
    #[test]
    fn pipeline_bpsk() {
        run_case(Mod::Psk, 2, LineCode::Nrz, None, 10_000.0, 0.01);
    }
    #[test]
    fn pipeline_qpsk() {
        run_case(Mod::Psk, 4, LineCode::Nrz, None, 5000.0, 0.01);
    }
    #[test]
    fn pipeline_fsk_nrzi_g3ruh_continuous() {
        run_case(Mod::Fsk, 2, LineCode::Nrzi, Some(0), 0.0, 0.0);
    }
    #[test]
    fn pipeline_gmsk_pn9() {
        run_case(Mod::Gmsk, 2, LineCode::Nrz, Some(5), 15_000.0, 0.01);
    }
    #[test]
    fn pipeline_fsk4() {
        run_case(Mod::Fsk, 4, LineCode::Nrz, None, -10_000.0, 0.01);
    }

    #[test]
    fn known_bits_and_reframe() {
        let mut r = Rng::new(21);
        let st: Vec<Bits> = (0..6)
            .map(|_| {
                let mut f: Bits = (0..16).map(|k| ((k & 1) ^ 1) as u8).collect();
                f.extend(string_to_bits("1100101011110000"));
                f.extend(rand_bits(&mut r, 64));
                f
            })
            .collect();
        let ab = analyse_bits(&st, 1200.0);
        assert_eq!(ab.frame.frames.len(), 6);
        assert_eq!(ab.frame.frame_bits, 64);
        let mut rf = ab.clone();
        // The payload is random: NRZ and NRZI both fit it. The user picks
        // NRZ, then gives the sync word and the length.
        apply_line_code(
            &mut rf,
            &LineCodeGuess {
                code: LineCode::Nrz,
                ..ab.line
            },
        );
        reframe(&mut rf, &string_to_bits("11110000"), 32);
        assert!(
            rf.frame.frames.len() >= 6 && rf.frame.frame_bits == 32,
            "{} frames of {} bits, line {:?}",
            rf.frame.frames.len(),
            rf.frame.frame_bits,
            ab.line
        );
    }

    #[test]
    fn export_round_trip() {
        let g = spec(Mod::Fsk, 2, 250_000.0, 9600.0);
        let (x, _) = generate(&g);
        let mut a = analyse(&x, g.fs, &Options::default());
        a.notes = "line 1\n\"quoted\"".into();
        a.name = "test signal".into();
        let j: serde_json::Value = serde_json::from_str(&export::to_mode_json(&a)).unwrap();
        assert_eq!(j["format"], "rusty-air-sdr-signal-description");
        assert!((j["modulation"]["symbol_rate"].as_f64().unwrap() - 9600.0).abs() < 50.0);
        assert!(j["sync_word"]["binary"].as_str().unwrap().len() >= 8);
        assert_eq!(j["checksum"]["algorithm"], CHECK_ALGOS[6].name);
        assert!(j["fields"].as_array().unwrap().len() >= 2);
        let b = export::load_analysis_json(&export::save_analysis_json(&a)).unwrap();
        assert_eq!(b.notes, a.notes);
        assert_eq!(b.name, a.name);
        assert_eq!(b.frame.frames, a.frame.frames);
        assert_eq!(b.frame.sync.pattern, a.frame.sync.pattern);
        assert_eq!(b.bits.len(), a.bits.len());
        assert!(!b.checks.is_empty());
        let old = export::save_analysis_json(&a).replace("rusty-air-sdr-signal-description", "onair-signal-description");
        assert_eq!(export::load_analysis_json(&old).unwrap().name, a.name);
        let csv = export::to_csv(&a);
        assert_eq!(csv.matches('\n').count(), a.frame.frames.len() + 1);
        assert!(!export::to_hex_dump(&a).is_empty());
        assert!(export::load_analysis_json("{\"a\": [1, 2,").is_err());
    }

    #[test]
    fn bad_input_does_not_panic() {
        let o = Options::default();
        for x in [
            vec![],
            vec![Cf::new(0.0, 0.0); 100],
            vec![Cf::new(f32::NAN, f32::INFINITY); 5000],
        ] {
            let _ = analyse(&x, 250_000.0, &o);
            let _ = analyse(&x, 0.0, &o);
        }
        let mut r = Rng::new(9);
        let noise: Vec<Cf> = (0..50_000).map(|_| r.noise(1.0)).collect();
        let a = analyse(&noise, 1e6, &o);
        assert!(a.checks.is_empty());
        let _ = analyse_bits(&[], 0.0);
        let _ = analyse_bits(&[vec![1; 3]], 0.0);
    }

    #[test]
    fn bit_helpers() {
        let b = string_to_bits("1010 0011x1");
        assert_eq!(bits_to_string(&b), "101000111");
        assert_eq!(bits_to_hex(&b), "A38");
    }

    /// The evaluation gate of the C++ tests: minimum success rates per stage
    /// on a fixed set of random signals.
    #[test]
    #[ignore = "slow: run with --ignored in release"]
    fn evaluation_gate() {
        let r = testgen::evaluate(36, 1000);
        println!("{}", r.text);
        let need = [
            0.85, 0.85, 0.80, 0.80, 0.80, 0.85, 0.60, 0.60, 0.65, 0.55, 0.70, 0.60,
        ];
        for (s, n) in r.stages.iter().zip(need) {
            if s.tested > 0 {
                assert!(
                    s.ok as f64 / s.tested as f64 >= n,
                    "{}: {} of {}",
                    s.name,
                    s.ok,
                    s.tested
                );
            }
        }
    }
}
