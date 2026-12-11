// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: a workbench for working out an unknown digital signal.
//! Pipeline: bursts, demodulator, baud rate, bit slicer (clock recovery),
//! line coding, preamble and sync, bytes, CRC search, field analysis,
//! export. Each stage is a plain function. Nothing here decrypts anything:
//! an encrypted payload shows up as bytes with high entropy.
//!
//! Signal Lab ([`crate::signallab`]) does the same job with other methods
//! (symbol recovery with timing and carrier loops, a larger checksum search
//! over bit positions); Protocol Lab works on bytes and solves unknown CRC
//! polynomials.

pub mod crc;
pub mod demod;
pub mod fields;
pub mod frame;
pub mod pipeline;
pub mod testgen;

pub use crc::{CRC_CATALOG, CrcHit, CrcModel, CrcOptions, crc_compute, search_crc};
pub use demod::{BaudEstimate, Burst, BurstParams, Demod, Soft};
pub use fields::{FieldKind, FieldReport};
pub use frame::{Coding, SyncInfo};
pub use pipeline::{AnalyseOptions, Candidate, Report, analyse, analyse_packets, best_confident};

use serde_json::{Value, json};

/// The protocol description (JSON, `rusty-air-sdr-protocol-lab` version 1).
pub fn protocol_json(c: &Candidate, f: &FieldReport, name: &str, fs: f64) -> String {
    let bits = |b: &[u8]| -> String {
        b.iter()
            .map(|v| if v & 1 == 1 { '1' } else { '0' })
            .collect()
    };
    let mn = c.packets.iter().map(|p| p.len()).min().unwrap_or(0);
    let mx = c.packets.iter().map(|p| p.len()).max().unwrap_or(0);
    let crc = match c
        .crc
        .iter()
        .find(|h| h.total >= 3 && h.matches * 10 >= h.total * 6)
    {
        None => Value::Null,
        Some(h) => json!({
            "name": h.name, "is_checksum": h.is_checksum, "width": h.width,
            "poly": format!("0x{:X}", h.poly), "init": format!("0x{:X}", h.init), "xorout": format!("0x{:X}", h.xorout),
            "refin": h.refin, "refout": h.refout, "value_big_endian": h.crc_big_endian,
            "first_covered_byte": h.data_start, "bytes_after_crc": h.end_slack,
            "verified_packets": h.matches, "of": h.total,
        }),
    };
    let mut fields = Vec::new();
    let mut i = 0;
    while i < f.cols.len() {
        let kind = f.cols[i].kind;
        let mut k = i;
        while k + 1 < f.cols.len()
            && f.cols[k + 1].kind == kind
            && kind != FieldKind::Counter
            && kind != FieldKind::Enum
        {
            k += 1;
        }
        let mut v = json!({"offset_bytes": i, "length_bytes": k - i + 1, "kind": kind.name()});
        if kind == FieldKind::Constant {
            v["value_hex"] = json!(
                f.cols[i..=k]
                    .iter()
                    .map(|c| format!("{:02X}", c.constant_value))
                    .collect::<String>()
            );
        }
        if kind == FieldKind::Counter {
            v["step"] = json!(f.cols[i].counter_step);
        }
        v["entropy_bits_per_byte"] = json!(f.cols[i].entropy);
        fields.push(v);
        i = k + 1;
    }
    let j = json!({
        "format": "rusty-air-sdr-protocol-lab",
        "version": 1,
        "name": name,
        "modulation": c.demod.name(),
        "symbol_rate_baud": (c.baud * 1000.0).round() / 1000.0,
        "levels": c.levels,
        "inverted": c.invert,
        "line_coding": c.coding.name(),
        "byte_order": if c.lsb_first { "lsb_first" } else { "msb_first" },
        "sample_rate_hz": fs,
        "preamble": {"bits": c.sync.preamble_bits, "pattern": bits(&c.sync.preamble_pattern)},
        "sync_word_bits": bits(&c.sync.sync),
        "whitening": if c.whitening.is_empty() { Value::Null } else { json!(c.whitening) },
        "length_bytes": {"min": mn, "max": mx, "fixed": mn == mx, "counts_from_sync_start": true},
        "crc": crc,
        "fields": fields,
        "notes": "Made by the RustyAirSDR Protocol lab from captured packets. Field kinds are guesses from the packets seen; nothing is decrypted.",
    });
    serde_json::to_string_pretty(&j).unwrap_or_default()
}

/// An rtl_433 "-X" flex decoder line, best effort (not run against rtl_433).
pub fn rtl433_spec(c: &Candidate, name: &str) -> String {
    if matches!(c.demod, Demod::Fsk4 | Demod::Psk2 | Demod::Psk4)
        || matches!(
            c.coding,
            Coding::Hdlc | Coding::Nrzi | Coding::DiffManchester
        )
    {
        return format!(
            "# rtl_433 flex decoders cover plain two-level signals (PCM, PWM, Manchester); this one ({}, {}) needs a C decoder: use the protocol JSON as the description.\n",
            c.demod.name(),
            c.coding.name()
        );
    }
    let ook = matches!(c.demod, Demod::Ook | Demod::Am);
    let man = matches!(c.coding, Coding::ManchesterIeee | Coding::ManchesterThomas);
    let sym_us = 1e6 / if c.baud > 0.0 { c.baud } else { 1.0 };
    let mut pre = String::new();
    if !c.sync.sync.is_empty() {
        let mut b = c.sync.sync.clone();
        while !b.len().is_multiple_of(4) {
            b.push(0);
        }
        let hex: String = b
            .chunks(4)
            .take(8)
            .map(|q| format!("{:X}", q[0] * 8 + q[1] * 4 + q[2] * 2 + q[3]))
            .collect();
        pre = format!(",preamble={{{}}}{}", c.sync.sync.len(), hex);
    }
    let safe: String = name
        .chars()
        .map(|ch| if ch == ',' || ch == ' ' { '_' } else { ch })
        .collect();
    let modu = match (man, ook) {
        (true, true) => "OOK_MC_ZEROBIT",
        (true, false) => "FSK_MC_ZEROBIT",
        (false, true) => "OOK_PCM",
        (false, false) => "FSK_PCM",
    };
    format!(
        "-X \"n={safe},m={modu},s={:.0},l={:.0},r={:.0}{pre}{}\"\n# Best effort: s and l are the symbol length in microseconds, r the gap that ends a packet. Check the option names against the rtl_433 flex decoder\n# documentation of your version; nothing here has been run against rtl_433.\n",
        sym_us,
        sym_us,
        (sym_us * 20.0).max(1000.0),
        if c.invert || c.coding == Coding::ManchesterThomas {
            ",invert"
        } else {
            ""
        }
    )
}

/// One packet per line, in bits.
pub fn packet_text(c: &Candidate) -> String {
    let mut s = String::new();
    for p in &c.packets {
        for v in p {
            for k in (0..8).rev() {
                s.push(if (v >> k) & 1 == 1 { '1' } else { '0' });
            }
        }
        s.push('\n');
    }
    s
}

/// Bit text (0 / 1, one packet per line; other characters are ignored) or
/// hex text (lines with hex digits only) to bit packets.
pub fn parse_packets(text: &str) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    for line in text.lines() {
        let t: String = line.chars().filter(|c| !c.is_whitespace()).collect();
        if t.is_empty() {
            continue;
        }
        if t.chars().all(|c| c == '0' || c == '1') {
            out.push(t.bytes().map(|c| c - b'0').collect());
        } else if t.chars().all(|c| c.is_ascii_hexdigit()) {
            let mut b = Vec::new();
            for c in t.chars() {
                let v = c.to_digit(16).unwrap_or(0) as u8;
                for k in (0..4).rev() {
                    b.push((v >> k) & 1);
                }
            }
            out.push(b);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::testgen::{GenOptions, TestProto, generate_test_signal};
    use super::*;
    use crate::util::{Cf, Rng};

    fn check(
        p: TestProto,
        g: &GenOptions,
        want_demod: Demod,
        coding: Coding,
        baud: f64,
        crc: &str,
        whitened: bool,
    ) {
        let (iq, sent) = generate_test_signal(p, g);
        let t = std::time::Instant::now();
        let r = analyse(&iq, g.fs, &AnalyseOptions::default());
        let tag = format!("{} fs {} scale {}", p.name(), g.fs, g.baud_scale);
        assert_eq!(r.bursts.len(), g.packets, "{tag}");
        let c = r
            .candidates
            .first()
            .unwrap_or_else(|| panic!("{tag}: {}", r.note));
        assert_eq!(c.demod, want_demod, "{tag}");
        let all: Vec<String> = r
            .candidates
            .iter()
            .map(|c| {
                format!(
                    "{:?} {:.0} Bd score {:.1} crc {:?} sync {}",
                    c.coding,
                    c.baud,
                    c.score,
                    c.crc.first().map(|h| h.name.clone()),
                    c.sync.total
                )
            })
            .collect();
        assert_eq!(c.coding, coding, "{tag}: {all:#?}");
        assert!(
            (c.baud - baud).abs() < baud * 0.03,
            "{tag}: baud {}",
            c.baud
        );
        assert!(
            !c.crc.is_empty()
                && c.crc[0].matches + 2 >= g.packets
                && c.crc[0].name.starts_with(crc),
            "{tag}: crc {:?}",
            c.crc.first().map(|h| &h.name)
        );
        assert_eq!(c.whitening.is_empty(), !whitened, "{tag}");
        if p != TestProto::ManchesterOok && p != TestProto::HdlcFsk {
            let exact = sent
                .iter()
                .filter(|s| {
                    c.packets
                        .iter()
                        .any(|q| q.windows(s.len()).any(|w| w == &s[..]))
                })
                .count();
            assert!(exact + 2 >= g.packets, "{tag}: {exact} payloads");
        }
        assert!(t.elapsed().as_secs_f64() < 20.0, "{tag}: too slow");
    }

    #[test]
    fn fsk_crc16() {
        check(
            TestProto::FskCrc16,
            &GenOptions::default(),
            Demod::Fsk2,
            Coding::Nrz,
            4800.0,
            "CRC-16/CCITT-FALSE",
            false,
        );
    }
    #[test]
    fn manchester_ook() {
        check(
            TestProto::ManchesterOok,
            &GenOptions::default(),
            Demod::Ook,
            Coding::ManchesterIeee,
            2000.0,
            "CRC-8 (poly 0x31, init 0)",
            false,
        );
    }
    #[test]
    fn hdlc_fsk() {
        check(
            TestProto::HdlcFsk,
            &GenOptions::default(),
            Demod::Fsk2,
            Coding::Hdlc,
            9600.0,
            "CRC-16/X-25",
            false,
        );
    }
    #[test]
    fn whitened_fsk() {
        check(
            TestProto::WhitenedFsk,
            &GenOptions::default(),
            Demod::Fsk2,
            Coding::Nrz,
            9600.0,
            "CRC-16",
            true,
        );
    }
    #[test]
    fn fsk4_crc8() {
        check(
            TestProto::Fsk4Crc8,
            &GenOptions::default(),
            Demod::Fsk4,
            Coding::Nrz,
            4800.0,
            "CRC-8/NRSC-5",
            false,
        );
    }

    #[test]
    fn clock_error_offset_and_rates() {
        let cases = [
            (TestProto::FskCrc16, 250_000.0, 1.03, 3000.0, 20.0),
            (TestProto::FskCrc16, 96_000.0, 1.0, 0.0, 25.0),
            (TestProto::ManchesterOok, 48_000.0, 1.0, 0.0, 30.0),
            (TestProto::Fsk4Crc8, 250_000.0, 1.02, 5000.0, 25.0),
        ];
        for (p, fs, scale, cfo, snr) in cases {
            let g = GenOptions {
                fs,
                baud_scale: scale,
                cfo_hz: cfo,
                snr_db: snr,
                ..Default::default()
            };
            let (iq, _) = generate_test_signal(p, &g);
            let r = analyse(&iq, fs, &AnalyseOptions::default());
            let ok = r
                .candidates
                .first()
                .is_some_and(|c| best_confident(&c.crc) == Some(0));
            assert!(
                ok,
                "{} fs {fs}: {:?}",
                p.name(),
                r.candidates.first().map(|c| &c.crc)
            );
        }
    }

    #[test]
    fn wide_capture_through_the_channeliser() {
        let g = GenOptions::default();
        let (narrow, _) = generate_test_signal(TestProto::FskCrc16, &g);
        // up-convert by 4 to a 1 MS/s capture at +200 kHz
        let mut wide = Vec::with_capacity(narrow.len() * 4);
        for v in &narrow {
            for _ in 0..4 {
                wide.push(*v);
            }
        }
        let wide = crate::util::mix(&wide, 1e6, 200e3);
        let (sig, rate) = demod::channelise(&wide, 1e6, 200e3, 12_000.0);
        assert!((40_000.0..=100_000.0).contains(&rate), "{rate}");
        let r = analyse(&sig, rate, &AnalyseOptions::default());
        assert_eq!(r.candidates[0].crc[0].name, "CRC-16/CCITT-FALSE");
        assert!(demod::channelise(&[], 1e6, 0.0, 1e4).0.is_empty());
    }

    #[test]
    fn noise_and_one_burst_give_no_candidate() {
        let mut r = Rng::new(3);
        let n: Vec<Cf> = (0..250_000).map(|_| r.noise(0.01)).collect();
        assert!(
            analyse(&n, 250_000.0, &AnalyseOptions::default())
                .candidates
                .is_empty()
        );
        let g = GenOptions {
            packets: 1,
            ..Default::default()
        };
        let (iq, _) = generate_test_signal(TestProto::FskCrc16, &g);
        let r1 = analyse(&iq, g.fs, &AnalyseOptions::default());
        assert!(r1.candidates.is_empty() && !r1.note.is_empty());
        let _ = analyse(
            &[Cf::new(f32::NAN, 1.0); 1000],
            1e5,
            &AnalyseOptions::default(),
        );
        let _ = analyse(&[], 0.0, &AnalyseOptions::default());
    }

    #[test]
    fn known_packets_and_exports() {
        let g = GenOptions::default();
        let (iq, _) = generate_test_signal(TestProto::FskCrc16, &g);
        let r = analyse(&iq, g.fs, &AnalyseOptions::default());
        let c = &r.candidates[0];
        let j = protocol_json(c, &r.fields, "test \"proto\"", g.fs);
        let v: serde_json::Value = serde_json::from_str(&j).unwrap();
        assert!((v["symbol_rate_baud"].as_f64().unwrap() - 4800.0).abs() < 150.0);
        assert!(j.contains("CRC-16/CCITT-FALSE"));
        assert_eq!(v["name"], "test \"proto\"");
        assert!(j.contains("\"kind\": \"counter\""));
        assert!(j.contains("\"0x1021\""));
        let t = packet_text(c);
        assert!(t.contains('\n') && t.chars().all(|ch| ch == '0' || ch == '1' || ch == '\n'));
        let x = rtl433_spec(c, "my sensor");
        assert!(
            x.contains("m=FSK_PCM") && x.contains("n=my_sensor") && x.contains("s=208"),
            "{x}"
        );
        // the bits of the packets, pasted back as text
        let pk = parse_packets(&t);
        let r2 = analyse_packets(&pk, 4800.0, &AnalyseOptions::default());
        assert_eq!(r2.candidates[0].crc[0].name, "CRC-16/CCITT-FALSE");
    }
}
