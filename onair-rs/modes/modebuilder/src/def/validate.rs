// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The checks of meaning.

use super::*;

/// The checks of meaning (`parse_definition` runs them too).
pub fn validate(d: &Definition) -> Vec<Issue> {
    let mut out = Vec::new();
    let mut c = Ctx { out: &mut out };
    if d.modulation == Mod::Ofdm {
        c.err(
            "modulation.type",
            "OFDM definitions are not supported by this version (see the README)",
        );
    }
    if d.symbol_rate <= 0.0 {
        c.err("modulation.symbol_rate", "required, a number above 0");
    }
    if d.sync.bits < 1 {
        c.err("sync.word", "required");
    }
    if d.sync_max_errors * 4 > d.sync.bits {
        c.err(
            "sync.max_errors",
            format!(
                "at most a quarter of the sync word's bits ({})",
                d.sync.bits / 4
            ),
        );
    }
    if d.sync.bits > 0 && d.sync.bits < 8 {
        c.warn(
            "sync.word",
            "a sync word under 8 bits is found by chance in noise very often",
        );
    }
    let bw = d.bandwidth();
    if d.sample_rate < bw * 1.1 {
        c.err(
            "sample_rate",
            format!("must be above the filter bandwidth ({} Hz)", bw as i64),
        );
    }
    if d.sample_rate < 4.0 * d.symbol_rate {
        c.err("sample_rate", "must be at least 4 x the symbol rate");
    }
    if d.walsh_k != 0 {
        if !(2..=6).contains(&d.walsh_k) {
            c.err("walsh.k", "2 to 6");
        }
        if d.len_mode == LenMode::EndFlag {
            c.err(
                "walsh",
                "not with an end flag (the flag would be spread too)",
            );
        }
    }
    if d.cycle_symbols > 0 {
        let ex = stage::line_expansion(d.line);
        let chips = d.cycle_symbols as f64 * f64::from(d.bits_per_symbol());
        if matches!(d.line, Line::B4b5 | Line::B8b10 | Line::Miller) {
            c.err(
                "cycle",
                "cyclic framing needs a plain line code: NRZ, NRZI or a Manchester type",
            );
        } else if (chips / ex - (chips / ex).round()).abs() > 1e-9 {
            c.err(
                "cycle.symbols",
                "must hold a whole number of bits (a multiple of 2 for Manchester)",
            );
        } else {
            let need = (f64::from(d.sync.bits)
                + stage::chip_bits(d, stage::coded_bits(d, d.longest_frame_bytes() * 8)) as f64)
                * ex
                / f64::from(d.bits_per_symbol());
            if d.len_mode == LenMode::EndFlag {
                c.err("cycle", "not with an end flag");
            } else if (d.cycle_symbols as f64) < need {
                c.err(
                    "cycle.symbols",
                    format!(
                        "too short: the sync word and the longest frame need {} symbols",
                        need.ceil() as i64
                    ),
                );
            }
        }
    }
    if d.payload_kind != PayloadKind::None {
        let pl = d.payload_bytes().len();
        if pl == 0 {
            c.err("payload", "empty (a hex payload needs pairs of hex digits)");
        }
        if d.len_mode == LenMode::Fixed && d.payload_offset + pl + d.crc_bytes() > d.fixed_bytes {
            c.warn("payload", "longer than the frame: the end is cut off");
        }
    }
    if d.offset_hz.abs() + bw / 2.0 > d.sample_rate / 2.0 {
        c.err(
            "modulation.offset_hz",
            "the signal does not fit in the sample rate",
        );
    }
    if matches!(d.modulation, Mod::Fsk | Mod::Gfsk) && d.deviation() * 2.0 > bw {
        c.warn(
            "filter.bandwidth_hz",
            "narrower than the FSK tones (2 x deviation): the outer tones are cut",
        );
    }
    let ps = d.pulse_shape();
    if ps == Pulse::Gaussian && d.modulation == Mod::Psk {
        c.err(
            "filter.pulse",
            "gaussian is for FSK; PSK takes none, rrc or rc",
        );
    }
    if matches!(ps, Pulse::Rrc | Pulse::Rc) && d.is_fsk() {
        c.err(
            "filter.pulse",
            "rrc and rc are for PSK and ASK; FSK takes none or gaussian",
        );
    }
    if d.line == Line::B8b10
        && (!d.sync.bits.is_multiple_of(8) || !d.preamble.bits.is_multiple_of(8))
    {
        c.err(
            "line_code",
            "8b10b codes whole bytes: the preamble and sync word must be multiples of 8 bits",
        );
    }
    if d.line == Line::B4b5
        && (!d.sync.bits.is_multiple_of(4) || !d.preamble.bits.is_multiple_of(4))
    {
        c.err(
            "line_code",
            "4b5b codes nibbles: the preamble and sync word must be multiples of 4 bits",
        );
    }
    let max_b = d.longest_frame_bytes();
    if d.len_mode == LenMode::LengthField {
        if d.min_bytes > d.max_bytes {
            c.err("frame.length.min_bytes", "more than max_bytes");
        }
        if (d.len_offset_bits + d.len_width_bits) as usize > d.max_bytes * 8 {
            c.err(
                "frame.length.offset_bits",
                "the length field is outside the longest frame",
            );
        }
    }
    if d.len_mode == LenMode::EndFlag {
        if d.fec != Fec::None {
            c.err(
                "fec",
                "FEC cannot be used with an end flag (the length is not known before decoding)",
            );
        }
        if d.il_rows > 0 {
            c.err(
                "interleaver",
                "an interleaver cannot be used with an end flag",
            );
        }
        if d.flag.bits < 4 {
            c.err("frame.length.flag", "at least 4 bits");
        }
    }
    if d.fec == Fec::ReedSolomon && d.rs_k >= d.rs_n {
        c.err("fec.k", "must be less than n");
    }
    if d.fec == Fec::Repetition && d.rep_n.is_multiple_of(2) {
        c.warn(
            "fec.n",
            "an even count cannot break a tie: ties are read as 0",
        );
    }
    let cb = d.crc_bytes();
    if cb > 0 {
        let min_b = if d.len_mode == LenMode::Fixed {
            d.fixed_bytes
        } else {
            d.min_bytes
        };
        if cb > min_b {
            c.err(
                "crc",
                format!("the check value ({cb} bytes) does not fit in the shortest frame ({min_b} bytes)"),
            );
        }
        if d.crc_position >= 0 && d.crc_position as usize + cb > min_b {
            c.err("crc.position", "outside the shortest frame");
        }
        if d.crc_from >= min_b {
            c.err("crc.from_byte", "outside the shortest frame");
        }
    }
    for (i, f) in d.fields.iter().enumerate() {
        let pp = format!("fields[{i}]");
        let end = f.offset_bits as usize + f.width_bits as usize;
        if end > max_b * 8 {
            c.err(
                &pp,
                format!(
                    "\"{}\" ends at bit {end}, after the longest frame ({} bits)",
                    f.name,
                    max_b * 8
                ),
            );
        }
        if d.fields[..i].iter().any(|g| g.name == f.name) {
            c.err(
                format!("{pp}.name"),
                format!("\"{}\" is used twice", f.name),
            );
        }
    }
    for (i, r) in d.display.iter().enumerate() {
        let t = &r.tmpl;
        let mut rest = t.as_str();
        while let Some(p) = rest.find('{') {
            let Some(e) = rest[p..].find('}') else {
                c.err("display", "a { without }");
                break;
            };
            let key = &rest[p + 1..p + e];
            let key = key.split('.').next().unwrap_or("");
            if !matches!(key, "_crc" | "_len" | "_hex" | "_payload")
                && !d.fields.iter().any(|f| f.name == key)
            {
                c.warn("display", format!("{{{key}}} is not a field"));
            }
            rest = &rest[p + e + 1..];
        }
        if !r.when_field.is_empty() && !d.fields.iter().any(|f| f.name == r.when_field) {
            c.err(
                format!("display[{i}].when.field"),
                format!("\"{}\" is not a field", r.when_field),
            );
        }
    }
    out
}
