// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parsing of the top level, the modulation, the scrambler and the frame.

use super::*;

pub(super) fn parse_into(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    c.keys(
        root,
        "",
        &[
            "walsh",
            "cycle",
            "payload",
            "rusty_air_sdr_mode",
            "id",
            "name",
            "description",
            "frequency_mhz",
            "sample_rate",
            "modulation",
            "filter",
            "line_code",
            "polarity",
            "bit_order",
            "preamble",
            "sync",
            "scrambler",
            "frame",
            "fec",
            "interleaver",
            "crc",
            "fields",
            "display",
            "show_bad_frames",
            "squelch_db",
            "comment",
            "source",
        ],
    );
    match root.get("rusty_air_sdr_mode") {
        None => c.err(
            "rusty_air_sdr_mode",
            "required: the format version, 1 (\"rusty_air_sdr_mode\": 1)",
        ),
        Some(v) => match v.as_f64() {
            Some(n) if n >= 1.0 && n.floor() == n => {
                if n > FORMAT_VERSION as f64 {
                    c.err(
                        "rusty_air_sdr_mode",
                        format!(
                            "version {n} is newer than this RustyAirSDR reads ({FORMAT_VERSION}): update RustyAirSDR"
                        ),
                    );
                }
            }
            _ => c.err("rusty_air_sdr_mode", "must be the format version, 1"),
        },
    }
    d.name = c.str(root, "", "name", "");
    if d.name.is_empty() {
        c.err("name", "required");
    }
    d.id = c.str(root, "", "id", "");
    if d.id.is_empty() {
        d.id = make_id(&d.name);
    } else if d.id.len() > 48
        || !d
            .id
            .chars()
            .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || ch == '-' || ch == '_')
    {
        c.err("id", "only a-z 0-9 - _, at most 48 characters");
    }
    d.description = c.str(root, "", "description", "");
    d.freq_mhz = c.num(root, "", "frequency_mhz", 433.92, 0.001, 300_000.0, false);
    d.sample_rate = c.num(root, "", "sample_rate", 250_000.0, 1000.0, 100e6, false);
    d.show_bad_frames = c.flag(root, "", "show_bad_frames", false);
    d.squelch_db = c.num(root, "", "squelch_db", 6.0, 0.0, 60.0, false);
    match c.str(root, "", "polarity", "auto").to_lowercase().as_str() {
        "normal" => d.polarity = Polarity::Normal,
        "inverted" => d.polarity = Polarity::Inverted,
        "auto" => d.polarity = Polarity::Auto,
        _ => c.err("polarity", "normal, inverted or auto"),
    }
    match c.str(root, "", "bit_order", "msb").to_lowercase().as_str() {
        "msb" => d.lsb_first = false,
        "lsb" => d.lsb_first = true,
        _ => c.err("bit_order", "msb or lsb"),
    }
    parse_modulation(c, root, d);
    if let Some(f) = c.obj(root, "", "filter") {
        let pp = "filter";
        c.keys(f, pp, &["bandwidth_hz", "pulse", "rolloff"]);
        d.bandwidth_hz = c.num(f, pp, "bandwidth_hz", 0.0, 0.0, 50e6, false);
        if f.contains_key("pulse") {
            d.pulse_set = true;
            match c.str(f, pp, "pulse", "none").to_lowercase().as_str() {
                "none" | "rect" | "rectangular" => d.pulse = Pulse::None,
                "rrc" => d.pulse = Pulse::Rrc,
                "rc" => d.pulse = Pulse::Rc,
                "gaussian" => d.pulse = Pulse::Gaussian,
                _ => {
                    c.err("filter.pulse", "none, rrc, rc or gaussian");
                    d.pulse_set = false;
                }
            }
        }
        d.rolloff = c.num(f, pp, "rolloff", 0.35, 0.05, 1.0, false);
    }
    if let Some(l) = root.get("line_code") {
        let pp = "line_code";
        let t = match l {
            Value::String(s) => s.clone(),
            Value::Object(o) => {
                c.keys(o, pp, &["type", "toggle_on"]);
                d.nrzi_toggle_on = c.inum(o, pp, "toggle_on", 0, 0, 1, false) as u8;
                c.str(o, pp, "type", "NRZ")
            }
            _ => {
                c.err(pp, "an object { \"type\": ... }");
                String::new()
            }
        };
        match t.to_lowercase().as_str() {
            "nrz" | "" => d.line = Line::Nrz,
            "nrzi" | "nrz-s" => d.line = Line::Nrzi,
            "differential" | "nrz-m" => {
                d.line = Line::Nrzi;
                d.nrzi_toggle_on = 1;
            }
            "manchester" | "manchester-ieee" => d.line = Line::Manchester,
            "manchester-thomas" => d.line = Line::ManchesterThomas,
            "differential-manchester" => d.line = Line::DiffManchester,
            "miller" => d.line = Line::Miller,
            "4b5b" => d.line = Line::B4b5,
            "8b10b" => d.line = Line::B8b10,
            other => c.err(
                "line_code.type",
                format!("\"{other}\" is not NRZ, NRZI, Differential, Manchester, Manchester-Thomas, Differential-Manchester, Miller, 4b5b or 8b10b"),
            ),
        }
    }
    if let Some(pm) = c.obj(root, "", "preamble") {
        c.keys(pm, "preamble", &["pattern", "bits"]);
        let bits = c.inum(pm, "preamble", "bits", 0, 0, 4096, false) as u32;
        if let Some(pv) = pm.get("pattern") {
            match read_pattern(pv, 0) {
                Err(why) => c.err("preamble.pattern", why),
                Ok(one) => {
                    d.preamble = one;
                    let want = if bits > 0 { bits } else { one.bits };
                    if want != one.bits {
                        // a long preamble: the pattern repeats to "bits"
                        let pb = one.to_bits();
                        let nb = want.min(64);
                        let mut v = 0u64;
                        for i in 0..nb as usize {
                            v = (v << 1) | u64::from(pb[i % pb.len()]);
                        }
                        d.preamble = BitPattern { value: v, bits: nb };
                        if bits > 64 {
                            c.warn(
                                "preamble.bits",
                                "the generator sends at most 64 preamble bits",
                            );
                        }
                    }
                }
            }
        } else if bits > 0 {
            let nb = bits.min(64);
            let mut v = 0u64;
            for i in 0..nb {
                v = (v << 1) | u64::from((i + 1) & 1);
            }
            d.preamble = BitPattern { value: v, bits: nb };
        }
    } else {
        d.preamble = BitPattern {
            value: 0xAAAA_AAAA,
            bits: 32,
        };
    }
    if let Some(s) = c.obj(root, "", "sync") {
        c.keys(s, "sync", &["word", "bits", "max_errors"]);
        let bits = c.inum(s, "sync", "bits", 0, 0, 64, false) as u32;
        match s.get("word") {
            Some(w) => match read_pattern(w, bits) {
                Ok(p) => d.sync = p,
                Err(why) => c.err("sync.word", why),
            },
            None => c.err("sync.word", "required"),
        }
        d.sync_max_errors = c.inum(s, "sync", "max_errors", 0, 0, 16, false) as u32;
    } else if d.modulation != Mod::Ofdm {
        c.err("sync", "required: { \"word\": \"0x2DD4\", \"bits\": 16 }");
    }
    if let Some(w) = c.obj(root, "", "walsh") {
        c.keys(w, "walsh", &["k"]);
        d.walsh_k = c.inum(w, "walsh", "k", 3, 2, 6, false) as u32;
    }
    if let Some(cy) = c.obj(root, "", "cycle") {
        c.keys(cy, "cycle", &["symbols", "flywheel_misses"]);
        d.cycle_symbols = c.inum(cy, "cycle", "symbols", 0, 8, 1_000_000, true) as usize;
        d.flywheel_misses = c.inum(cy, "cycle", "flywheel_misses", 3, 0, 100, false) as u32;
    }
    if let Some(pl) = c.obj(root, "", "payload") {
        c.keys(pl, "payload", &["text", "hex", "offset_bytes"]);
        let has_t = pl.contains_key("text");
        let has_h = pl.contains_key("hex");
        if has_t == has_h {
            c.err("payload", "give either \"text\" or \"hex\"");
        } else if has_t {
            d.payload_kind = PayloadKind::Text;
            d.payload_data = c.str(pl, "payload", "text", "");
        } else {
            d.payload_kind = PayloadKind::Hex;
            d.payload_data = c.str(pl, "payload", "hex", "");
        }
        d.payload_offset = c.inum(pl, "payload", "offset_bytes", 0, 0, 4096, false) as usize;
    }
    parse_scrambler(c, root, d);
    parse_frame(c, root, d);
    parse_fec(c, root, d);
    if let Some(il) = c.obj(root, "", "interleaver") {
        c.keys(il, "interleaver", &["rows", "cols"]);
        d.il_rows = c.inum(il, "interleaver", "rows", 0, 0, 1024, false) as usize;
        d.il_cols = c.inum(il, "interleaver", "cols", 0, 0, 1024, false) as usize;
        if (d.il_rows == 0) != (d.il_cols == 0) {
            c.err(
                "interleaver",
                "rows and cols both above 0, or both 0 (none)",
            );
        }
    }
    parse_crc(c, root, d);
    parse_fields(c, root, d);
    parse_display(c, root, d);
}

pub(super) fn parse_modulation(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(m) = c.obj(root, "", "modulation") else {
        if !root.contains_key("modulation") {
            c.err("modulation", "required");
        }
        return;
    };
    let pp = "modulation";
    c.keys(
        m,
        pp,
        &[
            "type",
            "order",
            "symbol_rate",
            "deviation_hz",
            "bt",
            "differential",
            "gray",
            "symbol_map",
            "offset_hz",
            "fft_size",
            "cyclic_prefix",
            "used_carriers",
            "pilot_every",
            "carrier_delay_symbols",
        ],
    );
    let t = c.str(m, pp, "type", "").to_lowercase();
    match t.as_str() {
        "ook" => d.modulation = Mod::Ook,
        "ask" => d.modulation = Mod::Ask,
        "fsk" | "2fsk" | "4fsk" | "8fsk" => d.modulation = Mod::Fsk,
        "gfsk" => d.modulation = Mod::Gfsk,
        "gmsk" | "msk" => d.modulation = Mod::Gmsk,
        "psk" | "bpsk" | "qpsk" | "8psk" => d.modulation = Mod::Psk,
        "ofdm" => d.modulation = Mod::Ofdm,
        "" => c.err(
            "modulation.type",
            "required: OOK, ASK, FSK, GFSK, GMSK, PSK or OFDM",
        ),
        other => c.err(
            "modulation.type",
            format!("\"{other}\" is not one of OOK, ASK, FSK, GFSK, GMSK, PSK, OFDM"),
        ),
    }
    let def_order = match t.as_str() {
        "4fsk" | "qpsk" => 4,
        "8fsk" | "8psk" => 8,
        _ => 2,
    };
    d.order = c.inum(m, pp, "order", def_order, 2, 8, false) as u32;
    if ![2, 4, 8].contains(&d.order) {
        c.err("modulation.order", "2, 4 or 8");
        d.order = 2;
    }
    if matches!(d.modulation, Mod::Ook | Mod::Gmsk) && d.order != 2 {
        c.err(
            "modulation.order",
            format!("{} has 2 levels", d.modulation.name()),
        );
    }
    if d.modulation == Mod::Ask && d.order == 8 {
        c.err("modulation.order", "ASK: 2 or 4 levels");
    }
    d.symbol_rate = c.num(m, pp, "symbol_rate", 0.0, 1.0, 10e6, true);
    d.deviation_hz = c.num(m, pp, "deviation_hz", 0.0, 0.0, 10e6, false);
    let bt_def = if d.modulation == Mod::Gmsk { 0.3 } else { 0.5 };
    d.bt = c.num(m, pp, "bt", bt_def, 0.1, 2.0, false);
    d.differential = c.flag(m, pp, "differential", false);
    if d.differential && d.modulation != Mod::Psk {
        c.err("modulation.differential", "only for PSK");
    }
    d.gray = c.flag(m, pp, "gray", true);
    d.offset_hz = c.num(m, pp, "offset_hz", 0.0, -50e6, 50e6, false);
    if let Some(sm) = m.get("symbol_map") {
        match sm {
            Value::Array(a) => {
                let mm = d.levels();
                let mut ok = a.len() == mm as usize;
                let mut seen = vec![false; mm as usize];
                for e in a {
                    match e.as_u64() {
                        Some(v) if v < u64::from(mm) && !seen[v as usize] => {
                            seen[v as usize] = true;
                            d.symbol_map.push(v as u32);
                        }
                        _ => ok = false,
                    }
                }
                if !ok {
                    d.symbol_map.clear();
                    c.err(
                        "modulation.symbol_map",
                        format!("must list each of 0..{} once ({mm} levels)", mm - 1),
                    );
                }
            }
            _ => c.err("modulation.symbol_map", "a list of numbers"),
        }
    }
}

pub(super) fn parse_scrambler(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(s) = c.obj(root, "", "scrambler") else {
        return;
    };
    let pp = "scrambler";
    c.keys(s, pp, &["type", "taps", "poly", "seed", "length"]);
    match c.str(s, pp, "type", "none").to_lowercase().as_str() {
        "none" => d.scrambler = Scrambler::None,
        "additive" => d.scrambler = Scrambler::Additive,
        "multiplicative" | "self-synchronising" | "self-synchronizing" => {
            d.scrambler = Scrambler::Multiplicative
        }
        _ => c.err("scrambler.type", "none, additive or multiplicative"),
    }
    if let Some(tp) = s.get("taps") {
        match tp {
            Value::Array(a) => {
                for e in a {
                    match e.as_u64() {
                        Some(t) if (1..=32).contains(&t) => d.taps.push(t as u32),
                        _ => {
                            c.err("scrambler.taps", "taps are 1 to 32");
                            break;
                        }
                    }
                }
            }
            _ => c.err("scrambler.taps", "a list like [7, 4]"),
        }
    } else if s.contains_key("poly") {
        let poly = c.u32(s, pp, "poly", 0);
        for t in (1..32).rev() {
            if (poly >> t) & 1 != 0 {
                d.taps.push(t);
            }
        }
    }
    d.taps.sort_unstable_by(|a, b| b.cmp(a));
    d.taps.dedup();
    if d.scrambler != Scrambler::None && d.taps.is_empty() {
        c.err(
            "scrambler.taps",
            "required: the feedback taps, e.g. [7, 4] or \"poly\": \"0x90\"",
        );
    }
    d.seed = c.u32(s, pp, "seed", 0xFFFF_FFFF);
}

pub(super) fn parse_frame(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(f) = c.obj(root, "", "frame") else {
        if !root.contains_key("frame") {
            c.err(
                "frame",
                "required: { \"length\": { \"mode\": \"fixed\", \"bytes\": 8 } }",
            );
        }
        return;
    };
    c.keys(f, "frame", &["length"]);
    let Some(Value::Object(l)) = f.get("length") else {
        c.err(
            "frame.length",
            "required: { \"mode\": \"fixed\", \"bytes\": 8 }",
        );
        return;
    };
    let pp = "frame.length";
    c.keys(
        l,
        pp,
        &[
            "mode",
            "bytes",
            "offset_bits",
            "width_bits",
            "multiplier",
            "adjust",
            "min_bytes",
            "max_bytes",
            "flag",
            "flag_bits",
            "bit_stuffing",
        ],
    );
    match c.str(l, pp, "mode", "fixed").to_lowercase().as_str() {
        "fixed" => {
            d.len_mode = LenMode::Fixed;
            d.fixed_bytes = c.inum(l, pp, "bytes", 8, 1, 4096, true) as usize;
        }
        "length_field" => {
            d.len_mode = LenMode::LengthField;
            d.len_offset_bits = c.inum(l, pp, "offset_bits", 0, 0, 32768, true) as u32;
            d.len_width_bits = c.inum(l, pp, "width_bits", 8, 1, 24, true) as u32;
            d.len_multiplier = c.num(l, pp, "multiplier", 1.0, 0.001, 1024.0, false);
            d.len_adjust = c.inum(l, pp, "adjust", 0, -4096, 4096, false) as i32;
            d.min_bytes = c.inum(l, pp, "min_bytes", 1, 1, 4096, false) as usize;
            d.max_bytes = c.inum(l, pp, "max_bytes", 255, 1, 4096, true) as usize;
        }
        "end_flag" => {
            d.len_mode = LenMode::EndFlag;
            let fb = c.inum(l, pp, "flag_bits", 0, 0, 64, false) as u32;
            match l.get("flag") {
                Some(fv) => match read_pattern(fv, fb) {
                    Ok(p) => d.flag = p,
                    Err(why) => c.err("frame.length.flag", why),
                },
                None => c.err(
                    "frame.length.flag",
                    "required: the end flag pattern, e.g. \"0x7E\"",
                ),
            }
            d.max_bytes = c.inum(l, pp, "max_bytes", 255, 1, 4096, false) as usize;
            d.min_bytes = c.inum(l, pp, "min_bytes", 1, 1, 4096, false) as usize;
            d.bit_stuffing = c.flag(l, pp, "bit_stuffing", false);
        }
        _ => c.err("frame.length.mode", "fixed, length_field or end_flag"),
    }
}
