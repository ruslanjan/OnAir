// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A definition written as JSON (port of `toJson` of
//! core/src/modebuilder/def.cpp): readable, with the keys in the sequence
//! of the documentation. `parse_definition` reads it back to the same
//! definition. The form of the Mode Builder window uses it.

use super::*;
use std::fmt::Write as _;

fn q(s: &str) -> String {
    Value::String(s.to_string()).to_string()
}

fn hex_of(v: u64, digits: usize) -> String {
    format!("\"0x{v:0digits$X}\"")
}

fn num_str(v: f64) -> String {
    if v.floor() == v && v.abs() < 1e15 {
        format!("{v:.0}")
    } else {
        // ten significant digits, without the zeros at the end
        let s = format!("{v:.*e}", 9);
        s.parse::<f64>().map_or(s, |x| x.to_string())
    }
}

fn pattern(p: &BitPattern) -> String {
    if p.bits.is_multiple_of(4) {
        hex_of(p.value, (p.bits / 4) as usize)
    } else {
        let bits: String = p.to_bits().iter().map(|b| if *b == 0 { '0' } else { '1' }).collect();
        format!("\"{bits}\"")
    }
}

/// A pattern as the user types it: "0x2DD4" or "1011".
pub fn pattern_text(p: &BitPattern) -> String {
    if p.bits == 0 {
        return String::new();
    }
    pattern(p).trim_matches('"').to_string()
}

/// Read a pattern that the user typed ("0x2DD4", "0b1011" or "1011").
pub fn parse_pattern_text(text: &str) -> Result<BitPattern, String> {
    read_pattern(&Value::String(text.to_string()), 0)
}

/// The names of the CRC models that `crc_preset` knows.
pub fn crc_preset_names() -> Vec<&'static str> {
    CRC_PRESETS.iter().map(|r| r.name).collect()
}

impl FieldType {
    pub const ALL: [FieldType; 11] = [
        FieldType::Uint,
        FieldType::Int,
        FieldType::Bool,
        FieldType::Enum,
        FieldType::Bitflags,
        FieldType::Ascii,
        FieldType::Bcd,
        FieldType::Float32,
        FieldType::Lat,
        FieldType::Lon,
        FieldType::Hex,
    ];

    pub fn name(self) -> &'static str {
        match self {
            FieldType::Uint => "uint",
            FieldType::Int => "int",
            FieldType::Bool => "bool",
            FieldType::Enum => "enum",
            FieldType::Bitflags => "bitflags",
            FieldType::Ascii => "ascii",
            FieldType::Bcd => "bcd",
            FieldType::Float32 => "float32",
            FieldType::Lat => "lat",
            FieldType::Lon => "lon",
            FieldType::Hex => "hex",
        }
    }
}

/// The shortest cycle (symbols) that holds the sync word and the longest
/// frame. 0 when the definition cannot have a cycle (port of
/// `minCycleSymbols`).
pub fn min_cycle_symbols(d: &Definition) -> usize {
    if d.modulation == Mod::Ofdm || d.len_mode == LenMode::EndFlag || matches!(d.line, Line::B4b5 | Line::B8b10 | Line::Miller) {
        return 0;
    }
    let ex = stage::line_expansion(d.line);
    let bps = f64::from(d.bits_per_symbol());
    let coded = stage::chip_bits(d, stage::coded_bits(d, d.longest_frame_bytes() * 8));
    let need = (f64::from(d.sync.bits) + coded as f64) * ex / bps;
    let first = ((need - 1e-9).ceil() as usize).max(8);
    (first..first + 64)
        .find(|s| {
            let bits = *s as f64 * bps / ex;
            (bits - bits.round()).abs() <= 1e-9
        })
        .unwrap_or(0)
}

fn list<T: ToString>(v: &[T]) -> String {
    v.iter().map(ToString::to_string).collect::<Vec<_>>().join(", ")
}

fn modulation(d: &Definition) -> String {
    let mut m = format!("{{ \"type\": {}", q(d.modulation.name()));
    if matches!(d.modulation, Mod::Fsk | Mod::Psk | Mod::Ask | Mod::Gfsk | Mod::Ofdm) {
        let _ = write!(m, ", \"order\": {}", d.order);
    }
    let _ = write!(m, ", \"symbol_rate\": {}", num_str(d.symbol_rate));
    if matches!(d.modulation, Mod::Fsk | Mod::Gfsk) && d.deviation_hz > 0.0 {
        let _ = write!(m, ", \"deviation_hz\": {}", num_str(d.deviation_hz));
    }
    if matches!(d.modulation, Mod::Gfsk | Mod::Gmsk) {
        let _ = write!(m, ", \"bt\": {}", num_str(d.bt));
    }
    if d.differential {
        m += ", \"differential\": true";
    }
    if !d.gray {
        m += ", \"gray\": false";
    }
    if !d.symbol_map.is_empty() {
        let _ = write!(m, ", \"symbol_map\": [{}]", list(&d.symbol_map));
    }
    if d.offset_hz != 0.0 {
        let _ = write!(m, ", \"offset_hz\": {}", num_str(d.offset_hz));
    }
    m + " }"
}

fn frame(d: &Definition) -> String {
    let f = match d.len_mode {
        LenMode::Fixed => format!("{{ \"mode\": \"fixed\", \"bytes\": {} }}", d.fixed_bytes),
        LenMode::LengthField => {
            let mult = if d.len_multiplier == 1.0 { String::new() } else { format!(", \"multiplier\": {}", num_str(d.len_multiplier)) };
            format!(
                "{{ \"mode\": \"length_field\", \"offset_bits\": {}, \"width_bits\": {}{mult}, \"adjust\": {}, \"min_bytes\": {}, \"max_bytes\": {} }}",
                d.len_offset_bits, d.len_width_bits, d.len_adjust, d.min_bytes, d.max_bytes
            )
        }
        LenMode::EndFlag => format!(
            "{{ \"mode\": \"end_flag\", \"flag\": {}, \"flag_bits\": {}, \"min_bytes\": {}, \"max_bytes\": {}{} }}",
            pattern(&d.flag),
            d.flag.bits,
            d.min_bytes,
            d.max_bytes,
            if d.bit_stuffing { ", \"bit_stuffing\": true" } else { "" }
        ),
    };
    format!("{{ \"length\": {f} }}")
}

fn fec(d: &Definition) -> String {
    let mut f = format!("{{ \"type\": {}", q(d.fec.name()));
    match d.fec {
        Fec::None => {}
        Fec::Repetition => {
            let _ = write!(f, ", \"n\": {}", d.rep_n);
        }
        Fec::Hamming => {
            let _ = write!(f, ", \"code\": \"{},{}\"", d.ham_n, d.ham_k);
        }
        Fec::Convolutional => {
            let polys: Vec<String> = d.conv_polys.iter().map(|p| hex_of(u64::from(*p), 2)).collect();
            let _ = write!(f, ", \"k\": {}, \"polys\": [{}], \"tail\": {}", d.conv_k, polys.join(", "), d.conv_tail);
        }
        Fec::ReedSolomon => {
            let _ = write!(
                f,
                ", \"n\": {}, \"k\": {}, \"symbol_bits\": {}, \"poly\": {}, \"fcr\": {}, \"prim\": {}",
                d.rs_n,
                d.rs_k,
                d.rs_m,
                hex_of(u64::from(d.rs_poly), 0),
                d.rs_fcr,
                d.rs_prim
            );
        }
    }
    f + " }"
}

fn crc(d: &Definition) -> String {
    let mut c = String::from("{ ");
    match d.crc_kind {
        CrcKind::Sum8 => c += "\"preset\": \"SUM8\"",
        CrcKind::Xor8 => c += "\"preset\": \"XOR8\"",
        _ if !d.crc.name.is_empty() && crc_preset(&d.crc.name).is_some_and(|p| p == d.crc) => {
            let _ = write!(c, "\"preset\": {}", q(&d.crc.name));
        }
        _ => {
            let dg = d.crc.width.div_ceil(4) as usize;
            let _ = write!(
                c,
                "\"width\": {}, \"poly\": {}, \"init\": {}, \"xorout\": {}, \"reflect_in\": {}, \"reflect_out\": {}",
                d.crc.width,
                hex_of(u64::from(d.crc.poly), dg),
                hex_of(u64::from(d.crc.init), dg),
                hex_of(u64::from(d.crc.xorout), dg),
                d.crc.refin,
                d.crc.refout
            );
        }
    }
    let _ = write!(c, ", \"from_byte\": {}", d.crc_from);
    if d.crc_to_set {
        let _ = write!(c, ", \"to_byte\": {}", d.crc_to);
    }
    if d.crc_position >= 0 {
        let _ = write!(c, ", \"position\": {}", d.crc_position);
    }
    if d.crc_little {
        c += ", \"byte_order\": \"little\"";
    }
    c + " }"
}

fn field(f: &Field) -> String {
    let mut o = format!(
        "{{ \"name\": {}, \"offset_bits\": {}, \"width_bits\": {}, \"type\": {}",
        q(&f.name),
        f.offset_bits,
        f.width_bits,
        q(f.ty.name())
    );
    if f.little {
        o += ", \"endian\": \"little\"";
    }
    if f.scale != 1.0 {
        let _ = write!(o, ", \"scale\": {}", num_str(f.scale));
    }
    if f.offset != 0.0 {
        let _ = write!(o, ", \"offset\": {}", num_str(f.offset));
    }
    if !f.units.is_empty() {
        let _ = write!(o, ", \"units\": {}", q(&f.units));
    }
    if !f.format.is_empty() {
        let _ = write!(o, ", \"format\": {}", q(&f.format));
    }
    let table = |pairs: Vec<(String, &String)>| -> String {
        let v: Vec<String> = pairs.iter().map(|(k, n)| format!("{}: {}", q(k), q(n))).collect();
        format!("{{ {} }}", v.join(", "))
    };
    if !f.enum_table.is_empty() {
        let _ = write!(o, ", \"enum\": {}", table(f.enum_table.iter().map(|(k, n)| (k.to_string(), n)).collect()));
    }
    if !f.flags.is_empty() {
        let _ = write!(o, ", \"flags\": {}", table(f.flags.iter().map(|(k, n)| (k.to_string(), n)).collect()));
    }
    o + " }"
}

/// The definition as JSON text.
pub fn to_json(d: &Definition) -> String {
    let mut o = String::from("{\n");
    let mut line = |k: &str, v: String| {
        let _ = writeln!(o, "  {}: {v},", q(k));
    };
    line("rusty_air_sdr_mode", FORMAT_VERSION.to_string());
    line("id", q(&d.id));
    line("name", q(&d.name));
    if !d.description.is_empty() {
        line("description", q(&d.description));
    }
    line("frequency_mhz", num_str(d.freq_mhz));
    line("sample_rate", num_str(d.sample_rate));
    line("modulation", modulation(d));
    let mut f = format!("{{ \"bandwidth_hz\": {}", num_str(d.bandwidth_hz));
    if d.pulse_set {
        let name = match d.pulse {
            Pulse::None => "none",
            Pulse::Rrc => "rrc",
            Pulse::Rc => "rc",
            Pulse::Gaussian => "gaussian",
        };
        let _ = write!(f, ", \"pulse\": {}", q(name));
        if matches!(d.pulse, Pulse::Rrc | Pulse::Rc) {
            let _ = write!(f, ", \"rolloff\": {}", num_str(d.rolloff));
        }
    }
    line("filter", f + " }");
    let code = if d.line == Line::Nrzi && d.nrzi_toggle_on != 0 { "Differential" } else { d.line.name() };
    line("line_code", format!("{{ \"type\": {} }}", q(code)));
    line(
        "polarity",
        q(match d.polarity {
            Polarity::Normal => "normal",
            Polarity::Inverted => "inverted",
            Polarity::Auto => "auto",
        }),
    );
    line("bit_order", q(if d.lsb_first { "lsb" } else { "msb" }));
    if d.preamble.bits > 0 {
        line("preamble", format!("{{ \"pattern\": {}, \"bits\": {} }}", pattern(&d.preamble), d.preamble.bits));
    }
    if d.modulation != Mod::Ofdm || d.sync.bits > 0 {
        line("sync", format!("{{ \"word\": {}, \"bits\": {}, \"max_errors\": {} }}", pattern(&d.sync), d.sync.bits, d.sync_max_errors));
    }
    if d.walsh_k != 0 {
        line("walsh", format!("{{ \"k\": {} }}", d.walsh_k));
    }
    if d.cycle_symbols != 0 {
        line("cycle", format!("{{ \"symbols\": {}, \"flywheel_misses\": {} }}", d.cycle_symbols, d.flywheel_misses));
    }
    if d.payload_kind != PayloadKind::None {
        let key = if d.payload_kind == PayloadKind::Text { "text" } else { "hex" };
        line("payload", format!("{{ \"{key}\": {}, \"offset_bytes\": {} }}", q(&d.payload_data), d.payload_offset));
    }
    if d.scrambler == Scrambler::None {
        line("scrambler", "{ \"type\": \"none\" }".into());
    } else {
        let ty = if d.scrambler == Scrambler::Additive { "additive" } else { "multiplicative" };
        line("scrambler", format!("{{ \"type\": \"{ty}\", \"taps\": [{}], \"seed\": {} }}", list(&d.taps), hex_of(u64::from(d.seed), 0)));
    }
    line("frame", frame(d));
    line("fec", fec(d));
    line("interleaver", format!("{{ \"rows\": {}, \"cols\": {} }}", d.il_rows, d.il_cols));
    if d.crc_kind != CrcKind::None {
        line("crc", crc(d));
    }
    if d.show_bad_frames {
        line("show_bad_frames", "true".into());
    }
    if d.squelch_db != 6.0 {
        line("squelch_db", num_str(d.squelch_db));
    }
    let fields: Vec<String> = d.fields.iter().map(|f| format!("\n    {}", field(f))).collect();
    let _ = writeln!(o, "  \"fields\": [{}{}],", fields.join(","), if fields.is_empty() { "" } else { "\n  " });
    match d.display.as_slice() {
        [one] if one.when_field.is_empty() => {
            let _ = writeln!(o, "  \"display\": {}", q(&one.tmpl));
        }
        rules => {
            let v: Vec<String> = rules
                .iter()
                .map(|r| {
                    if r.when_field.is_empty() {
                        format!("\n    {{ \"template\": {} }}", q(&r.tmpl))
                    } else {
                        format!(
                            "\n    {{ \"when\": {{ \"field\": {}, \"equals\": {} }}, \"template\": {} }}",
                            q(&r.when_field),
                            num_str(r.equals),
                            q(&r.tmpl)
                        )
                    }
                })
                .collect();
            let _ = writeln!(o, "  \"display\": [{}{}]", v.join(","), if v.is_empty() { "" } else { "\n  " });
        }
    }
    o + "}\n"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_example_comes_back_the_same() {
        for (name, text) in crate::EXAMPLES {
            let a = parse_definition(text);
            assert!(a.ok, "{name}");
            let json = to_json(&a.def);
            let b = parse_definition(&json);
            assert!(b.ok, "{name}: {:?}\n{json}", b.issues.iter().map(Issue::text).collect::<Vec<_>>());
            assert_eq!(a.def, b.def, "{name}\n{json}");
            assert_eq!(to_json(&b.def), json, "{name}: the text is stable");
        }
    }

    #[test]
    fn changed_values_are_written_and_read() {
        let mut d = parse_definition(crate::EXAMPLES[0].1).def;
        d.name = "A \"quoted\" name".into();
        d.offset_hz = -1250.5;
        d.line = Line::Nrzi;
        d.nrzi_toggle_on = 1;
        d.scrambler = Scrambler::Additive;
        d.taps = vec![9, 5];
        d.seed = 0x1FF;
        d.sync = BitPattern { value: 0b101, bits: 3 };
        d.fields.push(Field {
            name: "state".into(),
            offset_bits: 0,
            width_bits: 2,
            ty: FieldType::Enum,
            little: false,
            scale: 1.0,
            offset: 0.0,
            units: String::new(),
            format: String::new(),
            enum_table: vec![(0, "off".into()), (1, "on".into())],
            flags: Vec::new(),
        });
        let json = to_json(&d);
        assert!(json.contains("\"type\": \"Differential\"") && json.contains("\"word\": \"101\""), "{json}");
        let r = parse_definition(&json);
        assert_eq!(r.def, d, "{:?}\n{json}", r.issues.iter().map(Issue::text).collect::<Vec<_>>());
        assert_eq!(pattern_text(&d.sync), "101");
        assert_eq!(parse_pattern_text("0x2DD4"), Ok(BitPattern { value: 0x2DD4, bits: 16 }));
        assert!(parse_pattern_text("xyz").is_err());
        assert_eq!(pattern_text(&BitPattern { value: 0x2DD4, bits: 16 }), "0x2DD4");
        assert!(crc_preset_names().contains(&"CRC-32"));
        // 32 sync bits + 24 bytes at rate 1/2 with 6 tail bits: 32 + 2 x (192 + 6) = 428 symbols
        let beacon = crate::example("gmsk-conv-beacon").unwrap();
        assert_eq!(min_cycle_symbols(&beacon), 428);
        let mut hdlc = beacon.clone();
        hdlc.len_mode = LenMode::EndFlag;
        assert_eq!(min_cycle_symbols(&hdlc), 0);
        assert_eq!(num_str(0.001), "0.001");
        assert_eq!(num_str(437.8), "437.8");
    }
}
