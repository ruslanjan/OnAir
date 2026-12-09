// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Mode definitions: reading the JSON (docs/MODE-BUILDER.md) with a message for every problem, and
//! the checks of meaning. Port of core/src/modebuilder/def.cpp (parseDefinition, validate).

use serde_json::{Map, Value};

use crate::stage;

/// The format version this crate reads.
pub const FORMAT_VERSION: i64 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mod {
    Ook,
    Ask,
    Fsk,
    Gfsk,
    Gmsk,
    Psk,
    /// Parsed so a definition loads, but not received (see the README, Not ported).
    Ofdm,
}

impl Mod {
    pub fn name(self) -> &'static str {
        match self {
            Mod::Ook => "OOK",
            Mod::Ask => "ASK",
            Mod::Fsk => "FSK",
            Mod::Gfsk => "GFSK",
            Mod::Gmsk => "GMSK",
            Mod::Psk => "PSK",
            Mod::Ofdm => "OFDM",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pulse {
    None,
    Rrc,
    Rc,
    Gaussian,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    Nrz,
    Nrzi,
    Manchester,
    ManchesterThomas,
    DiffManchester,
    Miller,
    B4b5,
    B8b10,
}

impl Line {
    pub fn name(self) -> &'static str {
        match self {
            Line::Nrz => "NRZ",
            Line::Nrzi => "NRZI",
            Line::Manchester => "Manchester",
            Line::ManchesterThomas => "Manchester-Thomas",
            Line::DiffManchester => "Differential-Manchester",
            Line::Miller => "Miller",
            Line::B4b5 => "4b5b",
            Line::B8b10 => "8b10b",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarity {
    Normal,
    Inverted,
    Auto,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scrambler {
    None,
    Additive,
    Multiplicative,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LenMode {
    Fixed,
    LengthField,
    EndFlag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fec {
    None,
    Repetition,
    Hamming,
    Convolutional,
    ReedSolomon,
}

impl Fec {
    pub fn name(self) -> &'static str {
        match self {
            Fec::None => "none",
            Fec::Repetition => "repetition",
            Fec::Hamming => "hamming",
            Fec::Convolutional => "convolutional",
            Fec::ReedSolomon => "reed_solomon",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldType {
    Uint,
    Int,
    Bool,
    Enum,
    Bitflags,
    Ascii,
    Bcd,
    Float32,
    Lat,
    Lon,
    Hex,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrcKind {
    None,
    Crc,
    Sum8,
    Xor8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadKind {
    None,
    Text,
    Hex,
}

/// A bit pattern, right-aligned: the last bit sent is bit 0.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BitPattern {
    pub value: u64,
    pub bits: u32,
}

impl BitPattern {
    /// The bits, first sent first.
    pub fn to_bits(&self) -> Vec<u8> {
        (0..self.bits)
            .map(|i| ((self.value >> (self.bits - 1 - i)) & 1) as u8)
            .collect()
    }
}

/// A CRC model in the catalogue's form (poly, init, xorout not reflected).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CrcModel {
    pub name: String,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub xorout: u32,
    pub refin: bool,
    pub refout: bool,
}

impl Default for CrcModel {
    fn default() -> Self {
        CrcModel {
            name: String::new(),
            width: 16,
            poly: 0x1021,
            init: 0xFFFF,
            xorout: 0,
            refin: false,
            refout: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Field {
    pub name: String,
    pub offset_bits: u32,
    pub width_bits: u32,
    pub ty: FieldType,
    pub little: bool,
    pub scale: f64,
    pub offset: f64,
    pub units: String,
    pub format: String,
    pub enum_table: Vec<(i64, String)>,
    pub flags: Vec<(u32, String)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DisplayRule {
    /// Empty: always.
    pub when_field: String,
    pub equals: f64,
    pub tmpl: String,
}

/// A parsed mode definition.
#[derive(Debug, Clone, PartialEq)]
pub struct Definition {
    pub id: String,
    pub name: String,
    pub description: String,
    pub freq_mhz: f64,
    pub sample_rate: f64,
    pub modulation: Mod,
    pub order: u32,
    pub symbol_rate: f64,
    pub deviation_hz: f64,
    pub bt: f64,
    pub offset_hz: f64,
    pub differential: bool,
    pub gray: bool,
    pub symbol_map: Vec<u32>,
    pub bandwidth_hz: f64,
    pub pulse: Pulse,
    pub pulse_set: bool,
    pub rolloff: f64,
    pub line: Line,
    pub nrzi_toggle_on: u8,
    pub polarity: Polarity,
    pub lsb_first: bool,
    pub preamble: BitPattern,
    pub sync: BitPattern,
    pub sync_max_errors: u32,
    pub squelch_db: f64,
    pub scrambler: Scrambler,
    /// Sorted from the largest down, unique, 1..=32.
    pub taps: Vec<u32>,
    pub seed: u32,
    pub len_mode: LenMode,
    pub fixed_bytes: usize,
    pub len_offset_bits: u32,
    pub len_width_bits: u32,
    pub len_adjust: i32,
    pub len_multiplier: f64,
    pub min_bytes: usize,
    pub max_bytes: usize,
    pub flag: BitPattern,
    pub bit_stuffing: bool,
    pub fec: Fec,
    pub rep_n: usize,
    pub ham_n: usize,
    pub ham_k: usize,
    pub ham_extended: bool,
    pub conv_k: u32,
    pub conv_polys: Vec<u32>,
    pub conv_tail: bool,
    pub rs_n: usize,
    pub rs_k: usize,
    pub rs_m: u32,
    pub rs_fcr: u32,
    pub rs_prim: u32,
    pub rs_poly: u32,
    pub il_rows: usize,
    pub il_cols: usize,
    pub crc_kind: CrcKind,
    pub crc: CrcModel,
    pub crc_from: usize,
    pub crc_to: i32,
    pub crc_to_set: bool,
    /// -1: at the end.
    pub crc_position: i32,
    pub crc_little: bool,
    pub show_bad_frames: bool,
    pub walsh_k: u32,
    pub cycle_symbols: usize,
    pub flywheel_misses: u32,
    pub payload_kind: PayloadKind,
    pub payload_data: String,
    pub payload_offset: usize,
    pub fields: Vec<Field>,
    pub display: Vec<DisplayRule>,
}

impl Default for Definition {
    fn default() -> Self {
        Definition {
            id: String::new(),
            name: String::new(),
            description: String::new(),
            freq_mhz: 433.92,
            sample_rate: 250_000.0,
            modulation: Mod::Fsk,
            order: 2,
            symbol_rate: 0.0,
            deviation_hz: 0.0,
            bt: 0.5,
            offset_hz: 0.0,
            differential: false,
            gray: true,
            symbol_map: Vec::new(),
            bandwidth_hz: 0.0,
            pulse: Pulse::None,
            pulse_set: false,
            rolloff: 0.35,
            line: Line::Nrz,
            nrzi_toggle_on: 0,
            polarity: Polarity::Auto,
            lsb_first: false,
            preamble: BitPattern::default(),
            sync: BitPattern::default(),
            sync_max_errors: 0,
            squelch_db: 6.0,
            scrambler: Scrambler::None,
            taps: Vec::new(),
            seed: 0xFFFF_FFFF,
            len_mode: LenMode::Fixed,
            fixed_bytes: 8,
            len_offset_bits: 0,
            len_width_bits: 8,
            len_adjust: 0,
            len_multiplier: 1.0,
            min_bytes: 1,
            max_bytes: 255,
            flag: BitPattern::default(),
            bit_stuffing: false,
            fec: Fec::None,
            rep_n: 3,
            ham_n: 7,
            ham_k: 4,
            ham_extended: false,
            conv_k: 7,
            conv_polys: vec![0x79, 0x5B],
            conv_tail: true,
            rs_n: 255,
            rs_k: 223,
            rs_m: 8,
            rs_fcr: 0,
            rs_prim: 1,
            rs_poly: 0x11D,
            il_rows: 0,
            il_cols: 0,
            crc_kind: CrcKind::None,
            crc: CrcModel::default(),
            crc_from: 0,
            crc_to: 0,
            crc_to_set: false,
            crc_position: -1,
            crc_little: false,
            show_bad_frames: false,
            walsh_k: 0,
            cycle_symbols: 0,
            flywheel_misses: 3,
            payload_kind: PayloadKind::None,
            payload_data: String::new(),
            payload_offset: 0,
            fields: Vec::new(),
            display: Vec::new(),
        }
    }
}

impl Definition {
    /// M, the count of levels.
    pub fn levels(&self) -> u32 {
        if matches!(self.modulation, Mod::Ook | Mod::Gmsk) {
            2
        } else {
            self.order.clamp(2, 8)
        }
    }
    pub fn bits_per_symbol(&self) -> u32 {
        match self.levels() {
            8.. => 3,
            4.. => 2,
            _ => 1,
        }
    }
    /// Deviation of the outer tones.
    pub fn deviation(&self) -> f64 {
        if self.modulation == Mod::Gmsk {
            self.symbol_rate / 4.0
        } else if self.deviation_hz > 0.0 {
            self.deviation_hz
        } else {
            self.symbol_rate / 2.0
        }
    }
    pub fn is_fsk(&self) -> bool {
        matches!(self.modulation, Mod::Fsk | Mod::Gfsk | Mod::Gmsk)
    }
    /// The channel filter width.
    pub fn bandwidth(&self) -> f64 {
        if self.bandwidth_hz > 0.0 {
            self.bandwidth_hz
        } else if self.is_fsk() {
            2.0 * (self.deviation() + self.symbol_rate)
        } else {
            2.5 * self.symbol_rate
        }
    }
    pub fn pulse_shape(&self) -> Pulse {
        if self.pulse_set {
            self.pulse
        } else if matches!(self.modulation, Mod::Gfsk | Mod::Gmsk) {
            Pulse::Gaussian
        } else {
            Pulse::None
        }
    }
    /// Bytes the check value takes in the frame (0: none).
    pub fn crc_bytes(&self) -> usize {
        match self.crc_kind {
            CrcKind::None => 0,
            CrcKind::Sum8 | CrcKind::Xor8 => 1,
            CrcKind::Crc => self.crc.width.div_ceil(8) as usize,
        }
    }
    pub fn longest_frame_bytes(&self) -> usize {
        if self.len_mode == LenMode::Fixed {
            self.fixed_bytes
        } else {
            self.max_bytes
        }
    }
    /// The typed payload as bytes (hex: other characters are skipped).
    pub fn payload_bytes(&self) -> Vec<u8> {
        match self.payload_kind {
            PayloadKind::None => Vec::new(),
            PayloadKind::Text => self.payload_data.as_bytes().to_vec(),
            PayloadKind::Hex => {
                let mut o = Vec::new();
                let mut hi: Option<u8> = None;
                for c in self.payload_data.chars() {
                    let Some(v) = c.to_digit(16) else { continue };
                    match hi.take() {
                        None => hi = Some(v as u8),
                        Some(h) => o.push(h << 4 | v as u8),
                    }
                }
                o
            }
        }
    }
}

/// A problem in a definition.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Issue {
    pub error: bool,
    /// "modulation.symbol_rate", "line 7", "".
    pub place: String,
    pub msg: String,
}

impl Issue {
    pub fn text(&self) -> String {
        if self.place.is_empty() {
            self.msg.clone()
        } else {
            format!("{}: {}", self.place, self.msg)
        }
    }
}

/// The result of [`parse_definition`]: `ok` when there is no error (there may be warnings).
#[derive(Debug, Clone)]
pub struct ParseResult {
    pub ok: bool,
    pub def: Definition,
    pub issues: Vec<Issue>,
}

impl ParseResult {
    /// The errors, one per line.
    pub fn error_text(&self) -> String {
        self.issues
            .iter()
            .filter(|i| i.error)
            .map(Issue::text)
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// "OOK 433 sensor" -> "ook-433-sensor".
pub fn make_id(name: &str) -> String {
    let mut s = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            s.push(c.to_ascii_lowercase());
        } else if !s.is_empty() && !s.ends_with('-') {
            s.push('-');
        }
        if s.len() >= 48 {
            break;
        }
    }
    while s.ends_with('-') {
        s.pop();
    }
    if s.is_empty() {
        "custom-mode".into()
    } else {
        s
    }
}

struct Ctx<'a> {
    out: &'a mut Vec<Issue>,
}

fn join(a: &str, b: &str) -> String {
    if a.is_empty() {
        b.to_owned()
    } else {
        format!("{a}.{b}")
    }
}

impl Ctx<'_> {
    fn err(&mut self, w: impl Into<String>, m: impl Into<String>) {
        self.out.push(Issue {
            error: true,
            place: w.into(),
            msg: m.into(),
        });
    }
    fn warn(&mut self, w: impl Into<String>, m: impl Into<String>) {
        self.out.push(Issue {
            error: false,
            place: w.into(),
            msg: m.into(),
        });
    }
    fn keys(&mut self, o: &Map<String, Value>, path: &str, known: &[&str]) {
        for k in o.keys() {
            if !known.contains(&k.as_str()) {
                self.warn(path, format!("unknown key \"{k}\" (ignored)"));
            }
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn num(
        &mut self,
        o: &Map<String, Value>,
        path: &str,
        k: &str,
        def: f64,
        lo: f64,
        hi: f64,
        required: bool,
    ) -> f64 {
        let Some(v) = o.get(k) else {
            if required {
                self.err(join(path, k), "required");
            }
            return def;
        };
        let Some(n) = v.as_f64() else {
            self.err(join(path, k), "must be a number");
            return def;
        };
        if !(n >= lo && n <= hi) {
            self.err(join(path, k), format!("must be {lo} to {hi}"));
            return def;
        }
        n
    }
    #[allow(clippy::too_many_arguments)]
    fn inum(
        &mut self,
        o: &Map<String, Value>,
        path: &str,
        k: &str,
        def: i64,
        lo: i64,
        hi: i64,
        required: bool,
    ) -> i64 {
        let Some(v) = o.get(k) else {
            if required {
                self.err(join(path, k), "required");
            }
            return def;
        };
        let n = match v.as_f64() {
            Some(n) if n.floor() == n => n,
            _ => {
                self.err(join(path, k), "must be a whole number");
                return def;
            }
        };
        if n < lo as f64 || n > hi as f64 {
            self.err(join(path, k), format!("must be {lo} to {hi}"));
            return def;
        }
        n as i64
    }
    fn flag(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: bool) -> bool {
        match o.get(k) {
            None => def,
            Some(Value::Bool(b)) => *b,
            Some(_) => {
                self.err(join(path, k), "must be true or false");
                def
            }
        }
    }
    fn str(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: &str) -> String {
        match o.get(k) {
            None => def.to_owned(),
            Some(Value::String(s)) => s.clone(),
            Some(_) => {
                self.err(join(path, k), "must be a string");
                def.to_owned()
            }
        }
    }
    fn u32(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: u32) -> u32 {
        let Some(v) = o.get(k) else { return def };
        match read_uint(v) {
            Some(r) if r <= 0xFFFF_FFFF => r as u32,
            _ => {
                self.err(
                    join(path, k),
                    "must be a whole number up to 32 bits (\"0x1021\", 4129)",
                );
                def
            }
        }
    }
    fn obj<'v>(
        &mut self,
        root: &'v Map<String, Value>,
        path: &str,
        k: &str,
    ) -> Option<&'v Map<String, Value>> {
        match root.get(k) {
            None => None,
            Some(Value::Object(m)) => Some(m),
            Some(_) => {
                self.err(join(path, k), "must be an object { ... }");
                None
            }
        }
    }
}

/// A whole number written as a number or a string "0x..", "0b..", "0o..", "123".
pub fn read_uint(v: &Value) -> Option<u64> {
    match v {
        Value::Number(n) => {
            if let Some(u) = n.as_u64() {
                return Some(u);
            }
            let f = n.as_f64()?;
            ((0.0..=1.8e19).contains(&f) && f.floor() == f).then_some(f as u64)
        }
        Value::String(s) => parse_uint_text(s),
        _ => None,
    }
}

fn parse_uint_text(s: &str) -> Option<u64> {
    let s: String = s.chars().filter(|c| *c != '_' && *c != ' ').collect();
    if s.is_empty() {
        return None;
    }
    let (base, digits) = if s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X")) {
        (16, &s[2..])
    } else if s.len() > 2 && (s.starts_with("0b") || s.starts_with("0B")) {
        (2, &s[2..])
    } else if s.len() > 2 && (s.starts_with("0o") || s.starts_with("0O")) {
        (8, &s[2..])
    } else {
        (10, &s[..])
    };
    u64::from_str_radix(digits, base).ok()
}

/// A bit pattern: "0x2DD4" (4 bits per digit), "0b1011" or "1011" (bits), a number (bits from `bits_key`).
pub fn read_pattern(v: &Value, bits_key: u32) -> Result<BitPattern, String> {
    let (natural, val) = match v {
        Value::String(s0) => {
            let s: String = s0.chars().filter(|c| *c != '_' && *c != ' ').collect();
            let hex = s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X"));
            let bin = s.len() > 2 && (s.starts_with("0b") || s.starts_with("0B"));
            let bits_only = !s.is_empty() && s.chars().all(|c| c == '0' || c == '1');
            let (natural, text) = if hex {
                ((s.len() - 2) * 4, s.clone())
            } else if bin {
                (s.len() - 2, s.clone())
            } else if bits_only {
                (s.len(), format!("0b{s}"))
            } else {
                return Err(
                    "a pattern is \"0x..\" hex, \"0b..\" or \"1011..\" bits, or a number".into(),
                );
            };
            if natural > 64 {
                return Err("at most 64 bits".into());
            }
            let val = parse_uint_text(&text).ok_or("not a valid pattern")?;
            (natural as u32, val)
        }
        Value::Number(_) => {
            let val = read_uint(v).ok_or("a whole number")?;
            if bits_key == 0 {
                return Err("a number pattern needs \"bits\"".into());
            }
            (64 - val.leading_zeros(), val)
        }
        _ => return Err("a string or a number".into()),
    };
    let bits = if bits_key > 0 { bits_key } else { natural };
    if !(1..=64).contains(&bits) {
        return Err("1 to 64 bits".into());
    }
    if bits < 64 && (val >> bits) != 0 {
        return Err(format!("the value has more than {bits} bits"));
    }
    Ok(BitPattern { value: val, bits })
}

struct CrcPresetRow {
    name: &'static str,
    w: u32,
    poly: u32,
    init: u32,
    ri: bool,
    ro: bool,
    xo: u32,
}

const fn p(
    name: &'static str,
    w: u32,
    poly: u32,
    init: u32,
    ri: bool,
    ro: bool,
    xo: u32,
) -> CrcPresetRow {
    CrcPresetRow {
        name,
        w,
        poly,
        init,
        ri,
        ro,
        xo,
    }
}

const CRC_PRESETS: &[CrcPresetRow] = &[
    p("CRC-8", 8, 0x07, 0x00, false, false, 0x00),
    p("CRC-8/SMBUS", 8, 0x07, 0x00, false, false, 0x00),
    p("CRC-8/MAXIM", 8, 0x31, 0x00, true, true, 0x00),
    p("CRC-8/MAXIM-DOW", 8, 0x31, 0x00, true, true, 0x00),
    p("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, false, 0xFF),
    p(
        "CRC-16/CCITT-FALSE",
        16,
        0x1021,
        0xFFFF,
        false,
        false,
        0x0000,
    ),
    p("CRC-16/IBM-3740", 16, 0x1021, 0xFFFF, false, false, 0x0000),
    p("CRC-16/CCITT", 16, 0x1021, 0x0000, true, true, 0x0000),
    p("CRC-16/KERMIT", 16, 0x1021, 0x0000, true, true, 0x0000),
    p("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, false, 0x0000),
    p("CRC-16/X-25", 16, 0x1021, 0xFFFF, true, true, 0xFFFF),
    p("CRC-16/IBM", 16, 0x8005, 0x0000, true, true, 0x0000),
    p("CRC-16/ARC", 16, 0x8005, 0x0000, true, true, 0x0000),
    p("CRC-16/MODBUS", 16, 0x8005, 0xFFFF, true, true, 0x0000),
    p("CRC-16/DNP", 16, 0x3D65, 0x0000, true, true, 0xFFFF),
    p(
        "CRC-24/OPENPGP",
        24,
        0x864CFB,
        0xB704CE,
        false,
        false,
        0x000000,
    ),
    p(
        "CRC-32",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32/ISO-HDLC",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32C",
        32,
        0x1EDC6F41,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32/BZIP2",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        false,
        false,
        0xFFFF_FFFF,
    ),
];

/// A named CRC model (case does not matter).
pub fn crc_preset(name: &str) -> Option<CrcModel> {
    let n = name.to_ascii_uppercase();
    CRC_PRESETS.iter().find(|r| r.name == n).map(|r| CrcModel {
        name: r.name.into(),
        width: r.w,
        poly: r.poly,
        init: r.init,
        xorout: r.xo,
        refin: r.ri,
        refout: r.ro,
    })
}

/// Largest definition text read (1 MiB, as the C++ file reader).
pub const MAX_TEXT: usize = 1 << 20;

/// Read a definition. Every problem is listed; `ok` is false when there is an error.
pub fn parse_definition(text: &str) -> ParseResult {
    let mut r = ParseResult {
        ok: false,
        def: Definition::default(),
        issues: Vec::new(),
    };
    if text.len() > MAX_TEXT {
        r.issues.push(Issue {
            error: true,
            place: String::new(),
            msg: "larger than 1 MiB".into(),
        });
        return r;
    }
    let root: Value = match serde_json::from_str(text) {
        Ok(v) => v,
        Err(e) => {
            r.issues.push(Issue {
                error: true,
                place: format!("line {}", e.line()),
                msg: format!("JSON: {e}"),
            });
            return r;
        }
    };
    let Value::Object(root) = root else {
        r.issues.push(Issue {
            error: true,
            place: String::new(),
            msg: "the definition must be a JSON object { ... }".into(),
        });
        return r;
    };
    let mut c = Ctx { out: &mut r.issues };
    let d = &mut r.def;
    parse_into(&mut c, &root, d);
    let has_err = r.issues.iter().any(|i| i.error);
    if !has_err {
        let more = validate(&r.def);
        r.issues.extend(more);
    }
    r.ok = !r.issues.iter().any(|i| i.error);
    r
}

fn parse_into(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    c.keys(
        root,
        "",
        &[
            "walsh",
            "cycle",
            "payload",
            "onair_mode",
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
    match root.get("onair_mode") {
        None => c.err(
            "onair_mode",
            "required: the format version, 1 (\"onair_mode\": 1)",
        ),
        Some(v) => match v.as_f64() {
            Some(n) if n >= 1.0 && n.floor() == n => {
                if n > FORMAT_VERSION as f64 {
                    c.err(
                        "onair_mode",
                        format!(
                            "version {n} is newer than this OnAir reads ({FORMAT_VERSION}): update OnAir"
                        ),
                    );
                }
            }
            _ => c.err("onair_mode", "must be the format version, 1"),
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

fn parse_modulation(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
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

fn parse_scrambler(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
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

fn parse_frame(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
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

fn parse_fec(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(f) = c.obj(root, "", "fec") else {
        return;
    };
    let pp = "fec";
    c.keys(
        f,
        pp,
        &[
            "type",
            "n",
            "k",
            "code",
            "polys",
            "tail",
            "symbol_bits",
            "poly",
            "fcr",
            "prim",
        ],
    );
    match c.str(f, pp, "type", "none").to_lowercase().as_str() {
        "none" => d.fec = Fec::None,
        "repetition" => {
            d.fec = Fec::Repetition;
            d.rep_n = c.inum(f, pp, "n", 3, 2, 15, false) as usize;
        }
        "hamming" => {
            d.fec = Fec::Hamming;
            let code: String = c
                .str(f, pp, "code", "7,4")
                .chars()
                .filter(|ch| *ch != ' ')
                .collect();
            let codes: [(&str, usize, usize, bool); 5] = [
                ("7,4", 7, 4, false),
                ("15,11", 15, 11, false),
                ("31,26", 31, 26, false),
                ("8,4", 8, 4, true),
                ("16,11", 16, 11, true),
            ];
            match codes.iter().find(|h| h.0 == code) {
                Some(h) => {
                    d.ham_n = h.1;
                    d.ham_k = h.2;
                    d.ham_extended = h.3;
                }
                None => c.err(
                    "fec.code",
                    format!("\"{code}\" is not one of 7,4 15,11 31,26 8,4 16,11"),
                ),
            }
        }
        "convolutional" => {
            d.fec = Fec::Convolutional;
            d.conv_k = c.inum(f, pp, "k", 7, 3, 9, false) as u32;
            if let Some(pv) = f.get("polys") {
                d.conv_polys.clear();
                match pv {
                    Value::Array(a) => {
                        for e in a {
                            match read_uint(e) {
                                Some(g) if g != 0 && g < (1u64 << d.conv_k) => {
                                    d.conv_polys.push(g as u32)
                                }
                                _ => {
                                    c.err("fec.polys", "each polynomial is a number below 2^k (\"0x79\", \"0o171\")");
                                    break;
                                }
                            }
                        }
                    }
                    _ => c.err("fec.polys", "a list of 2 or 3 generator polynomials"),
                }
                if d.conv_polys.len() != 2 && d.conv_polys.len() != 3 {
                    c.err("fec.polys", "2 (rate 1/2) or 3 (rate 1/3) polynomials");
                    d.conv_polys = vec![0x79, 0x5B];
                }
            } else if d.conv_k != 7 {
                c.err("fec.polys", "required when k is not 7");
            }
            d.conv_tail = c.flag(f, pp, "tail", true);
        }
        "reed_solomon" | "rs" | "reed-solomon" => {
            d.fec = Fec::ReedSolomon;
            d.rs_m = c.inum(f, pp, "symbol_bits", 8, 3, 8, false) as u32;
            d.rs_n = c.inum(f, pp, "n", 255, 3, 255, true) as usize;
            d.rs_k = c.inum(f, pp, "k", 223, 1, 254, true) as usize;
            d.rs_poly = c.u32(f, pp, "poly", if d.rs_m == 8 { 0x11D } else { 0 });
            d.rs_fcr = c.inum(f, pp, "fcr", 0, 0, 255, false) as u32;
            d.rs_prim = c.inum(f, pp, "prim", 1, 1, 255, false) as u32;
            let nn = (1usize << d.rs_m) - 1;
            if d.rs_n > nn {
                c.err("fec.n", format!("at most 2^symbol_bits - 1 = {nn}"));
            }
            if d.rs_k >= d.rs_n {
                c.err("fec.k", "must be less than n");
            }
            if d.rs_poly < (1u32 << d.rs_m) || d.rs_poly >= (2u32 << d.rs_m) {
                c.err(
                    "fec.poly",
                    "the field polynomial of degree symbol_bits (0x11D for 8 bits)",
                );
            } else if !crate::fec::ReedSolomon::new(
                d.rs_m,
                d.rs_poly,
                d.rs_n.min(nn),
                d.rs_k.min(d.rs_n.min(nn) - 1),
                d.rs_fcr,
                d.rs_prim,
            )
            .valid()
            {
                c.err(
                    "fec.poly",
                    "not a primitive polynomial (or prim is not coprime with 2^m - 1)",
                );
            }
        }
        _ => c.err(
            "fec.type",
            "none, repetition, hamming, convolutional or reed_solomon",
        ),
    }
}

fn parse_crc(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(cr) = c.obj(root, "", "crc") else {
        return;
    };
    let pp = "crc";
    c.keys(
        cr,
        pp,
        &[
            "preset",
            "width",
            "poly",
            "init",
            "xorout",
            "reflect_in",
            "reflect_out",
            "from_byte",
            "to_byte",
            "position",
            "byte_order",
        ],
    );
    let pre = c.str(cr, pp, "preset", "");
    let pu = pre.to_lowercase();
    d.crc_kind = CrcKind::Crc;
    if pu == "none" {
        d.crc_kind = CrcKind::None;
    } else if pu == "sum8" {
        d.crc_kind = CrcKind::Sum8;
    } else if pu == "xor8" {
        d.crc_kind = CrcKind::Xor8;
    } else if !pre.is_empty() {
        match crc_preset(&pre) {
            Some(m) => d.crc = m,
            None => c.err(
                "crc.preset",
                format!(
                    "\"{pre}\" is not a known model (CRC-16/CCITT-FALSE, CRC-16/IBM, CRC-32, ...)"
                ),
            ),
        }
    } else if !cr.contains_key("width") || !cr.contains_key("poly") {
        c.err(pp, "a \"preset\", or \"width\" and \"poly\"");
    }
    if d.crc_kind == CrcKind::Crc {
        let custom = [
            "width",
            "poly",
            "init",
            "xorout",
            "reflect_in",
            "reflect_out",
        ]
        .iter()
        .any(|k| cr.contains_key(*k));
        d.crc.width = c.inum(cr, pp, "width", i64::from(d.crc.width), 1, 32, false) as u32;
        let mask = if d.crc.width >= 32 {
            0xFFFF_FFFF
        } else {
            (1u32 << d.crc.width) - 1
        };
        d.crc.poly = c.u32(cr, pp, "poly", d.crc.poly) & mask;
        let init_def = if pre.is_empty() { 0 } else { d.crc.init };
        d.crc.init = c.u32(cr, pp, "init", init_def) & mask;
        let xo_def = if pre.is_empty() { 0 } else { d.crc.xorout };
        d.crc.xorout = c.u32(cr, pp, "xorout", xo_def) & mask;
        d.crc.refin = c.flag(cr, pp, "reflect_in", d.crc.refin);
        d.crc.refout = c.flag(cr, pp, "reflect_out", d.crc.refout);
        if custom && !pre.is_empty() {
            d.crc.name = format!("{pre} (changed)");
        }
        if d.crc.poly == 0 {
            c.err("crc.poly", "must not be 0");
        }
    }
    d.crc_from = c.inum(cr, pp, "from_byte", 0, 0, 4096, false) as usize;
    if cr.contains_key("to_byte") {
        d.crc_to = c.inum(cr, pp, "to_byte", 0, -4096, 4096, false) as i32;
        d.crc_to_set = true;
    }
    if let Some(pv) = cr.get("position") {
        if pv.as_str().is_some_and(|s| s.eq_ignore_ascii_case("end")) {
            d.crc_position = -1;
        } else {
            d.crc_position = c.inum(cr, pp, "position", -1, 0, 4096, false) as i32;
        }
    }
    match c.str(cr, pp, "byte_order", "big").to_lowercase().as_str() {
        "big" => d.crc_little = false,
        "little" => d.crc_little = true,
        _ => c.err("crc.byte_order", "big or little"),
    }
}

fn parse_fields(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(fl) = root.get("fields") else { return };
    let Value::Array(fl) = fl else {
        c.err("fields", "a list of fields [ {...}, ... ]");
        return;
    };
    for (i, e) in fl.iter().enumerate() {
        let pp = format!("fields[{i}]");
        let Value::Object(e) = e else {
            c.err(&pp, "must be an object");
            continue;
        };
        c.keys(
            e,
            &pp,
            &[
                "name",
                "offset_bits",
                "width_bits",
                "type",
                "endian",
                "scale",
                "offset",
                "units",
                "enum",
                "flags",
                "format",
                "comment",
            ],
        );
        let name = c.str(e, &pp, "name", "");
        let ok_name = !name.is_empty()
            && name.len() <= 40
            && !name.starts_with('_')
            && name
                .chars()
                .all(|ch| ch.is_ascii_alphanumeric() || ch == '_');
        if !ok_name {
            c.err(
                format!("{pp}.name"),
                "required: letters, digits and _ (not starting with _)",
            );
        }
        let offset_bits = c.inum(e, &pp, "offset_bits", 0, 0, 32768, true) as u32;
        let t = c.str(e, &pp, "type", "uint").to_lowercase();
        let ty = match t.as_str() {
            "uint" => FieldType::Uint,
            "int" => FieldType::Int,
            "bool" => FieldType::Bool,
            "enum" => FieldType::Enum,
            "bitflags" => FieldType::Bitflags,
            "ascii" => FieldType::Ascii,
            "bcd" => FieldType::Bcd,
            "float32" => FieldType::Float32,
            "lat" => FieldType::Lat,
            "lon" => FieldType::Lon,
            "hex" => FieldType::Hex,
            _ => {
                c.err(
                    format!("{pp}.type"),
                    format!("\"{t}\" is not uint, int, bool, enum, bitflags, ascii, bcd, float32, lat, lon or hex"),
                );
                FieldType::Uint
            }
        };
        let long_type = matches!(ty, FieldType::Ascii | FieldType::Hex);
        let wdef = match ty {
            FieldType::Float32 => 32,
            FieldType::Bool => 1,
            _ => 8,
        };
        let width_bits = c.inum(
            e,
            &pp,
            "width_bits",
            wdef,
            1,
            if long_type { 32768 } else { 64 },
            false,
        ) as u32;
        if long_type && !width_bits.is_multiple_of(8) {
            c.err(
                format!("{pp}.width_bits"),
                "ascii and hex fields are whole bytes (a multiple of 8)",
            );
        }
        if ty == FieldType::Float32 && width_bits != 32 {
            c.err(format!("{pp}.width_bits"), "float32 is 32 bits");
        }
        if ty == FieldType::Bcd && !width_bits.is_multiple_of(4) {
            c.err(format!("{pp}.width_bits"), "BCD is 4 bits per digit");
        }
        let en = c.str(e, &pp, "endian", "big").to_lowercase();
        let little = en == "little";
        if !little && en != "big" {
            c.err(format!("{pp}.endian"), "big or little");
        }
        if little && (!width_bits.is_multiple_of(8) || !offset_bits.is_multiple_of(8)) {
            c.err(
                format!("{pp}.endian"),
                "little-endian fields must be whole bytes on a byte boundary",
            );
        }
        let scale = c.num(e, &pp, "scale", 1.0, -1e12, 1e12, false);
        let offset = c.num(e, &pp, "offset", 0.0, -1e15, 1e15, false);
        let units = c.str(e, &pp, "units", "");
        let format = c.str(e, &pp, "format", "");
        if !format.is_empty() && format != "dec" && format != "hex" && parse_fmt(&format).is_none()
        {
            c.err(format!("{pp}.format"), "dec, hex, or \"%.2f\"");
        }
        let mut enum_table = Vec::new();
        if let Some(et) = e.get("enum") {
            match et {
                Value::Object(o) => {
                    for (k, v) in o {
                        match (parse_uint_text(k), v.as_str()) {
                            (Some(k), Some(s)) => enum_table.push((k as i64, s.to_owned())),
                            _ => {
                                c.err(
                                    format!("{pp}.enum"),
                                    "keys are numbers (\"0\", \"0x1F\") and values strings",
                                );
                                break;
                            }
                        }
                    }
                    enum_table.sort();
                }
                _ => c.err(
                    format!("{pp}.enum"),
                    "an object { \"0\": \"off\", \"1\": \"on\" }",
                ),
            }
        } else if ty == FieldType::Enum {
            c.err(format!("{pp}.enum"), "required for type enum");
        }
        let mut flags = Vec::new();
        if let Some(ft) = e.get("flags") {
            match ft {
                Value::Object(o) => {
                    for (k, v) in o {
                        match (parse_uint_text(k), v.as_str()) {
                            (Some(k), Some(s)) if k < 64 => flags.push((k as u32, s.to_owned())),
                            _ => {
                                c.err(
                                    format!("{pp}.flags"),
                                    "keys are bit numbers 0..63 and values strings",
                                );
                                break;
                            }
                        }
                    }
                    flags.sort();
                }
                _ => c.err(
                    format!("{pp}.flags"),
                    "an object { \"0\": \"battery low\" }",
                ),
            }
        } else if ty == FieldType::Bitflags {
            c.err(format!("{pp}.flags"), "required for type bitflags");
        }
        d.fields.push(Field {
            name,
            offset_bits,
            width_bits,
            ty,
            little,
            scale,
            offset,
            units,
            format,
            enum_table,
            flags,
        });
    }
}

/// "%.2f" -> Some(2) decimals (the only printf form the format accepts).
pub fn parse_fmt(s: &str) -> Option<usize> {
    if s.len() < 3 || s.len() > 6 || !s.starts_with('%') || !s.ends_with('f') {
        return None;
    }
    let mid = &s[1..s.len() - 1];
    if mid.is_empty() {
        return Some(6);
    }
    let digits = mid.strip_prefix('.')?;
    if digits.is_empty() {
        return Some(0);
    }
    digits.parse::<usize>().ok().filter(|n| *n <= 17)
}

fn parse_display(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(ds) = root.get("display") else {
        return;
    };
    match ds {
        Value::String(s) => d.display.push(DisplayRule {
            when_field: String::new(),
            equals: 0.0,
            tmpl: s.clone(),
        }),
        Value::Array(a) => {
            for (i, e) in a.iter().enumerate() {
                let pp = format!("display[{i}]");
                match e {
                    Value::String(s) => d.display.push(DisplayRule {
                        when_field: String::new(),
                        equals: 0.0,
                        tmpl: s.clone(),
                    }),
                    Value::Object(o) => {
                        c.keys(o, &pp, &["when", "template"]);
                        let mut rule = DisplayRule {
                            when_field: String::new(),
                            equals: 0.0,
                            tmpl: c.str(o, &pp, "template", ""),
                        };
                        if let Some(w) = c.obj(o, &pp, "when") {
                            let wp = format!("{pp}.when");
                            rule.when_field = c.str(w, &wp, "field", "");
                            match w.get("equals").and_then(Value::as_f64) {
                                Some(n) => rule.equals = n,
                                None => c.err(format!("{pp}.when.equals"), "required, a number"),
                            }
                            if rule.when_field.is_empty() {
                                c.err(format!("{pp}.when.field"), "required");
                            }
                        }
                        d.display.push(rule);
                    }
                    _ => c.err(
                        &pp,
                        "a template string or { \"when\": ..., \"template\": ... }",
                    ),
                }
            }
        }
        _ => c.err("display", "a template string, or a list of them"),
    }
}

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
