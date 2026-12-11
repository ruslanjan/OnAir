// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parsed definition, its issues and the parse result.

use super::*;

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
