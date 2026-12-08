// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! What the slot decoders share: one slot of audio to decode, one decoded message, and the state kept from slot to slot
//! (the hash tables of the calls heard).

use crate::msg77::CallHash;
use crate::wave::Mode;
use std::collections::BTreeMap;

/// The rate of the USB audio the slot decoders get (the receiver's complex input rate too).
pub const AUDIO_RATE: f64 = 12_000.0;

/// One slot of USB audio (12 kHz) to decode.
#[derive(Clone, Debug)]
pub struct Slot {
    pub mode: Mode,
    pub x: Vec<f32>,
    /// The time of x[0] against the start of the slot, s.
    pub x0: f64,
    /// The offsets of the start of a transmission against its nominal start (s).
    pub dt_min: f64,
    pub dt_max: f64,
    /// JT65 A B C, JT4 A .. G, Q65 A .. E.
    pub sub: usize,
    /// T/R period of Q65 / FST4 / FST4W / MSK144, s.
    pub period: f64,
    /// The audio band to search, Hz.
    pub f_lo: f64,
    pub f_hi: f64,
    /// The start of the slot (UTC seconds).
    pub slot_utc: f64,
    /// FT8 / FT4 / FT2: also look for upside-down signals.
    pub mirrored: bool,
}

impl Slot {
    pub fn new(mode: Mode, x: Vec<f32>, x0: f64) -> Slot {
        let period = crate::wave::spec(mode).period;
        let r = crate::wave::dt_range(mode, period);
        Slot {
            mode,
            x,
            x0,
            dt_min: -crate::wave::dt_low(mode, period),
            dt_max: r,
            sub: 0,
            period,
            f_lo: 200.0,
            f_hi: 3000.0,
            slot_utc: 0.0,
            mirrored: false,
        }
    }
}

/// One decoded message.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FtxDecode {
    pub slot_utc: f64,
    pub snr_db: f32,
    /// s, the start against the nominal one.
    pub dt: f32,
    /// Audio frequency of the lowest tone (mirrored: of tone 0, the highest).
    pub hz: f32,
    pub msg: String,
    pub mirrored: bool,
    pub cq: bool,
    pub call: String,
    pub grid: String,
    /// WSPR / FST4W: the power sent, dBm.
    pub dbm: Option<i32>,
    /// 0 first pass, 1 .. after subtracting the stronger signals.
    pub pass: u32,
}

impl FtxDecode {
    /// Fills call, grid and cq from the message (the 77- and 72-bit message modes).
    pub fn fill_call_grid(&mut self) {
        let (c, g) = crate::msg77::call_and_grid(&self.msg);
        self.call = c;
        self.grid = g;
        self.cq = self.msg.starts_with("CQ ");
    }
}

/// What the decoders keep from slot to slot.
#[derive(Default, Debug, Clone)]
pub struct DecState {
    pub hash: CallHash,
    pub wspr_hash: BTreeMap<u32, String>,
}

/// Decodes one slot of any mode.
pub fn decode_slot(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    let mut d = match s.mode {
        Mode::Ft8 | Mode::Ft4 | Mode::Ft2 | Mode::Wspr => crate::ftx::decode(s, st),
        Mode::Jt65 => crate::jt65::decode(s),
        Mode::Jt9 => crate::jt9::decode(s),
        Mode::Jt4 => crate::jt4::decode(s),
        Mode::Q65 => crate::q65::decode(s, st),
        Mode::Fst4 => crate::fst4::decode(s, false, st),
        Mode::Fst4w => crate::fst4::decode(s, true, st),
        Mode::Msk144 => crate::msk144::decode(s, st),
    };
    for x in &mut d {
        x.slot_utc = s.slot_utc;
    }
    d
}
