// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A speech codec of a plugin as a [`SpeechDecoder`]. Each decoder owns one
//! instance of the plugin module. A plugin codec that fails gives silence
//! (an empty frame); it cannot stop the program, which a codec in a native
//! library can.

use crate::runtime::{Arg, Code, FUEL_OPEN, Guest, MAX_PCM};
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_core::codec::SpeechDecoder;

/// Fuel for one frame.
const FUEL_FRAME: u64 = 100_000_000;
/// The longest coded frame, bytes.
const MAX_CODED: usize = 4096;
const BUF_IN: usize = 0;
const BUF_OUT: usize = 1;

/// One decoder of a plugin codec.
pub struct WasmDecoder {
    guest: Guest,
    rate: u32,
    raw: Vec<u8>,
    name: String,
}

impl WasmDecoder {
    /// A decoder for codec number `index` of the plugin.
    pub fn open(code: &Code, index: usize, id: &str, rate: u32) -> Result<WasmDecoder, String> {
        let mut guest = code.instance(ModeId("codec"))?;
        let rc = guest
            .call("rusty_air_sdr_codec_open", &[Arg::I32(index as i32)], FUEL_OPEN)?
            .ok_or("the plugin does not export rusty_air_sdr_codec_open")?;
        if rc != 0 {
            return Err(format!("rusty_air_sdr_codec_open gave the error {rc}"));
        }
        if !guest.has("rusty_air_sdr_codec_decode") {
            return Err("the plugin does not export rusty_air_sdr_codec_decode".into());
        }
        Ok(WasmDecoder {
            guest,
            rate,
            raw: Vec::new(),
            name: id.to_owned(),
        })
    }

    fn frame(&mut self, coded: &[u8]) -> Result<Vec<i16>, String> {
        let coded = &coded[..coded.len().min(MAX_CODED)];
        let inp = self.guest.buffer(BUF_IN, coded.len())?;
        let out = self.guest.buffer(BUF_OUT, MAX_PCM * 2)?;
        self.guest.write(inp, coded)?;
        let args = [inp as i32, coded.len() as i32, out as i32, MAX_PCM as i32].map(Arg::I32);
        let n = self
            .guest
            .call("rusty_air_sdr_codec_decode", &args, FUEL_FRAME)?
            .unwrap_or(0);
        let n = (n.max(0) as usize).min(MAX_PCM);
        self.raw.resize(n * 2, 0);
        self.guest.read(out, &mut self.raw)?;
        Ok(self
            .raw
            .chunks_exact(2)
            .map(|b| i16::from_le_bytes([b[0], b[1]]))
            .collect())
    }
}

impl SpeechDecoder for WasmDecoder {
    fn sample_rate(&self) -> u32 {
        self.rate
    }

    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        if coded.is_empty() || self.guest.dead().is_some() {
            return Vec::new();
        }
        self.frame(coded).unwrap_or_else(|e| {
            log::warn!("plugin codec {}: {e}", self.name);
            Vec::new()
        })
    }
}
