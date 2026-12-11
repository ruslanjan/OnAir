// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The example codec: G.711 mu-law (ITU-T G.711, 1972; no patent applies). One coded byte
//! gives one PCM sample at 8 kHz. A real codec keeps its state in the struct.

use rusty_air_sdr_plugin_sdk::SpeechCodec;

pub struct Ulaw;

/// One mu-law byte as a 16-bit sample.
pub fn expand(byte: u8) -> i16 {
    let u = !byte;
    let magnitude = ((i16::from(u & 0x0F) << 3) + 0x84) << ((u >> 4) & 7);
    if u & 0x80 != 0 {
        0x84 - magnitude
    } else {
        magnitude - 0x84
    }
}

impl SpeechCodec for Ulaw {
    fn open(_index: u32) -> Option<Self> {
        Some(Ulaw)
    }

    fn decode(&mut self, coded: &[u8], pcm: &mut [i16]) -> usize {
        let n = coded.len().min(pcm.len());
        for (out, byte) in pcm.iter_mut().zip(coded) {
            *out = expand(*byte);
        }
        n
    }
}
