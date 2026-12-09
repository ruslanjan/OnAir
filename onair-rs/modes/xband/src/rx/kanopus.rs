// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver of the links (port of core/src/xband/xband_rx.cpp): one receiver, one profile per mode.
// The demodulator, then the phase and pairing ambiguities settled by the sync word (the buffered symbols
// are searched under every hypothesis; a hypothesis is kept only when a frame decodes from it), the K = 7
// Viterbi or none, NRZ-M, the CADU layer and the instrument decoders. DMSP, Oceansat-2 and Kanopus-V have
// their own framing. `push_cadu` takes decoded CADUs (a .cadu file) without the demodulator.

use super::*;

#[inline]
pub(super) fn xform(t: usize, a: f32, b: f32) -> (f32, f32) {
    let b = if t & 4 != 0 { -b } else { b };
    match t & 3 {
        0 => (a, b),
        1 => (-b, a),
        2 => (-a, -b),
        _ => (b, -a),
    }
}

/// The 64 code bits of the sync word through the CCSDS encoder (G2 inverted), NRZ-M before it or not.
pub(super) fn encoded_asm(nrz1: bool, nrz: bool) -> u64 {
    let mut e = ConvEncoder::new(true);
    let mut v = 0u64;
    let mut nz = nrz1 as u8;
    for i in (0..32).rev() {
        let mut b = (ASM >> i & 1) as u8;
        if nrz {
            nz ^= b;
            b = nz;
        }
        let (a, c) = e.push(b);
        v = v << 2 | (a as u64) << 1 | c as u64;
    }
    v
}

impl Default for Stats {
    fn default() -> Self {
        Stats {
            state: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            asm_hits: 0,
            rs_corrected: 0,
            vcid_frames: [0; 64],
            scid: None,
            vcid: None,
            phase: String::new(),
            level_db: -200.0,
            frame_lock: false,
        }
    }
}

impl Kanopus {
    pub(super) fn new() -> Self {
        Kanopus {
            bits: vec![0; KAN_BITS],
            w: 0,
            skip: 0,
            bad: 0,
            locked: false,
            prev: None,
            frm: Vec::with_capacity(PMSS_FRAME),
            left: 0,
            sr: [0; 16],
            sync: false,
            skip_bytes: 0,
        }
    }
    #[inline]
    pub(super) fn bit(&self, i: usize) -> u8 {
        self.bits[(self.w + i) % KAN_BITS]
    }
}
