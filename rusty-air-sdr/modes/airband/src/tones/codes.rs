// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tone signalling decoders on FM, SSB or AM voice channels (port of `core/src/tones/tones_rx.cpp`, `tones_proto.cpp`,
// `tones_gen.cpp` and `core/src/selcal/selcal_rx.cpp`): CTCSS (50 tones, the measured frequency), DCS (23 bit Golay word,
// all rotations, normal and inverted), DTMF keys, five-tone sequential calls (ZVEI1, ZVEI2, CCIR, EEA, EIA, DZVEI),
// aviation SELCAL pairs and two-tone pages, with a squelch gate that opens the audio for a chosen tone or code.
// Written from public descriptions of each system (EIA / TIA-603 tone lists, the Golay (23,12) DCS word, ZVEI / EEA / EIA
// tone plans, ARINC 714).
//
// The front end makes 8 kHz audio in Hz of FM deviation (5 kHz is 0 dB): FM discriminator, or the upper / lower sideband
// (300 - 3000 Hz) or the AM envelope with an AGC to the same level. The detectors run on hops of the audio: CTCSS on a
// 1 s Hann window of the 300 Hz low-passed audio at 1 kHz every 0.1 s, DCS by slicing 69 bits (three words) at 134.4 bit/s
// and voting, DTMF on 205-sample Goertzel windows every 10 ms, five-tone on 16 ms windows every 8 ms with a two-hop
// confirmation, SELCAL on 100 ms Hann windows every 50 ms (a pair of two tones held for 0.55 s or more, two different
// pairs less than 0.8 s apart make the code), two-tone pages from the strongest pure tone of a 512-point FFT.

use super::*;

/// Every distinct tone of the five-tone sets, ascending.
pub fn seq_pool() -> Vec<f64> {
    let mut v: Vec<f64> = SEQ_SETS
        .iter()
        .flat_map(|s| s.digit.iter().copied().chain(std::iter::once(s.rep)))
        .collect();
    v.sort_by(|a, b| a.total_cmp(b));
    v.dedup_by(|a, b| (*a - *b).abs() < 0.01);
    v
}

pub fn ctcss_extended(idx: usize) -> bool {
    let f = CTCSS[idx.min(49)];
    CTCSS_EXT.iter().any(|e| (e - f).abs() < 0.01)
}

/// The nearest CTCSS tone within 1.2 Hz.
pub fn ctcss_index(hz: f64) -> Option<usize> {
    let mut best = None;
    let mut bd = 1.2;
    for (i, &f) in CTCSS.iter().enumerate() {
        if (f - hz).abs() < bd {
            bd = (f - hz).abs();
            best = Some(i);
        }
    }
    best
}

pub(super) fn golay_rem(mut v: u32) -> u32 {
    for i in (11..=22).rev() {
        if (v >> i) & 1 == 1 {
            v ^= GOLAY << (i - 11);
        }
    }
    v
}

pub(super) fn octal_value(mut code: u32) -> u32 {
    let (mut v, mut mul) = (0, 1);
    for _ in 0..3 {
        v += (code % 10) * mul;
        mul *= 8;
        code /= 10;
    }
    v & 0x1FF
}

pub(super) fn octal_written(v: u32) -> u32 {
    ((v >> 6) & 7) * 100 + ((v >> 3) & 7) * 10 + (v & 7)
}

pub(super) fn rotl23(w: u32, r: u32) -> u32 {
    if r == 0 {
        w
    } else {
        ((w << r) | (w >> (23 - r))) & MASK23
    }
}

/// The 23-bit DCS word of a code written in octal digits (23 = octal 023); bit i is the i-th bit on the air.
pub fn dcs_word(code: u32) -> u32 {
    let data = 0x800 | octal_value(code);
    let par = golay_rem(data << 11);
    data | (par << 12)
}

pub(super) fn dcs_valid(w: u32) -> Option<u32> {
    let w = w & MASK23;
    let data = w & 0xFFF;
    let par = (w >> 12) & 0x7FF;
    if data >> 9 != 4 || golay_rem((data << 11) | par) != 0 {
        return None;
    }
    Some(octal_written(data & 0x1FF))
}

pub fn dcs_standard(code: u32) -> bool {
    DCS_STD.binary_search(&code).is_ok()
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DcsHit {
    pub code: u32,
    pub inverted: bool,
    pub standard: bool,
    pub alias: Option<(u32, bool)>,
}

/// All rotations and both polarities of a received word: the best reading (normal polarity first, then a standard code).
pub fn dcs_decode(w: u32) -> Option<DcsHit> {
    let w = w & MASK23;
    let mut c: Vec<(u32, bool)> = Vec::new();
    for r in 0..23 {
        if let Some(code) = dcs_valid(rotl23(w, r)) {
            c.push((code, false));
        }
        if let Some(code) = dcs_valid(rotl23(!w & MASK23, r)) {
            c.push((code, true));
        }
    }
    if c.is_empty() {
        return None;
    }
    let mut best = 0;
    let mut bs = -1;
    for (i, &(code, inv)) in c.iter().enumerate() {
        let s = if inv { 0 } else { 2 } + i32::from(dcs_standard(code));
        if s > bs {
            bs = s;
            best = i;
        }
    }
    let mut h = DcsHit {
        code: c[best].0,
        inverted: c[best].1,
        standard: dcs_standard(c[best].0),
        alias: None,
    };
    for (i, &(code, inv)) in c.iter().enumerate() {
        if i == best || !dcs_standard(code) {
            continue;
        }
        if h.alias.is_none() || (!inv && h.alias.is_some_and(|a| a.1)) {
            h.alias = Some((code, inv));
        }
    }
    Some(h)
}

pub fn dcs_name(code: u32, inverted: bool) -> String {
    format!("D{code:03}{}", if inverted { 'I' } else { 'N' })
}

pub(super) fn selcal_idx(c: char) -> Option<usize> {
    SELCAL_LETTERS
        .iter()
        .position(|&l| l as char == c.to_ascii_uppercase())
}

/// The four tones of a SELCAL code ("AM-CP" or "AMCP").
pub fn selcal_code_tones(code: &str) -> Option<[f64; 4]> {
    let c: Vec<char> = code.chars().filter(|c| *c != '-' && *c != ' ').collect();
    if c.len() != 4 {
        return None;
    }
    let mut hz = [0.0; 4];
    for i in 0..4 {
        hz[i] = SELCAL_HZ[selcal_idx(c[i])?];
    }
    Some(hz)
}

// ------------------------------------------------------------------ front end

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demod {
    Auto,
    Fm,
    Usb,
    Lsb,
    Am,
}

pub(super) const DEMOD_NAMES: [&str; 5] = ["auto", "FM", "USB", "LSB", "AM"];
