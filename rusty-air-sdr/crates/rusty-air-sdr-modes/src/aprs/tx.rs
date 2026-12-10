// SPDX-License-Identifier: GPL-3.0-or-later
//! APRS test signal: AX.25 UI frames of a few stations (position, weather,
//! message, status, object), HDLC with flags, NRZI, Bell 202 AFSK
//! (1200 Hz mark, 2200 Hz space, continuous phase) on NFM with 3 kHz peak
//! deviation, a quiet gap between transmissions.
//!
//! Port of the 1200 baud part of `core/src/packet/packet_gen.cpp`.

use rusty_air_sdr_ax25::frame::fcs;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const RATE: f64 = 48_000.0;
const BAUD: f64 = 1200.0;
const DEV_HZ: f64 = 3000.0;
const LEAD_S: f64 = 0.4;
const GAP_S: f64 = 0.35;
const PREAMBLE_FLAGS: usize = 32; // TXDELAY about 210 ms
const TAIL_FLAGS: usize = 3;

/// One frame of the cycle: source, destination, path (callsign, H bit), information field.
pub(crate) struct TxFrame {
    pub from: &'static str,
    pub to: &'static str,
    pub path: &'static [(&'static str, bool)],
    pub info: &'static str,
}

/// The stations of the test signal.
pub(crate) const FRAMES: &[TxFrame] = &[
    TxFrame {
        from: "N0CALL-9",
        to: "APRS",
        path: &[("WIDE1-1", false), ("WIDE2-1", false)],
        info: "!4903.50N/07201.75W>088/036/A=001234 Mobile on I-89",
    },
    TxFrame {
        from: "KD0WX",
        to: "APN383",
        path: &[("WIDE2-1", false)],
        info: "@092345z4901.00N/07205.00W_220/004g005t077r000p000P000h50b10132",
    },
    TxFrame {
        from: "W1AW",
        to: "APRS",
        path: &[("K1RPT-1", true), ("WIDE2-1", false)],
        info: ":N0CALL-9 :Hello from Newington{17",
    },
    TxFrame {
        from: "K1ABC-2",
        to: "APRS",
        path: &[],
        info: ">Net tonight 2100 on 146.520",
    },
    TxFrame {
        from: "W1ARC",
        to: "APRS",
        path: &[("WIDE2-2", false)],
        info: ";LEAGUE   *092345z4140.00N/07243.00W-Club meeting at the hall",
    },
];

fn split_call(s: &str) -> (&str, u8) {
    match s.split_once('-') {
        Some((c, ssid)) => (c, ssid.parse().unwrap_or(0)),
        None => (s, 0),
    }
}

fn put_addr(o: &mut Vec<u8>, call: &str, h: bool, last: bool) {
    let (c, ssid) = split_call(call);
    let b = c.as_bytes();
    for i in 0..6 {
        o.push(b.get(i).copied().unwrap_or(b' ').to_ascii_uppercase() << 1);
    }
    o.push(0x60 | ((ssid & 0x0F) << 1) | if h { 0x80 } else { 0 } | last as u8);
}

/// AX.25 UI frame bytes with FCS (low byte first).
pub(crate) fn build_frame(f: &TxFrame) -> Vec<u8> {
    let mut o = Vec::with_capacity(32 + f.info.len());
    put_addr(&mut o, f.to, false, false);
    put_addr(&mut o, f.from, false, f.path.is_empty());
    for (i, (c, h)) in f.path.iter().enumerate() {
        put_addr(&mut o, c, *h, i + 1 == f.path.len());
    }
    o.push(0x03);
    o.push(0xF0);
    o.extend_from_slice(f.info.as_bytes());
    let c = fcs(&o);
    o.push((c & 0xFF) as u8);
    o.push((c >> 8) as u8);
    o
}

/// HDLC bits: flags, the bytes LSB first with a 0 after five 1s, flags.
pub(crate) fn hdlc_bits(bytes: &[u8], pre: usize, post: usize) -> Vec<u8> {
    let flag = [0u8, 1, 1, 1, 1, 1, 1, 0];
    let mut v = Vec::with_capacity(bytes.len() * 10 + (pre + post) * 8);
    for _ in 0..pre {
        v.extend_from_slice(&flag);
    }
    let mut ones = 0;
    for &b in bytes {
        for k in 0..8 {
            let bit = (b >> k) & 1;
            v.push(bit);
            if bit == 1 {
                ones += 1;
                if ones == 5 {
                    v.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for _ in 0..post {
        v.extend_from_slice(&flag);
    }
    v
}

/// NRZI: a 0 toggles the level, a 1 keeps it.
pub(crate) fn nrzi(bits: &[u8]) -> Vec<u8> {
    let mut lv = 1u8;
    bits.iter()
        .map(|&b| {
            if b == 0 {
                lv ^= 1;
            }
            lv
        })
        .collect()
}

/// The APRS test-signal generator.
pub struct AprsGenerator {
    cycle: Vec<Complex32>,
    pos: usize,
}

impl AprsGenerator {
    pub fn new() -> Self {
        Self::with_options(0.0, 0.0, 0.0)
    }

    /// Carrier offset (Hz), symbol-rate error (ppm) and twist: the space tone's
    /// deviation relative to the mark tone's, dB (negative: de-emphasised).
    pub fn with_options(cfo_hz: f64, ppm: f64, twist_db: f64) -> Self {
        let amp = 0.5f32;
        let baud = BAUD * (1.0 + ppm * 1e-6);
        let space_gain = 10f64.powf(twist_db / 20.0);
        let mut out = vec![Complex32::default(); (LEAD_S * RATE) as usize];
        let mut theta = 0.0f64; // carrier phase
        let mut tone = 0.0f64; // audio tone phase
        let w_cfo = 2.0 * PI * cfo_hz / RATE;
        for f in FRAMES {
            let levels = nrzi(&hdlc_bits(&build_frame(f), PREAMBLE_FLAGS, TAIL_FLAGS));
            let n = (levels.len() as f64 * RATE / baud).ceil() as usize;
            for i in 0..n {
                let k = ((i as f64 * baud / RATE) as usize).min(levels.len() - 1);
                let mark = levels[k] != 0;
                tone += 2.0 * PI * if mark { 1200.0 } else { 2200.0 } / RATE;
                if tone > 2.0 * PI {
                    tone -= 2.0 * PI;
                }
                let dev = DEV_HZ * tone.sin() * if mark { 1.0 } else { space_gain };
                theta += 2.0 * PI * dev / RATE + w_cfo;
                if theta > PI {
                    theta -= 2.0 * PI;
                } else if theta < -PI {
                    theta += 2.0 * PI;
                }
                out.push(Complex32::new(theta.cos() as f32, theta.sin() as f32) * amp);
            }
            out.extend(std::iter::repeat_n(
                Complex32::default(),
                (GAP_S * RATE) as usize,
            ));
        }
        AprsGenerator { cycle: out, pos: 0 }
    }

    /// Samples per cycle.
    #[cfg(test)]
    pub(crate) fn cycle_len(&self) -> usize {
        self.cycle.len()
    }
}

impl Default for AprsGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl Generator for AprsGenerator {
    fn mode(&self) -> ModeId {
        crate::aprs::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.cycle.len() {
                self.pos = 0;
            }
            let n = (self.cycle.len() - self.pos).min(out.len() - i);
            out[i..i + n].copy_from_slice(&self.cycle[self.pos..self.pos + n]);
            self.pos += n;
            i += n;
        }
    }
}
