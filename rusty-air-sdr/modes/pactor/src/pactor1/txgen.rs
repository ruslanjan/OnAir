// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I test signal (port of core/src/pactor/pactor_gen.cpp). Nothing is transmitted.
//!
//! A script of events (a packet or a control signal at a time in the 1.25 s cycle grid) rendered as continuous-phase
//! FSK (200 Hz shift, 100 or 200 baud) around an audio centre tone, as the upper sideband of complex baseband (the
//! dial at 0 Hz), then played in a loop with a frequency offset, a clock offset and noise (`LoopGen`).

use super::proto::*;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Event {
    pub start_sec: f64,
    /// As sent (`packet_bits` / `cs_bits`).
    pub bits: Vec<u8>,
    pub baud: u32,
    /// Swapped tone polarity (the real system toggles it every cycle).
    pub invert: bool,
}

/// Script helper: the cycle grid and the polarity that toggles with every cycle.
pub struct Script {
    pub t0: f64,
    pub cycle: u32,
    pub ev: Vec<Event>,
}

impl Script {
    pub fn new() -> Self {
        Script {
            t0: 0.5,
            cycle: 0,
            ev: Vec::new(),
        }
    }
    fn inv(&self) -> bool {
        self.cycle & 1 == 1
    }
    fn ts(&self) -> f64 {
        self.t0 + self.cycle as f64 * CYCLE_SEC
    }
    pub fn packet(&mut self, p: &Packet, fast: bool) {
        self.ev.push(Event {
            start_sec: self.ts(),
            bits: packet_bits(p),
            baud: if fast { 200 } else { 100 },
            invert: self.inv(),
        });
    }
    pub fn cs(&mut self, n: usize) {
        self.ev.push(Event {
            start_sec: self.ts() + CS_START_SEC,
            bits: cs_bits(n),
            baud: 100,
            invert: self.inv(),
        });
    }
    pub fn next(&mut self) {
        self.cycle += 1;
    }
}

impl Default for Script {
    fn default() -> Self {
        Self::new()
    }
}

/// A text packet: Huffman (padded with spaces) or ASCII (padded with blanks).
pub fn text_packet(
    text: &str,
    huffman: bool,
    header: u8,
    count: u8,
    fast: bool,
    bk: bool,
    qrt: bool,
) -> Packet {
    let cap = if fast { DATA_FAST } else { DATA_SLOW };
    let status = status_byte(&Status {
        count,
        huffman,
        break_in: bk,
        qrt,
    });
    let data = if huffman {
        let mut bits = huff_encode(text).unwrap_or_default();
        bits.truncate(cap * 8);
        while bits.len() + 2 <= cap * 8 {
            bits.extend_from_slice(&[1, 0]);
        }
        bits.resize(cap * 8, 1);
        bits_to_bytes(&bits)
    } else {
        let mut d: Vec<u8> = text.bytes().take(cap).collect();
        d.resize(cap, b' ');
        d
    };
    Packet {
        header,
        data,
        status,
    }
}

/// The C++ test scripts: an ARQ link (connect, speed change, data both ways with a repeat and a changeover, QRT), or
/// an unproto / FEC broadcast (every packet three times, no control signals).
pub fn test_script(fec: bool) -> Vec<Event> {
    let mut b = Script::new();
    if fec {
        let mut h = HEADER_A;
        let msgs = ["CQ CQ DE LY2ABC LY2ABC PSE K", "eat tea set at sea sea"];
        for (m, full) in msgs.iter().enumerate() {
            let huff = m == 1;
            let cap = if huff { 6 } else { 20 };
            let chars: Vec<char> = full.chars().collect();
            for (i, part) in chars.chunks(cap).enumerate() {
                let s: String = part.iter().collect();
                let p = text_packet(&s, huff, h, (i & 3) as u8, !huff, false, false);
                for _ in 0..3 {
                    b.packet(&p, p.is_fast());
                    b.next();
                }
                h = if h == HEADER_A { HEADER_B } else { HEADER_A };
            }
        }
        return b.ev;
    }
    let connect = Packet {
        header: HEADER_A,
        data: call_data("LY1XYZ"),
        status: 0,
    };
    b.packet(&connect, false);
    b.cs(4);
    b.next();
    b.packet(
        &text_packet("LY2ABC de LY1XYZ", false, HEADER_B, 1, true, false, false),
        true,
    );
    b.cs(1);
    b.next();
    let tea = text_packet("tea set at sea", true, HEADER_A, 2, false, false, false);
    b.packet(&tea, false);
    b.cs(2);
    b.next();
    b.packet(&tea, false); // repeated after the reject
    b.cs(1);
    b.next();
    b.packet(
        &text_packet(
            "ASCII at 200 baud 73",
            false,
            HEADER_B,
            3,
            true,
            false,
            false,
        ),
        true,
    );
    b.cs(3); // changeover
    b.next();
    b.packet(
        &text_packet("a tea set", true, HEADER_A, 0, false, true, false),
        false,
    );
    b.cs(1);
    b.next();
    b.packet(
        &text_packet("", false, HEADER_B, 1, false, false, true),
        false,
    );
    b.cs(1);
    b.ev
}

/// Renders a script at `rate` (complex, the dial at 0 Hz, the tones at `centre_hz` +- 100 Hz), up to 0.3 s after the
/// last event.
pub fn render(ev: &[Event], rate: f64, centre_hz: f64) -> Vec<Complex32> {
    let end = ev
        .iter()
        .map(|e| e.start_sec + e.bits.len() as f64 / e.baud as f64)
        .fold(0.0, f64::max)
        + 0.3;
    let n = (end * rate) as usize;
    let mut tone = vec![f64::NAN; n];
    for e in ev {
        let s0 = (e.start_sec * rate).round() as usize;
        let len = (e.bits.len() as f64 / e.baud as f64 * rate).round() as usize;
        for i in 0..len {
            let k = s0 + i;
            if k >= n {
                break;
            }
            let bi = ((i as f64 * e.baud as f64 / rate) as usize).min(e.bits.len() - 1);
            let bit = (e.bits[bi] != 0) ^ e.invert;
            tone[k] = centre_hz + if bit { 100.0 } else { -100.0 };
        }
    }
    let mut ph = 0.0f64;
    tone.iter()
        .map(|&f| {
            if f.is_nan() {
                return Complex32::default();
            }
            ph = (ph + 2.0 * PI * f / rate) % (2.0 * PI);
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}
