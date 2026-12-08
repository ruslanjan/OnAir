// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A tiny MPEG-1 layer II encoder for the DAB test signal (ISO/IEC 11172-3, EN 300 401 clause 7): a tone is written straight into the samples of
//! sub-band 0 (0 .. 750 Hz at 48 kHz), so no analysis filter bank is needed. Mono, 48 kHz, 56 .. 192 kbit/s (allocation table B.2a), frames of
//! `3 * bitrate` bytes (24 ms) ending with the two F-PAD bytes (no X-PAD). The C++ test transmitter used FFmpeg's encoder.

pub struct Mp2Encoder {
    bitrate: u32,
    freq: f64,
    amp: f64,
    phase: f64,
}

struct Bits {
    v: Vec<u8>,
    n: usize,
}

impl Bits {
    fn put(&mut self, val: u32, bits: u32) {
        for k in (0..bits).rev() {
            if self.n.is_multiple_of(8) {
                self.v.push(0);
            }
            if (val >> k) & 1 != 0 {
                let last = self.v.len() - 1;
                self.v[last] |= 0x80 >> (self.n % 8);
            }
            self.n += 1;
        }
    }
}

impl Mp2Encoder {
    /// `bitrate` one of 56, 64, 80, 96, 112, 128, 160, 192 kbit/s; the tone 0 .. 700 Hz.
    pub fn new(bitrate: u32, freq: f64, amp: f64) -> Option<Self> {
        [56, 64, 80, 96, 112, 128, 160, 192]
            .contains(&bitrate)
            .then_some(Mp2Encoder {
                bitrate,
                freq: freq.clamp(0.0, 700.0),
                amp: amp.clamp(0.0, 1.0),
                phase: 0.0,
            })
    }

    pub fn frame_bytes(&self) -> usize {
        3 * self.bitrate as usize
    }

    pub fn frame(&mut self) -> Vec<u8> {
        const BR: [u32; 15] = [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384,
        ];
        let bi = BR.iter().position(|&b| b == self.bitrate).unwrap_or(8) as u32;
        let mut b = Bits {
            v: Vec::with_capacity(self.frame_bytes()),
            n: 0,
        };
        // sync, MPEG-1, layer II, no CRC, bit rate, 48 kHz, no padding, private, mono, mode extension, copyright, original, emphasis
        b.put(0xFFF, 12);
        b.put(1, 1);
        b.put(2, 2);
        b.put(1, 1);
        b.put(bi, 4);
        b.put(1, 2);
        b.put(0, 1);
        b.put(0, 1);
        b.put(3, 2);
        b.put(0, 2);
        b.put(0, 4);
        for sb in 0..27 {
            let nbal = if sb < 11 {
                4
            } else if sb < 23 {
                3
            } else {
                2
            };
            b.put(if sb == 0 { 6 } else { 0 }, nbal);
        }
        b.put(2, 2); // scfsi: one scale factor for the three parts
        b.put(3, 6); // scale factor index 3: 1.0
        const L: f64 = 127.0; // allocation 6 of sub-band 0: 127 levels, 7 bits
        let step = std::f64::consts::TAU * self.freq / 1500.0;
        for _ in 0..36 {
            let x = self.amp * self.phase.cos();
            self.phase = (self.phase + step) % std::f64::consts::TAU;
            let k = ((x * L + (L - 1.0)) / 2.0).round().clamp(0.0, L - 1.0) as u32;
            b.put(k, 7);
        }
        let mut v = b.v;
        v.resize(self.frame_bytes(), 0); // ancillary data and F-PAD (type 0, no X-PAD)
        v
    }
}
