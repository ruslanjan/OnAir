// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A tiny MPEG-1 layer II encoder for test signals (ISO/IEC 11172-3): a tone is written straight into the samples of
//! sub-band 0 (0 .. 750 Hz at 48 kHz), so no analysis filter bank is needed; every other sub-band is silent. Mono,
//! 48 kHz, 128 kbit/s, 384 byte frames of 1152 samples (24 ms).

/// Bytes per frame.
pub const FRAME_BYTES: usize = 384;
/// Samples per frame.
pub const FRAME_SAMPLES: usize = 1152;
/// Seconds per frame.
pub const FRAME_SEC: f64 = FRAME_SAMPLES as f64 / 48_000.0;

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

/// Encoder state: the tone phase continues across frames.
#[derive(Clone, Debug)]
pub struct Mp2ToneEncoder {
    freq: f64,
    amp: f64,
    phase: f64,
}

impl Mp2ToneEncoder {
    /// A tone of `freq` Hz (0 .. 700) at amplitude `amp` (0 .. 1) of the sub-band; 0 Hz or amplitude 0 is silence.
    pub fn new(freq: f64, amp: f64) -> Self {
        Mp2ToneEncoder {
            freq: freq.clamp(0.0, 700.0),
            amp: amp.clamp(0.0, 1.0),
            phase: 0.0,
        }
    }

    /// The next frame.
    pub fn frame(&mut self) -> Vec<u8> {
        let mut b = Bits {
            v: Vec::with_capacity(FRAME_BYTES),
            n: 0,
        };
        // header: sync, MPEG-1, layer II, no CRC, 128 kbit/s, 48 kHz, no padding, mono
        b.put(0xFFF, 12);
        b.put(1, 1);
        b.put(2, 2);
        b.put(1, 1);
        b.put(8, 4);
        b.put(1, 2);
        b.put(0, 1);
        b.put(0, 1);
        b.put(3, 2);
        b.put(0, 2);
        b.put(0, 4);
        let on = self.amp > 0.0 && self.freq > 0.0;
        // bit allocation (table B.2a: nbal 4 for sub-bands 0..10, 3 for 11..22, 2 for 23..26)
        for sb in 0..27 {
            let nbal = if sb < 11 {
                4
            } else if sb < 23 {
                3
            } else {
                2
            };
            b.put(if sb == 0 && on { 6 } else { 0 }, nbal);
        }
        if on {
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
        }
        b.v.resize(FRAME_BYTES, 0);
        b.v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::{AudioCodec, AudioDecoder};

    #[test]
    fn decodes_to_a_tone() {
        let mut e = Mp2ToneEncoder::new(400.0, 0.8);
        let mut d = AudioDecoder::new(AudioCodec::Mpeg);
        for _ in 0..50 {
            d.push(&e.frame(), None);
        }
        let s = d.take();
        assert_eq!(d.channels(), 1);
        assert!(s.len() > 40 * 1152, "{}", s.len());
        let tail = &s[s.len() - 24000..];
        let p400 = rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, 400.0);
        let p1100 = rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, 1100.0);
        let rms = (tail.iter().map(|v| v * v).sum::<f32>() / tail.len() as f32).sqrt();
        assert!(rms > 0.02, "rms {rms}");
        assert!(p400 > 10.0 * p1100 && p400 > 0.02, "{p400} {p1100}");
    }
}
