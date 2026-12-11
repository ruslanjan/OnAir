// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sound of the generator: a tone or silence as MPEG-1 Layer II (ISO/IEC 11172-3) at 48 kHz, mono or stereo.
//! The tone is written straight into the samples of one of the three lowest sub-bands (750 Hz each), so no analysis
//! filter bank is needed; every other sub-band is silent. The method is that of `rusty_air_sdr_mode_tvcore::mp2enc`, with a
//! choice of channels, bitrate and sub-band.

/// Samples per frame.
pub const FRAME_SAMPLES: usize = 1152;
/// Seconds per frame (24 ms).
pub const FRAME_SEC: f64 = FRAME_SAMPLES as f64 / 48_000.0;
/// The highest tone (the top of sub-band 2, less a margin).
pub const MAX_TONE_HZ: f64 = 2200.0;

struct Bits {
    v: Vec<u8>,
    acc: u32,
    n: u32,
}

impl Bits {
    fn put(&mut self, val: u32, bits: u32) {
        for k in (0..bits).rev() {
            self.acc = (self.acc << 1) | ((val >> k) & 1);
            self.n += 1;
            if self.n == 8 {
                self.v.push(self.acc as u8);
                self.acc = 0;
                self.n = 0;
            }
        }
    }
}

/// Encoder state: the tone phase continues across frames.
#[derive(Clone, Debug)]
pub struct Mp2Tone {
    channels: u32,
    bitrate_index: u32,
    frame_bytes: usize,
    band: u32,
    /// Radians per sub-band sample.
    step: f64,
    /// Scale factor index and the amplitude as a part of that scale factor; `None` is silence.
    level: Option<(u32, f64)>,
    phase: f64,
}

impl Mp2Tone {
    /// A tone of `freq` Hz (up to [`MAX_TONE_HZ`]) at amplitude `amp` (1 = full scale); 0 Hz or amplitude 0 is
    /// silence. `kbps` is one of 64, 96, 128, 192, 256, 384 (mono up to 192, stereo from 128; the nearest is used).
    pub fn new(freq: f64, amp: f64, channels: u32, kbps: u32) -> Self {
        let channels = channels.clamp(1, 2);
        const RATES: [(u32, u32); 6] =
            [(64, 4), (96, 6), (128, 8), (192, 10), (256, 12), (384, 14)];
        let want = if channels == 2 {
            kbps.clamp(128, 384)
        } else {
            kbps.clamp(64, 192)
        };
        let (rate, bitrate_index) = RATES
            .iter()
            .copied()
            .min_by_key(|r| r.0.abs_diff(want))
            .unwrap_or((128, 8));
        let freq = freq.clamp(0.0, MAX_TONE_HZ);
        let band = (freq / 750.0) as u32;
        // an odd sub-band has its spectrum upside down
        let in_band = if band % 2 == 1 {
            (band + 1) as f64 * 750.0 - freq
        } else {
            freq - band as f64 * 750.0
        };
        let amp = amp.clamp(0.0, 1.0);
        let level = (amp > 1e-5 && freq > 0.0).then(|| {
            // scale factor index i is 2 * 2^(-i / 3): the smallest one that still holds the amplitude
            let i = ((2.0 / amp).log2() * 3.0).floor().clamp(0.0, 62.0);
            (i as u32, amp / (2.0 * 2f64.powf(-i / 3.0)))
        });
        Mp2Tone {
            channels,
            bitrate_index,
            frame_bytes: (144 * rate * 1000 / 48_000) as usize,
            band,
            step: std::f64::consts::TAU * in_band / 1500.0,
            level,
            phase: 0.0,
        }
    }

    /// Bytes per frame.
    pub fn frame_bytes(&self) -> usize {
        self.frame_bytes
    }

    /// The next frame.
    pub fn frame(&mut self) -> Vec<u8> {
        let mut b = Bits {
            v: Vec::with_capacity(self.frame_bytes),
            acc: 0,
            n: 0,
        };
        // header: sync, MPEG-1, layer II, no CRC, bitrate, 48 kHz, no padding, stereo or mono
        b.put(0xFFF, 12);
        b.put(1, 1);
        b.put(2, 2);
        b.put(1, 1);
        b.put(self.bitrate_index, 4);
        b.put(1, 2);
        b.put(0, 2);
        b.put(if self.channels == 2 { 0 } else { 3 }, 2);
        b.put(0, 6);
        // bit allocation (table B.2a: 4 bits for sub-bands 0..10, 3 for 11..22, 2 for 23..26); index 6 of the
        // sub-bands 0..2 is 127 levels in 7 bits
        for sb in 0..27 {
            let nbal = if sb < 11 {
                4
            } else if sb < 23 {
                3
            } else {
                2
            };
            for _ in 0..self.channels {
                b.put(
                    if sb == self.band && self.level.is_some() {
                        6
                    } else {
                        0
                    },
                    nbal,
                );
            }
        }
        if let Some((sf, x)) = self.level {
            for _ in 0..self.channels {
                b.put(2, 2); // scfsi: one scale factor for the three parts
            }
            for _ in 0..self.channels {
                b.put(sf, 6);
            }
            const L: f64 = 127.0;
            for _ in 0..12 {
                let mut codes = [0u32; 3];
                for c in codes.iter_mut() {
                    let v = x * self.phase.cos();
                    self.phase = (self.phase + self.step) % std::f64::consts::TAU;
                    *c = ((v * L + (L - 1.0)) / 2.0).round().clamp(0.0, L - 1.0) as u32;
                }
                for _ in 0..self.channels {
                    for c in codes {
                        b.put(c, 7);
                    }
                }
            }
        }
        if b.n > 0 {
            b.put(0, 8 - b.n);
        }
        b.v.resize(self.frame_bytes, 0);
        b.v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_mode_tvcore::audio::{AudioCodec, AudioDecoder};

    fn decode(e: &mut Mp2Tone) -> (usize, Vec<f32>) {
        let mut d = AudioDecoder::new(AudioCodec::Mpeg);
        for _ in 0..50 {
            let f = e.frame();
            assert_eq!(f.len(), e.frame_bytes());
            d.push(&f, None);
        }
        (d.channels() as usize, d.take())
    }

    #[test]
    fn a_1_khz_tone_at_minus_20_db() {
        for (channels, kbps, bytes) in [(1, 96, 288), (1, 128, 384), (2, 192, 576), (2, 384, 1152)]
        {
            let mut e = Mp2Tone::new(1000.0, 0.1, channels, kbps);
            assert_eq!(e.frame_bytes(), bytes);
            let (ch, s) = decode(&mut e);
            assert_eq!(ch, channels as usize);
            let left: Vec<f32> = s.iter().step_by(ch).copied().collect();
            let tail = &left[left.len() - 24000..];
            let rms = (tail.iter().map(|v| v * v).sum::<f32>() / tail.len() as f32).sqrt();
            assert!((rms - 0.0707).abs() < 0.01, "rms {rms}");
            let at = |f: f64| rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, f as f32);
            assert!(
                at(1000.0) > 20.0 * at(500.0) && at(1000.0) > 20.0 * at(1300.0),
                "{} {}",
                at(1000.0),
                at(500.0)
            );
        }
    }

    #[test]
    fn every_sub_band_gives_its_tone() {
        for f in [300.0, 440.0, 900.0, 1800.0] {
            let (_, s) = decode(&mut Mp2Tone::new(f, 0.5, 1, 128));
            let tail = &s[s.len() - 24000..];
            let at = |f: f64| rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, f as f32);
            assert!(
                at(f) > 0.2 && at(f) > 10.0 * at(f + 170.0),
                "{f}: {} {}",
                at(f),
                at(f + 170.0)
            );
        }
    }

    #[test]
    fn silence() {
        let (_, s) = decode(&mut Mp2Tone::new(0.0, 0.5, 2, 128));
        assert!(s.iter().all(|v| v.abs() < 1e-4));
    }
}
