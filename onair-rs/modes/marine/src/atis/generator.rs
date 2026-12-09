// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// ATIS, the Automatic Transmitter Identification System of the European inland waterways (not AIS): a VHF radio
// sends its ten digit identity by itself when the operator lets go of the push-to-talk key, 1200 Bd FSK with 1300
// and 2100 Hz tones on the phase modulated carrier, in the DSC code. The voice of the channel plays as narrow FM;
// the identity is decoded through the DSC VHF path (time diversity, check symbol), checked and listed with the
// country and the call sign it spells. Port of core/src/atis (atis_rx.cpp, atis_proto.cpp, atis_gen.cpp).
//
// Input: 48 kHz complex centred on the channel. The tone slicer looks at exactly 1300 and 2100 Hz, so as in the
// C++ the stream is also read shifted by +-500, +-1000 and +-1600 Hz for a radio that is off frequency.

use super::*;

// ---- test signal

/// Settings of the test signal.
#[derive(Debug, Clone)]
pub struct GenCfg {
    pub rate: f64,
    pub cfo_hz: f64,
    /// Carrier to noise in 12.5 kHz; >= 99 no noise.
    pub snr_db: f64,
    pub amp: f64,
    /// Phase modulation (as on the air) or flat FM.
    pub phase_mod: bool,
    /// Radians of phase deviation for a full-scale tone, or (flat FM) deviation in units of 1.7 kHz.
    pub mod_index: f64,
    pub voice_sec: f64,
    pub gap_sec: f64,
    pub after_voice_sec: f64,
    pub dot_bits: usize,
    pub clock_ppm: f64,
    pub ids: Vec<String>,
    pub seed: u64,
}

impl Default for GenCfg {
    fn default() -> Self {
        GenCfg {
            rate: RATE,
            cfo_hz: 0.0,
            snr_db: 99.0,
            amp: 0.4,
            phase_mod: true,
            mod_index: 1.0,
            voice_sec: 1.2,
            gap_sec: 1.0,
            after_voice_sec: 0.04,
            dot_bits: 20,
            clock_ppm: 0.0,
            ids: proto::test_ids(),
            seed: 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum St {
    Gap,
    Voice,
    After,
    Data,
}

/// Voice, then the identity burst, then a gap without carrier; one identity of the list per transmission.
pub struct AtisGen {
    pub(super) c: GenCfg,
    pub(super) rng: Rng,
    pub(super) sigma: f64,
    pub(super) st: St,
    pub(super) left: f64,
    pub(super) bits: Vec<u8>,
    pub(super) bit_pos: f64,
    pub(super) idx: usize,
    pub(super) carrier_ph: f64,
    pub(super) aud_ph: f64,
    pub(super) fm_ph: f64,
    pub(super) voice: VoiceLike,
}

impl Default for AtisGen {
    fn default() -> Self {
        Self::new()
    }
}

impl AtisGen {
    /// The test signal: the five test identities, 1 kHz off, 15 dB carrier to noise in 12.5 kHz.
    pub fn new() -> AtisGen {
        AtisGen::with(GenCfg {
            cfo_hz: 1000.0,
            snr_db: 15.0,
            ..GenCfg::default()
        })
    }

    pub fn with(mut c: GenCfg) -> AtisGen {
        if c.ids.is_empty() {
            c.ids = proto::test_ids();
        }
        let sigma = if c.snr_db < 99.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * (c.rate / 12.5e3) / 2.0).sqrt()
        } else {
            0.0
        };
        AtisGen {
            rng: Rng::new(c.seed),
            sigma,
            st: St::Gap,
            left: 0.05,
            bits: Vec::new(),
            bit_pos: 0.0,
            idx: 0,
            carrier_ph: 0.0,
            aud_ph: 0.0,
            fm_ph: 0.0,
            voice: VoiceLike::default(),
            c,
        }
    }

    /// Seconds of one whole transmission cycle (gap, voice, burst) of the longest identity.
    pub fn cycle_sec(&self) -> f64 {
        let bits = proto::frame_bits(&self.c.ids[0], self.c.dot_bits).len() as f64;
        self.c.gap_sec + self.c.voice_sec + self.c.after_voice_sec + bits / 1200.0 + 0.05
    }

    pub(super) fn begin(&mut self) {
        self.st = if self.c.voice_sec > 0.0 {
            St::Voice
        } else {
            St::After
        };
        self.left = if self.c.voice_sec > 0.0 {
            self.c.voice_sec
        } else {
            self.c.after_voice_sec
        };
        self.bits = proto::frame_bits(&self.c.ids[self.idx % self.c.ids.len()], self.c.dot_bits);
        self.idx += 1;
        self.bit_pos = 0.0;
        self.aud_ph = 0.0;
    }

    pub(super) fn step(&mut self) -> Option<f64> {
        let dt = 1.0 / self.c.rate;
        match self.st {
            St::Gap => {
                self.left -= dt;
                if self.left <= 0.0 {
                    self.begin();
                }
                None
            }
            St::Voice => {
                let a = self.voice.next(self.c.rate);
                self.left -= dt;
                if self.left <= 0.0 {
                    self.st = St::After;
                    self.left = self.c.after_voice_sec;
                }
                Some(a)
            }
            St::After => {
                self.left -= dt;
                if self.left <= 0.0 {
                    self.st = St::Data;
                }
                Some(0.0)
            }
            St::Data => {
                let bi = self.bit_pos as usize;
                if bi >= self.bits.len() {
                    self.st = St::Gap;
                    self.left = self.c.gap_sec;
                    return None;
                }
                let f = if self.bits[bi] == 1 { 1300.0 } else { 2100.0 };
                self.aud_ph = (self.aud_ph + 2.0 * PI * f * dt) % (2.0 * PI);
                self.bit_pos += 1200.0 * (1.0 + self.c.clock_ppm * 1e-6) * dt;
                Some(self.aud_ph.cos())
            }
        }
    }
}

impl Generator for AtisGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let on = self.step();
            self.carrier_ph =
                (self.carrier_ph + 2.0 * PI * self.c.cfo_hz / self.c.rate) % (2.0 * PI);
            let (mut re, mut im) = (0.0, 0.0);
            if let Some(a) = on {
                let th = if self.c.phase_mod {
                    self.carrier_ph + self.c.mod_index * a
                } else {
                    self.fm_ph = (self.fm_ph
                        + 2.0 * PI * self.c.mod_index * 1700.0 * a / self.c.rate)
                        % (2.0 * PI);
                    self.carrier_ph + self.fm_ph
                };
                re = self.c.amp * th.cos();
                im = self.c.amp * th.sin();
            }
            if self.sigma > 0.0 {
                re += self.sigma * self.rng.gauss();
                im += self.sigma * self.rng.gauss();
            }
            *o = Complex32::new(re as f32, im as f32);
        }
    }
}
