// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog voice (part of `core/src/tx/tx_voice.cpp`): NFM, wide FM, AM, USB and LSB of a WAV file, a test
//! tone or silence, with the DTMF keys of a [`DtmfQueue`] in place of the audio while they play.
//! The audio and the baseband are made at 48 kHz; [`crate::payload::Placed`] takes them to the sink's rate.

use crate::dtmf::{DtmfQueue, DtmfSequencer};
use crate::payload::Payload;
use rusty_air_sdr_core::{Complex32, Error, Result};
use rusty_air_sdr_dsp::AudioResampler;
use std::f64::consts::PI;
use std::sync::Arc;

/// The audio and baseband rate of the voice payload.
pub const VOICE_RATE: f64 = 48_000.0;
/// The longest audio that is read from a file, seconds.
pub const MAX_AUDIO_S: f64 = 600.0;

/// The modulation of the voice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Modulation {
    /// FM, 5 kHz deviation at full audio.
    Nfm,
    /// FM, 2.5 kHz deviation (12.5 kHz channels).
    NfmNarrow,
    /// AM with a full carrier, 85 % modulation at full audio.
    Am,
    Usb,
    Lsb,
}

impl Modulation {
    pub const ALL: [Modulation; 5] = [
        Modulation::Nfm,
        Modulation::NfmNarrow,
        Modulation::Am,
        Modulation::Usb,
        Modulation::Lsb,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Modulation::Nfm => "NFM",
            Modulation::NfmNarrow => "NFM narrow",
            Modulation::Am => "AM",
            Modulation::Usb => "USB",
            Modulation::Lsb => "LSB",
        }
    }

    /// The occupied band relative to the carrier (low, high), Hz, for the safety check.
    pub fn band(self) -> (f64, f64) {
        match self {
            Modulation::Nfm => (-8_000.0, 8_000.0),
            Modulation::NfmNarrow => (-5_500.0, 5_500.0),
            Modulation::Am => (-4_000.0, 4_000.0),
            Modulation::Usb => (0.0, 3_000.0),
            Modulation::Lsb => (-3_000.0, 0.0),
        }
    }

    fn deviation(self) -> f64 {
        match self {
            Modulation::NfmNarrow => 2_500.0,
            _ => 5_000.0,
        }
    }
}

// ---- WAV --------------------------------------------------------------------------------------------------------

fn le16(b: &[u8], i: usize) -> u32 {
    u32::from(b[i]) | (u32::from(b[i + 1]) << 8)
}
fn le32(b: &[u8], i: usize) -> u32 {
    le16(b, i) | (le16(b, i + 2) << 16)
}

/// Mono audio from WAV bytes (PCM 8, 16, 24, 32 bit or float 32 / 64; any channel count: the mean), and its rate.
/// At most [`MAX_AUDIO_S`] seconds are kept.
pub fn parse_wav(b: &[u8]) -> Result<(Vec<f32>, f64)> {
    let bad = |w: &str| Error::Format(format!("WAV: {w}"));
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err(bad("not a RIFF / WAVE file"));
    }
    let mut pos = 12usize;
    let mut fmt: Option<(u32, usize, f64, usize)> = None; // tag, channels, rate, bits
    let mut data: Option<&[u8]> = None;
    while pos + 8 <= b.len() {
        let id = &b[pos..pos + 4];
        let len = le32(b, pos + 4) as usize;
        let body = pos + 8;
        let end = body.saturating_add(len).min(b.len());
        if id == b"fmt " && end - body >= 16 {
            let mut tag = le16(b, body);
            if tag == 0xFFFE && end - body >= 26 {
                tag = le16(b, body + 24); // WAVE_FORMAT_EXTENSIBLE: the sub-format's first two bytes
            }
            fmt = Some((
                tag,
                le16(b, body + 2) as usize,
                le32(b, body + 4) as f64,
                le16(b, body + 14) as usize,
            ));
        } else if id == b"data" {
            // a streaming writer leaves the length 0 or 0xFFFFFFFF: take the rest of the file
            let end = if len == 0 || len == 0xFFFF_FFFF {
                b.len()
            } else {
                end
            };
            data = Some(&b[body..end]);
            break;
        }
        pos = body.saturating_add(len).saturating_add(len & 1);
    }
    let (tag, ch, rate, bits) = fmt.ok_or_else(|| bad("no fmt chunk"))?;
    let data = data.ok_or_else(|| bad("no data chunk"))?;
    if ch == 0 || ch > 32 || !(1000.0..=1_000_000.0).contains(&rate) {
        return Err(bad("the channel count or the rate is not valid"));
    }
    let bps = bits / 8;
    let conv: fn(&[u8]) -> f32 = match (tag, bits) {
        (1, 8) => |s| (f32::from(s[0]) - 128.0) / 128.0,
        (1, 16) => |s| f32::from(i16::from_le_bytes([s[0], s[1]])) / 32768.0,
        (1, 24) => |s| (i32::from_le_bytes([0, s[0], s[1], s[2]]) >> 8) as f32 / 8_388_608.0,
        (1, 32) => |s| i32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f32 / 2_147_483_648.0,
        (3, 32) => |s| f32::from_le_bytes([s[0], s[1], s[2], s[3]]),
        (3, 64) => |s| f64::from_le_bytes([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]) as f32,
        _ => {
            return Err(bad(&format!(
                "format {tag} with {bits} bits is not supported"
            )));
        }
    };
    let frame = bps * ch;
    let max_frames = (MAX_AUDIO_S * rate) as usize;
    let out = data
        .chunks_exact(frame)
        .take(max_frames)
        .map(|f| {
            let s: f32 = f.chunks_exact(bps).map(conv).sum::<f32>() / ch as f32;
            if s.is_finite() {
                s.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        })
        .collect();
    Ok((out, rate))
}

/// Mono audio at [`VOICE_RATE`] from WAV bytes.
pub fn wav_to_voice_rate(b: &[u8]) -> Result<Vec<f32>> {
    let (a, rate) = parse_wav(b)?;
    if (rate - VOICE_RATE).abs() < 0.5 {
        return Ok(a);
    }
    let mut r = AudioResampler::new(rate, VOICE_RATE);
    let mut out = Vec::new();
    r.process(&a, &mut out);
    Ok(out)
}

/// A 16-bit mono WAV file of `a` at `rate` (tests and prepared files).
pub fn write_wav_mono16(a: &[f32], rate: u32) -> Vec<u8> {
    let n = (a.len() * 2) as u32;
    let mut h = Vec::with_capacity(44 + a.len() * 2);
    h.extend_from_slice(b"RIFF");
    h.extend_from_slice(&(36 + n).to_le_bytes());
    h.extend_from_slice(b"WAVEfmt ");
    h.extend_from_slice(&16u32.to_le_bytes());
    h.extend_from_slice(&1u16.to_le_bytes());
    h.extend_from_slice(&1u16.to_le_bytes());
    h.extend_from_slice(&rate.to_le_bytes());
    h.extend_from_slice(&(rate * 2).to_le_bytes());
    h.extend_from_slice(&2u16.to_le_bytes());
    h.extend_from_slice(&16u16.to_le_bytes());
    h.extend_from_slice(b"data");
    h.extend_from_slice(&n.to_le_bytes());
    for &v in a {
        let s = (if v.is_finite() {
            v.clamp(-1.0, 1.0)
        } else {
            0.0
        } * 32767.0)
            .round() as i16;
        h.extend_from_slice(&s.to_le_bytes());
    }
    h
}

// ---- the voice payload ------------------------------------------------------------------------------------------

/// Where the audio comes from.
#[derive(Debug, Clone)]
pub enum AudioSource {
    /// Samples at [`VOICE_RATE`] (from [`wav_to_voice_rate`]). `looped`: from the start again at the end.
    Samples { audio: Arc<Vec<f32>>, looped: bool },
    /// A sine tone of this frequency and level (0 ..= 1).
    Tone { hz: f64, level: f32 },
    /// Nothing (only the DTMF keys sound).
    Silence,
    /// The microphone (push to talk); endless.
    Live(Arc<crate::mic::LiveAudio>),
}

const HIL_N: usize = 63; // half length of the Hilbert filter

/// Analog voice at [`VOICE_RATE`].
pub struct VoicePayload {
    modulation: Modulation,
    source: AudioSource,
    pos: usize,
    tone_phase: f64,
    phase: f64,
    dtmf: Option<Arc<DtmfQueue>>,
    seq: DtmfSequencer,
    /// The payload ends when the audio and the keys are done (for a file played once, or for keys alone).
    finite: bool,
    ended: bool,
    hil: Vec<f32>,
    hist: Vec<f32>,
    hpos: usize,
    level: f32,
    /// Microphone audio taken from the queue and not used yet.
    live: Vec<f32>,
    live_pos: usize,
}

impl VoicePayload {
    pub fn new(
        modulation: Modulation,
        source: AudioSource,
        dtmf: Option<Arc<DtmfQueue>>,
    ) -> VoicePayload {
        let finite = match &source {
            AudioSource::Samples { looped, .. } => !looped,
            _ => false,
        };
        let mut hil = vec![0f32; 2 * HIL_N + 1];
        for k in -(HIL_N as i64)..=HIL_N as i64 {
            if k % 2 != 0 {
                let w = 0.54 + 0.46 * (PI * k as f64 / (HIL_N as f64 + 1.0)).cos();
                hil[(k + HIL_N as i64) as usize] = (2.0 / (PI * k as f64) * w) as f32;
            }
        }
        VoicePayload {
            modulation,
            source,
            pos: 0,
            tone_phase: 0.0,
            phase: 0.0,
            dtmf,
            seq: DtmfSequencer::new(VOICE_RATE),
            finite,
            ended: false,
            hil,
            hist: vec![0.0; 2 * HIL_N + 1],
            hpos: 0,
            live: vec![0.0; 240],
            live_pos: 240,
            level: match modulation {
                Modulation::Usb | Modulation::Lsb => 0.8,
                _ => 0.9,
            },
        }
    }

    /// Only the DTMF keys of `q`, then the payload ends.
    pub fn dtmf_only(modulation: Modulation, q: Arc<DtmfQueue>) -> VoicePayload {
        let mut v = VoicePayload::new(modulation, AudioSource::Silence, Some(q));
        v.finite = true;
        v
    }

    fn audio_done(&self) -> bool {
        match &self.source {
            AudioSource::Samples { audio, looped } => !looped && self.pos >= audio.len(),
            _ => true,
        }
    }

    fn next_audio(&mut self) -> f32 {
        // the keys replace the audio while they play, as a radio's keypad does
        let keys_wait = self.dtmf.as_ref().is_some_and(|q| q.pending() > 0);
        let mut x = match &self.source {
            AudioSource::Samples { audio, looped } => {
                if audio.is_empty() {
                    0.0
                } else if self.pos < audio.len() {
                    audio[self.pos]
                } else if *looped {
                    self.pos = 0;
                    audio[0]
                } else {
                    0.0
                }
            }
            AudioSource::Tone { hz, level } => {
                let v = level.clamp(0.0, 1.0) * self.tone_phase.sin() as f32;
                self.tone_phase = (self.tone_phase + 2.0 * PI * hz / VOICE_RATE) % (2.0 * PI);
                v
            }
            AudioSource::Silence => 0.0,
            AudioSource::Live(q) => {
                if self.live_pos >= self.live.len() {
                    q.pop(&mut self.live);
                    self.live_pos = 0;
                }
                self.live[self.live_pos]
            }
        };
        if let AudioSource::Live(_) = self.source {
            self.live_pos += 1;
        }
        if self.seq.active() || keys_wait {
            x = self.seq.next(self.dtmf.as_deref());
        } else {
            self.pos += 1;
        }
        x
    }
}

impl Payload for VoicePayload {
    fn sample_rate(&self) -> f64 {
        VOICE_RATE
    }

    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        if self.ended {
            return 0;
        }
        let dev = self.modulation.deviation();
        for (i, o) in out.iter_mut().enumerate() {
            if self.finite
                && self.audio_done()
                && !self.seq.active()
                && self.dtmf.as_ref().is_none_or(|q| q.pending() == 0)
            {
                self.ended = true;
                return i;
            }
            let a = self.next_audio().clamp(-1.0, 1.0);
            let l = self.level;
            *o = match self.modulation {
                Modulation::Nfm | Modulation::NfmNarrow => {
                    self.phase =
                        (self.phase + 2.0 * PI * dev * f64::from(a) / VOICE_RATE) % (2.0 * PI);
                    Complex32::new(self.phase.cos() as f32 * l, self.phase.sin() as f32 * l)
                }
                Modulation::Am => Complex32::new(l * 0.5 * (1.0 + 0.85 * a), 0.0),
                Modulation::Usb | Modulation::Lsb => {
                    self.hist[self.hpos] = a;
                    let n = self.hist.len();
                    let mut q = 0f32;
                    for (k, &h) in self.hil.iter().enumerate() {
                        if h != 0.0 {
                            q += h * self.hist[(self.hpos + n - k) % n];
                        }
                    }
                    let re = self.hist[(self.hpos + n - HIL_N) % n];
                    self.hpos = (self.hpos + 1) % n;
                    let q = if self.modulation == Modulation::Usb {
                        q
                    } else {
                        -q
                    };
                    Complex32::new(re * l * 0.5, q * l * 0.5)
                }
            };
        }
        out.len()
    }

    fn describe(&self) -> String {
        let src = match &self.source {
            AudioSource::Samples { audio, .. } => {
                format!("{:.1} s of audio", audio.len() as f64 / VOICE_RATE)
            }
            AudioSource::Tone { hz, .. } => format!("a {hz:.0} Hz tone"),
            AudioSource::Silence => "keys".into(),
            AudioSource::Live(_) => "the microphone".into(),
        };
        format!("{} voice, {src}", self.modulation.name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dtmf::DtmfTiming;

    #[test]
    fn wav_round_trip_and_bad_input() {
        let a: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.01).sin() * 0.5).collect();
        let w = write_wav_mono16(&a, 48_000);
        let (b, r) = parse_wav(&w).unwrap();
        assert_eq!(r, 48_000.0);
        assert_eq!(b.len(), 1000);
        assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-4));
        let w8 = write_wav_mono16(&a, 8000);
        let up = wav_to_voice_rate(&w8).unwrap();
        assert!((up.len() as i64 - 6000).abs() < 10, "{}", up.len());
        assert!(parse_wav(b"").is_err());
        assert!(parse_wav(&w[..30]).is_err());
        assert!(parse_wav(&[0u8; 100]).is_err());
        let mut odd = w.clone();
        odd[34] = 12; // 12 bits per sample
        assert!(parse_wav(&odd).is_err());
    }

    fn fm_demod(x: &[Complex32]) -> Vec<f32> {
        x.windows(2)
            .map(|w| ((w[1] * w[0].conj()).arg() as f64 * VOICE_RATE / (2.0 * PI)) as f32)
            .collect()
    }

    #[test]
    fn nfm_deviation_and_end() {
        let tone: Vec<f32> = (0..4800)
            .map(|i| (2.0 * PI * 1000.0 * i as f64 / VOICE_RATE).sin() as f32)
            .collect();
        let mut v = VoicePayload::new(
            Modulation::Nfm,
            AudioSource::Samples {
                audio: Arc::new(tone),
                looped: false,
            },
            None,
        );
        let mut buf = vec![Complex32::default(); 10_000];
        let n = v.fill(&mut buf);
        assert_eq!(n, 4800);
        assert_eq!(v.fill(&mut buf), 0);
        let f = fm_demod(&buf[..n]);
        let pk = f.iter().fold(0f32, |m, &x| m.max(x.abs()));
        assert!((pk - 5000.0).abs() < 100.0, "{pk}");
    }

    #[test]
    fn ssb_sideband() {
        for (m, sign) in [(Modulation::Usb, 1.0), (Modulation::Lsb, -1.0)] {
            let mut v = VoicePayload::new(
                m,
                AudioSource::Tone {
                    hz: 1500.0,
                    level: 0.8,
                },
                None,
            );
            let mut buf = vec![Complex32::default(); 4800];
            v.fill(&mut buf);
            let f = fm_demod(&buf[1000..]);
            let mean = f.iter().sum::<f32>() / f.len() as f32;
            assert!((mean - sign * 1500.0).abs() < 20.0, "{m:?} {mean}");
        }
    }

    #[test]
    fn dtmf_only_ends() {
        let q = Arc::new(DtmfQueue::new());
        q.set_timing(DtmfTiming::default());
        q.push("12");
        let mut v = VoicePayload::dtmf_only(Modulation::Nfm, q.clone());
        let mut buf = vec![Complex32::default(); 48_000];
        let n = v.fill(&mut buf);
        assert_eq!(n, 2 * 9600);
        assert_eq!(q.sent(), "12");
    }
}
