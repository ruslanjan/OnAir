// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The microphone of push to talk (the "microphone" audio input of `app/panels/tx_payload_ui.cpp`): a cpal
//! input stream puts mono audio at [`VOICE_RATE`] into a [`LiveAudio`] queue, and the voice payload
//! ([`crate::voice::AudioSource::Live`]) takes it out. The queue keeps at most 0.25 s, so the delay stays short;
//! the audio goes into it only while push to talk is down.

use crate::voice::VOICE_RATE;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

/// The most audio the queue keeps, s.
pub const MAX_QUEUE_S: f64 = 0.25;

/// Live audio between the microphone thread and the transmission.
#[derive(Debug, Default)]
pub struct LiveAudio {
    q: Mutex<VecDeque<f32>>,
    ptt: AtomicBool,
    peak: AtomicU32,
    gain: AtomicU32,
}

impl LiveAudio {
    pub fn new() -> Arc<LiveAudio> {
        let a = LiveAudio::default();
        a.gain.store(1f32.to_bits(), Ordering::Relaxed);
        Arc::new(a)
    }

    /// Push to talk: the audio goes to the transmission only while this is on.
    pub fn set_ptt(&self, on: bool) {
        self.ptt.store(on, Ordering::Relaxed);
        if !on {
            self.q.lock().unwrap_or_else(|e| e.into_inner()).clear();
        }
    }
    pub fn ptt(&self) -> bool {
        self.ptt.load(Ordering::Relaxed)
    }

    /// The microphone gain (linear, 0 ..= 8).
    pub fn set_gain(&self, g: f32) {
        let g = if g.is_finite() {
            g.clamp(0.0, 8.0)
        } else {
            1.0
        };
        self.gain.store(g.to_bits(), Ordering::Relaxed);
    }
    pub fn gain(&self) -> f32 {
        f32::from_bits(self.gain.load(Ordering::Relaxed))
    }

    /// The peak of the last block from the microphone, after the gain (the level meter).
    pub fn level(&self) -> f32 {
        f32::from_bits(self.peak.load(Ordering::Relaxed))
    }

    /// Audio at [`VOICE_RATE`] from the microphone. Kept only while push to talk is down.
    pub fn push(&self, a: &[f32]) {
        let g = self.gain();
        let pk = a.iter().fold(0f32, |m, x| m.max((x * g).abs()));
        self.peak.store(pk.to_bits(), Ordering::Relaxed);
        if !self.ptt() {
            return;
        }
        let max = (MAX_QUEUE_S * VOICE_RATE) as usize;
        let mut q = self.q.lock().unwrap_or_else(|e| e.into_inner());
        q.extend(a.iter().map(|x| (x * g).clamp(-1.0, 1.0)));
        let over = q.len().saturating_sub(max);
        q.drain(..over);
    }

    /// Fill `out` with the oldest audio; silence where there is none. Returns the count of real samples.
    pub fn pop(&self, out: &mut [f32]) -> usize {
        let mut q = self.q.lock().unwrap_or_else(|e| e.into_inner());
        let n = q.len().min(out.len());
        for (o, x) in out.iter_mut().zip(q.drain(..n)) {
            *o = x;
        }
        out[n..].fill(0.0);
        n
    }
}

/// A linear resampler of mono audio to [`VOICE_RATE`] (a microphone is 44.1 or 48 kHz; speech needs no more).
#[derive(Debug, Clone)]
pub struct ToVoiceRate {
    step: f64,
    pos: f64,
    prev: f32,
}

impl ToVoiceRate {
    pub fn new(in_rate: f64) -> ToVoiceRate {
        let r = if in_rate.is_finite() && in_rate > 0.0 {
            in_rate
        } else {
            VOICE_RATE
        };
        ToVoiceRate {
            step: r / VOICE_RATE,
            pos: 0.0,
            prev: 0.0,
        }
    }
    pub fn process(&mut self, x: &[f32], out: &mut Vec<f32>) {
        out.clear();
        // pos runs over [prev, x0, x1, ...]: index 0 is prev
        while self.pos < x.len() as f64 {
            let i = self.pos.floor() as usize;
            let u = (self.pos - i as f64) as f32;
            let a = if i == 0 { self.prev } else { x[i - 1] };
            let b = x[i];
            out.push(a + (b - a) * u);
            self.pos += self.step;
        }
        self.pos -= x.len() as f64;
        if let Some(&l) = x.last() {
            self.prev = l;
        }
    }
}

#[cfg(feature = "mic")]
mod device;
#[cfg(feature = "mic")]
pub use device::{MicInput, input_devices};

/// Without the "mic" feature there is no microphone.
#[cfg(not(feature = "mic"))]
pub fn input_devices() -> Vec<String> {
    Vec::new()
}

#[cfg(not(feature = "mic"))]
pub struct MicInput;

#[cfg(not(feature = "mic"))]
impl MicInput {
    pub fn open(_device: &str, _live: Arc<LiveAudio>) -> Result<MicInput, String> {
        Err("this build has no microphone input".into())
    }
    pub fn name(&self) -> &str {
        ""
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_follows_push_to_talk_and_stays_short() {
        let a = LiveAudio::new();
        a.push(&[0.5; 100]);
        assert!((a.level() - 0.5).abs() < 1e-6);
        let mut o = [1.0f32; 10];
        assert_eq!(a.pop(&mut o), 0);
        assert!(o.iter().all(|&x| x == 0.0));
        a.set_ptt(true);
        a.set_gain(2.0);
        a.push(&[0.25; 100_000]);
        let mut big = vec![0f32; 100_000];
        assert_eq!(a.pop(&mut big), (MAX_QUEUE_S * VOICE_RATE) as usize);
        assert!((big[0] - 0.5).abs() < 1e-6);
        a.push(&[0.9; 10]);
        assert!((a.level() - 1.8).abs() < 1e-6);
        a.set_ptt(false);
        assert_eq!(a.pop(&mut o), 0);
        a.set_gain(f32::NAN);
        assert_eq!(a.gain(), 1.0);
    }

    #[test]
    fn voice_payload_sends_the_microphone() {
        use crate::payload::Payload;
        use crate::voice::{AudioSource, Modulation, VoicePayload};
        use rusty_air_sdr_core::Complex32;
        let a = LiveAudio::new();
        let mut p = VoicePayload::new(Modulation::Am, AudioSource::Live(a.clone()), None);
        let mut x = vec![Complex32::default(); 480];
        assert_eq!(p.fill(&mut x), 480);
        let quiet = x[479].re;
        a.set_ptt(true);
        a.push(&[1.0; 2000]);
        assert_eq!(p.fill(&mut x), 480);
        assert!(x[479].re > quiet + 0.2, "{} {quiet}", x[479].re);
        assert!(p.describe().contains("microphone"));
    }

    #[test]
    fn resampler_keeps_the_length_and_a_tone() {
        let mut r = ToVoiceRate::new(44_100.0);
        let x: Vec<f32> = (0..44_100).map(|i| (i as f32 * 0.05).sin()).collect();
        let mut out = Vec::new();
        let mut all = Vec::new();
        for c in x.chunks(441) {
            r.process(c, &mut out);
            all.extend_from_slice(&out);
        }
        assert!((all.len() as i64 - 48_000).abs() <= 2, "{}", all.len());
        let pk = all.iter().fold(0f32, |m, v| m.max(v.abs()));
        assert!(pk > 0.99 && pk <= 1.0);
    }
}
