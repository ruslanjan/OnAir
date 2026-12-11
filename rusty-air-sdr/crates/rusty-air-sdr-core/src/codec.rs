// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Speech codecs for the digital voice modes, as the modes see them.
//!
//! RustyAirSDR ships no patented codec. The user builds the codec plug-ins
//! (`rusty-air-sdr-codec-<id>.dll / .so / .dylib`, the same files as the C++ app
//! uses) and the `rusty-air-sdr-codecs` crate loads them. That crate gives an
//! implementation of [`SpeechCodecs`]; the app or the CLI installs it once at
//! start with [`install`]. A mode crate only calls [`decoder`] (or uses
//! [`CallVoice`]) and does not know how the codec was loaded.
//!
//! The ids and the bytes that each id gets per frame (`docs/CODECS.md`,
//! "Speech codec plug-ins"):
//!
//! | id | modes | bytes per frame |
//! |---|---|---|
//! | `ambe2` | DMR, NXDN, dPMR, P25 phase 2 | 12: code words C0..C3 (4 x 24 bits), row by row, MSB first |
//! | `ambe` | D-STAR | 12, the same layout |
//! | `imbe` | P25 phase 1 | 23: code words c0..c7 (8 x 23 bits), row by row, MSB first |
//! | `ysf` | Yaesu Fusion | 7: the 49 voice bits of V/D mode 2, MSB first |
//! | `tetra` | TETRA | 137: one bit per byte, B(1)..B(137) |

use crate::AudioBlock;
use crate::conceal::Concealer;
use std::cell::RefCell;
use std::sync::{Arc, RwLock};

/// The plug-in interface version (`rusty_air_sdr_speech_abi`).
pub const SPEECH_ABI: i32 = 1;

/// One decoder: one coded frame in, PCM out. Open one per call (or per
/// slot); drop it at the end of the call.
pub trait SpeechDecoder: Send {
    /// The PCM sample rate in Hz (8000 for the AMBE / IMBE family).
    fn sample_rate(&self) -> u32;
    /// Decodes one coded frame. Empty when the frame was not decoded.
    fn decode(&mut self, coded: &[u8]) -> Vec<i16>;
}

/// The codecs that are installed. The app and the CLI give one at start.
pub trait SpeechCodecs: Send + Sync {
    /// A new decoder for `id`, or None when the codec is not installed or
    /// does not start.
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>>;
    /// True when a decoder for `id` is ready.
    fn available(&self, id: &str) -> bool;
}

static GLOBAL: RwLock<Option<Arc<dyn SpeechCodecs>>> = RwLock::new(None);

thread_local! {
    static LOCAL: RefCell<Option<Arc<dyn SpeechCodecs>>> = const { RefCell::new(None) };
}

/// Sets the codecs for the whole program (the app and the CLI call it once
/// at start; a later call replaces the set).
pub fn install(codecs: Arc<dyn SpeechCodecs>) {
    *GLOBAL.write().unwrap_or_else(|e| e.into_inner()) = Some(codecs);
}

/// Sets the codecs for this thread only, until the guard is dropped. For
/// tests: a receiver on this thread sees these codecs and not the global
/// ones, so tests that run at the same time do not see each other's codecs.
pub fn install_local(codecs: Arc<dyn SpeechCodecs>) -> LocalCodecs {
    let old = LOCAL.with(|l| l.borrow_mut().replace(codecs));
    LocalCodecs { old }
}

/// Removes the thread's codecs when dropped (see [`install_local`]).
pub struct LocalCodecs {
    old: Option<Arc<dyn SpeechCodecs>>,
}

impl Drop for LocalCodecs {
    fn drop(&mut self) {
        let old = self.old.take();
        LOCAL.with(|l| *l.borrow_mut() = old);
    }
}

fn current() -> Option<Arc<dyn SpeechCodecs>> {
    if let Some(c) = LOCAL.with(|l| l.borrow().clone()) {
        return Some(c);
    }
    GLOBAL.read().unwrap_or_else(|e| e.into_inner()).clone()
}

static EXTRA: RwLock<Option<Arc<dyn SpeechCodecs>>> = RwLock::new(None);

/// Sets a second set of codecs (the codecs of the plugins, `docs/PLUGINS.md`).
/// It is asked when the first set ([`install`]) does not have the id, so a
/// codec file of the user has priority over a plugin codec with the same id.
pub fn install_extra(codecs: Arc<dyn SpeechCodecs>) {
    *EXTRA.write().unwrap_or_else(|e| e.into_inner()) = Some(codecs);
}

/// The extra set, but not when the thread has its own codecs (tests).
fn extra() -> Option<Arc<dyn SpeechCodecs>> {
    if LOCAL.with(|l| l.borrow().is_some()) {
        return None;
    }
    EXTRA.read().unwrap_or_else(|e| e.into_inner()).clone()
}

/// A new decoder for `id`, or None when it is not installed.
pub fn decoder(id: &str) -> Option<Box<dyn SpeechDecoder>> {
    current()
        .and_then(|c| c.decoder(id))
        .or_else(|| extra()?.decoder(id))
}

/// True when the codec `id` is installed and ready.
pub fn available(id: &str) -> bool {
    current().is_some_and(|c| c.available(id)) || extra().is_some_and(|c| c.available(id))
}

/// Packs bits (one bit per byte, value 0 or 1) into bytes, most significant
/// bit first: the plug-in frame of `ambe2`, `ambe` and `imbe` from mbelib's
/// code words (`fr[4][24]` or `fr[8][23]`, row by row).
pub fn pack_code_words(bits: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; bits.len().div_ceil(8)];
    for (i, &b) in bits.iter().enumerate() {
        if b & 1 != 0 {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
    out
}

/// The voice of one call in a mode: opens the decoder at the first frame,
/// decodes each frame, changes the sample rate to the mode's audio rate
/// and collects the audio until the receiver takes it. Drop the decoder at
/// the end of the call with [`CallVoice::end_call`].
///
/// When the codec is not installed, [`CallVoice::frame`] returns false and
/// [`CallVoice::status`] gives "voice codec <id> missing".
pub struct CallVoice {
    id: &'static str,
    out_rate: u32,
    dec: Option<Box<dyn SpeechDecoder>>,
    missing: bool,
    /// Position between the last two input samples, in input samples.
    phase: f64,
    last: f32,
    have_last: bool,
    pcm: Vec<f32>,
    frames: u64,
    plc: Concealer,
}

impl CallVoice {
    /// A call voice for the codec `id`, audio out at `out_rate` Hz.
    pub fn new(id: &'static str, out_rate: u32) -> CallVoice {
        CallVoice {
            id,
            out_rate: out_rate.max(1),
            dec: None,
            missing: false,
            phase: 0.0,
            last: 0.0,
            have_last: false,
            pcm: Vec::new(),
            frames: 0,
            plc: Concealer::new(out_rate),
        }
    }

    /// The codec id.
    pub fn id(&self) -> &'static str {
        self.id
    }

    /// Closes the decoder of the call (the next frame opens a new one).
    pub fn end_call(&mut self) {
        self.dec = None;
        self.phase = 0.0;
        self.have_last = false;
        self.plc.reset();
    }

    /// True while a decoder is open.
    pub fn in_call(&self) -> bool {
        self.dec.is_some()
    }

    /// Frames decoded since the start.
    pub fn frames(&self) -> u64 {
        self.frames
    }

    /// True when the last try to open the decoder found no codec.
    pub fn missing(&self) -> bool {
        self.missing
    }

    /// The status line for the mode: "voice codec <id> missing" when the
    /// codec is not installed, else None.
    pub fn status(&self) -> Option<String> {
        self.missing
            .then(|| format!("voice codec {} missing", self.id))
    }

    /// Decodes one coded frame. Returns false when no codec is installed
    /// (nothing is decoded then).
    pub fn frame(&mut self, coded: &[u8]) -> bool {
        if self.dec.is_none() {
            self.dec = decoder(self.id);
            self.missing = self.dec.is_none();
            self.phase = 0.0;
            self.have_last = false;
        }
        let Some(d) = self.dec.as_mut() else {
            return false;
        };
        let rate = d.sample_rate().max(1);
        let pcm = d.decode(coded);
        self.frames += 1;
        self.push(&pcm, rate);
        true
    }

    /// Adds silence of `ms` milliseconds (a pause inside a call).
    pub fn silence(&mut self, ms: u32) {
        let n = (u64::from(self.out_rate) * u64::from(ms) / 1000) as usize;
        self.pcm.extend(std::iter::repeat_n(0.0, n));
        self.have_last = false;
        self.plc.reset();
    }

    /// Adds `ms` milliseconds for a frame that was lost inside speech (taken for signalling, or its check
    /// failed): the audio before it is repeated and fades out, and the next frame fades in. This hides a short
    /// hole. After a pause ([`CallVoice::silence`]) or at the start of a call it gives silence.
    pub fn conceal(&mut self, ms: u32) {
        let n = (u64::from(self.out_rate) * u64::from(ms) / 1000) as usize;
        self.plc.fill(&mut self.pcm, n);
        self.have_last = false;
    }

    /// Linear interpolation from `rate` to the output rate (the C++ app
    /// does the same for its 8 to 48 kHz step).
    fn push(&mut self, pcm: &[i16], rate: u32) {
        if pcm.is_empty() {
            return;
        }
        let step = f64::from(rate) / f64::from(self.out_rate);
        let mut prev = if self.have_last { self.last } else { 0.0 };
        if !self.have_last {
            self.phase = 0.0;
        }
        let at = self.pcm.len();
        for &s in pcm {
            let cur = f32::from(s) / 32768.0;
            // output samples between prev (t = 0) and cur (t = 1)
            while self.phase < 1.0 {
                let t = self.phase as f32;
                self.pcm.push(prev + (cur - prev) * t);
                self.phase += step;
            }
            self.phase -= 1.0;
            prev = cur;
        }
        self.last = prev;
        self.have_last = true;
        self.plc.speech(&mut self.pcm[at..]);
    }

    /// The audio collected since the last call, or None.
    pub fn take_audio(&mut self) -> Option<AudioBlock> {
        if self.pcm.is_empty() {
            return None;
        }
        Some(AudioBlock {
            rate: self.out_rate,
            channels: 1,
            samples: std::mem::take(&mut self.pcm),
        })
    }
}

/// Adds `b` to the audio of a receiver's output (the same rate and
/// channels are kept; a block of another format replaces it).
pub fn append_audio(out: &mut Option<AudioBlock>, b: AudioBlock) {
    match out {
        Some(a) if a.rate == b.rate && a.channels == b.channels => a.samples.extend(b.samples),
        _ => *out = Some(b),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Tone;
    impl SpeechDecoder for Tone {
        fn sample_rate(&self) -> u32 {
            8000
        }
        fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
            vec![i16::from(coded.first().copied().unwrap_or(0)) * 100; 160]
        }
    }
    struct Set;
    impl SpeechCodecs for Set {
        fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
            (id == "ambe2").then(|| Box::new(Tone) as Box<dyn SpeechDecoder>)
        }
        fn available(&self, id: &str) -> bool {
            id == "ambe2"
        }
    }

    #[test]
    fn pack() {
        let mut bits = vec![0u8; 96];
        bits[0] = 1;
        bits[95] = 1;
        let p = pack_code_words(&bits);
        assert_eq!((p.len(), p[0], p[11]), (12, 0x80, 0x01));
    }

    #[test]
    fn local_codecs_and_call_voice() {
        assert!(!available("ambe2") || current().is_some());
        let mut v = CallVoice::new("ambe2", 48_000);
        {
            let _g = install_local(Arc::new(Set));
            assert!(available("ambe2") && !available("imbe"));
            assert!(v.frame(&[1; 12]));
            assert!(v.frame(&[1; 12]));
            let a = v.take_audio().unwrap();
            assert_eq!(a.rate, 48_000);
            // 2 x 160 samples at 8 kHz = 40 ms = 1920 samples at 48 kHz
            assert!(
                (a.samples.len() as i64 - 1920).abs() <= 6,
                "{}",
                a.samples.len()
            );
            assert!(a.samples[1000] > 0.0);
            assert!(v.take_audio().is_none());
            v.end_call();
            let mut w = CallVoice::new("imbe", 8000);
            assert!(!w.frame(&[0; 23]));
            assert_eq!(w.status().as_deref(), Some("voice codec imbe missing"));
        }
        // the guard is gone: a new call finds no codec on this thread (unless a global set has one)
        v.end_call();
        let mut o = None;
        append_audio(
            &mut o,
            AudioBlock {
                rate: 8000,
                channels: 1,
                samples: vec![0.0; 3],
            },
        );
        append_audio(
            &mut o,
            AudioBlock {
                rate: 8000,
                channels: 1,
                samples: vec![0.0; 2],
            },
        );
        assert_eq!(o.unwrap().samples.len(), 5);
    }
}
