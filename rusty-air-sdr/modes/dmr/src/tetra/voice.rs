// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA clear voice (receive only; after core/src/tetra/tetra_voice.cpp and tetra_voice_codec.cpp).
//!
//! Rules, all mandatory:
//!  1. Encrypted calls are never decoded. The encryption state is checked first, before any bit of the burst is read.
//!     An unknown state counts as encrypted (unless the user asks to play such calls: an encrypted one then gives
//!     only noise, nothing is decrypted). No key work, no cipher work of any kind.
//!  2. No speech codec is part of this program. The ACELP codec is the plug-in `tetra` that the user installed
//!     (`rusty_air_sdr_core::codec`). This code does the channel decoding only (`traffic`).
//!  3. A speech frame is never stored.
//!
//! One timeslot is played at a time: the first one with clear voice (or the one the user chose). Its TDMA frames go to
//! the codec in the order of the air, and each frame gives 60 ms of sound, so the pauses keep their length:
//!  - a frame of a slot that has no traffic (a pause) gives silence;
//!  - a frame that was lost inside speech (the network took the burst for signalling, the burst failed its check or
//!    was not received) is concealed: voiced sound before it is repeated and fades out (`CallVoice::conceal`);
//!  - the network often takes only the first half of a burst. The second half then holds one speech frame
//!    (`Slot::Half`): 30 ms are concealed and 30 ms are speech. Without this the speech broke up on a strong signal.
//!
//! The receiver decodes a block of 48 slots at a time, so the sound comes in pieces of about 0.7 s; `Voice` gives
//! it out at the speed of the input samples.

use super::phy::descramble;
use super::traffic::{BURST_BITS, FRAME_BITS, HALF_BITS, decode_tch_s, decode_tch_s_half};
use rusty_air_sdr_core::AudioBlock;
use rusty_air_sdr_core::codec::CallVoice;
use std::collections::VecDeque;

pub use super::calls::CallTracker;

/// The audio rate of the TETRA voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;
/// The speech of one traffic burst: two 30 ms frames.
const BURST_MS: u32 = 60;
/// Speech frames per hyperframe (frame 18 of a multiframe carries no speech).
const SPEECH_FRAMES: i64 = 60 * 17;
/// The most frames that are filled with silence after a loss.
const MAX_LOST: i64 = 34;
/// Silence in front of the sound that starts from a quiet output (the pieces differ in length by one burst).
const LEAD_SEC: f64 = 0.15;
/// Sound that starts must last this long: the next piece comes one block (48 slots, 0.68 s) later. The first piece of
/// a call can hold only one burst; without more silence in front, the output ran empty and the call got a hole.
const START_SEC: f64 = 0.8;
/// A followed timeslot without clear voice for this long is left.
const QUIET_SEC: f64 = 1.5;
/// A burst of a call whose encryption state is not known yet waits this long for the set-up PDU.
const PENDING_SEC: f64 = 2.0;

/// A traffic burst (or the speech half of one) that waits for the encryption state of its call (soft bits as
/// received, not decoded).
struct Waiting {
    speech: i64,
    bits: Vec<f32>,
    now: f64,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    Passed,
    Encrypted,
    Unknown,
}

impl Verdict {
    pub fn text(self) -> &'static str {
        match self {
            Verdict::Passed => "voice (clear)",
            Verdict::Encrypted => "encrypted, not decoded",
            Verdict::Unknown => "encryption state unknown, not decoded",
        }
    }
}

/// What the signalling says about the encryption of a call: `known` is false when no clear set-up PDU of the call
/// was seen; `enc` is true when the call or the cell evidence says encrypted.
#[derive(Clone, Copy, Default, Debug)]
pub struct CallEncryption {
    pub known: bool,
    pub enc: bool,
}

pub fn verdict(e: CallEncryption, play_unknown: bool) -> Verdict {
    if !e.known {
        return if play_unknown && !e.enc {
            Verdict::Passed
        } else {
            Verdict::Unknown
        };
    }
    if e.enc {
        Verdict::Encrypted
    } else {
        Verdict::Passed
    }
}

/// What one TDMA frame of a timeslot holds.
#[derive(Clone, Copy)]
pub enum Slot<'a> {
    /// A traffic burst: its 432 soft bits, still scrambled.
    Traffic(&'a [f32]),
    /// A traffic burst whose first half slot the network took for signalling: the 216 soft bits of its second half
    /// (one speech frame), still scrambled.
    Half(&'a [f32]),
    /// The slot is in traffic use, but the network took this burst for signalling.
    Stolen,
    /// No traffic in the slot.
    Idle,
}

/// What happened to the followed stream, for the decodes list.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum VoiceEvent {
    Start { tn: usize },
    End { tn: usize, sec: f64, frames: u64 },
}

/// The voice path: the choice of the timeslot, the codec and the audio queue.
pub struct Voice {
    codec: CallVoice,
    /// The user's settings.
    pub want_tn: usize,
    pub play_unknown: bool,
    /// The timeslot that is followed (0: none), the speech frame expected next (-1: none yet).
    tn: usize,
    next: i64,
    start_sec: f64,
    last_clear: f64,
    call_frames: u64,
    pending: [VecDeque<Waiting>; 4],
    queue: VecDeque<f32>,
    playing: bool,
    credit: f64,
    /// Counts for the status: speech frames decoded, bursts that failed the CRC, bursts refused (not clear).
    pub frames: u64,
    pub crc_bad: u64,
    pub refused: u64,
    pub last_verdict: Option<Verdict>,
}

impl Default for Voice {
    fn default() -> Self {
        Voice {
            codec: CallVoice::new("tetra", AUDIO_RATE),
            want_tn: 0,
            play_unknown: false,
            tn: 0,
            next: -1,
            start_sec: 0.0,
            last_clear: 0.0,
            call_frames: 0,
            pending: Default::default(),
            queue: VecDeque::new(),
            playing: false,
            credit: 0.0,
            frames: 0,
            crc_bad: 0,
            refused: 0,
            last_verdict: None,
        }
    }
}

impl Voice {
    /// The timeslot that is played now (0: none).
    pub fn timeslot(&self) -> usize {
        self.tn
    }

    /// True when a clear burst came but the codec plug-in is not installed.
    pub fn codec_missing(&self) -> bool {
        self.codec.missing()
    }

    /// One line for the cell table and the status.
    pub fn status(&self) -> String {
        if self.codec.missing() {
            return "voice codec tetra missing: no sound (Help > Voice codecs)".into();
        }
        if self.tn > 0 {
            return format!("clear voice on timeslot {}", self.tn);
        }
        match self.last_verdict {
            Some(Verdict::Passed) | None if rusty_air_sdr_core::codec::available("tetra") => {
                "no call (voice codec tetra loaded)".into()
            }
            Some(Verdict::Passed) | None => {
                "no call; voice codec tetra missing (Help > Voice codecs)".into()
            }
            Some(v) => v.text().into(),
        }
    }

    /// One TDMA frame (1 to 17 of the multiframe) of timeslot `tn`, in the order of the air. `speech` is its speech
    /// frame index in the hyperframe; `slot` what the frame holds; `enc` the encryption state of the call in the
    /// slot. The verdict is taken first: only a burst that passed is descrambled and decoded.
    ///
    /// The set-up PDU of a call is repeated during the call, so the first bursts often come before the state is
    /// known. Such bursts wait (not decoded, at most `PENDING_SEC`) and are played when the set-up says "clear";
    /// they are dropped when it says "encrypted" or says nothing in that time.
    pub fn frame(
        &mut self,
        tn: usize,
        speech: i64,
        slot: Slot,
        enc: CallEncryption,
        scr: u32,
        now: f64,
    ) -> Option<VoiceEvent> {
        let mut ev = None;
        let (burst, stolen) = match slot {
            Slot::Traffic(b) => (Some(&b[..BURST_BITS]), false),
            Slot::Half(b) => (Some(&b[..HALF_BITS]), false),
            Slot::Stolen => (None, true),
            Slot::Idle => (None, false),
        };
        let v = burst.map(|_| verdict(enc, self.play_unknown));
        if let Some(v) = v {
            self.last_verdict = Some(v);
        }
        let passed = v == Some(Verdict::Passed);
        // A timeslot is not taken on a half burst: a call often ends with some (the last speech frames and, in the
        // first half slots, the message that the transmission ended).
        let wanted = (self.want_tn == 0 || self.want_tn == tn) && !matches!(slot, Slot::Half(_));
        let wait = self.pending.get_mut(tn.wrapping_sub(1))?;
        while wait.front().is_some_and(|w| now - w.now > PENDING_SEC) {
            wait.pop_front();
            self.refused += 1;
        }
        match (v, burst) {
            (Some(Verdict::Unknown), Some(b)) if !enc.enc && self.tn == 0 && wanted => {
                let bits = b.to_vec();
                wait.push_back(Waiting { speech, bits, now });
            }
            (Some(Verdict::Unknown), _) => self.refused += 1,
            (Some(Verdict::Encrypted), _) => {
                self.refused += 1 + wait.len() as u64;
                wait.clear();
            }
            _ => {}
        }
        if passed && self.tn == 0 && wanted {
            let held = std::mem::take(wait);
            self.tn = tn;
            self.next = -1;
            self.start_sec = held.front().map_or(now, |w| w.now);
            self.call_frames = 0;
            ev = Some(VoiceEvent::Start { tn });
            for w in &held {
                self.play(w.speech, Some(&w.bits), false, scr, w.now);
            }
        }
        if self.tn == tn {
            self.play(speech, burst.filter(|_| passed), stolen, scr, now);
        }
        ev
    }

    /// One frame of the followed timeslot: `burst` is a clear traffic burst (432 bits) or its second half (216 bits:
    /// the first 30 ms were lost), or None. Without a burst, `lost` says that speech was lost (60 ms of concealment),
    /// else the frame is a pause (60 ms of silence).
    fn play(&mut self, speech: i64, burst: Option<&[f32]>, mut lost: bool, scr: u32, now: f64) {
        if self.next >= 0 {
            let back = (self.next - speech).rem_euclid(SPEECH_FRAMES);
            if back > 0 && back <= MAX_LOST {
                return; // this frame was already played
            }
            // frames that were not received at all
            let gap = (speech - self.next).rem_euclid(SPEECH_FRAMES);
            if gap <= MAX_LOST && !self.codec.missing() {
                for _ in 0..gap {
                    self.codec.conceal(BURST_MS);
                }
            }
        }
        self.next = (speech + 1).rem_euclid(SPEECH_FRAMES);
        let mut spoke = false;
        if let Some(b) = burst {
            self.last_clear = now;
            let mut l = b.to_vec();
            descramble(&mut l, scr);
            let half = l.len() == HALF_BITS;
            let frames = if half {
                decode_tch_s_half(&l)
            } else {
                decode_tch_s(&l)
            };
            match frames {
                Some(fr) => {
                    spoke = true;
                    if half && !self.codec.missing() {
                        self.codec.conceal(BURST_MS / 2);
                    }
                    for f in fr.chunks(FRAME_BITS) {
                        if self.codec.frame(f) {
                            self.frames += 1;
                            self.call_frames += 1;
                        } else {
                            spoke = false;
                        }
                    }
                }
                None => {
                    self.crc_bad += 1;
                    lost = true;
                }
            }
        }
        if !spoke && !self.codec.missing() {
            if lost {
                self.codec.conceal(BURST_MS);
            } else {
                self.codec.silence(BURST_MS);
            }
        }
        if let Some(a) = self.codec.take_audio() {
            self.queue.extend(a.samples);
        }
    }

    /// Call after each block: leaves a timeslot that has had no clear voice for some time.
    pub fn end_of_block(&mut self, now: f64) -> Option<VoiceEvent> {
        if self.tn == 0 || now - self.last_clear <= QUIET_SEC {
            return None;
        }
        Some(self.stop())
    }

    fn stop(&mut self) -> VoiceEvent {
        let ev = VoiceEvent::End {
            tn: self.tn,
            sec: (self.last_clear - self.start_sec).max(0.0) + f64::from(BURST_MS) / 1000.0,
            frames: self.call_frames,
        };
        self.codec.end_call();
        self.tn = 0;
        self.next = -1;
        // the silence of the quiet time at the end is not played
        while self.queue.back() == Some(&0.0) {
            self.queue.pop_back();
        }
        ev
    }

    /// The audio for `seconds` of input. Sound that starts from a quiet output gets a short silence in front.
    pub fn take_audio(&mut self, seconds: f64) -> Option<AudioBlock> {
        if !self.playing {
            if self.queue.is_empty() {
                return None;
            }
            self.playing = true;
            self.credit = 0.0;
            let rate = f64::from(AUDIO_RATE);
            let fill = (START_SEC * rate) as usize;
            let lead = ((LEAD_SEC * rate) as usize).max(fill.saturating_sub(self.queue.len()));
            for _ in 0..lead {
                self.queue.push_front(0.0);
            }
        }
        self.credit += seconds * f64::from(AUDIO_RATE);
        // never more than 4 s behind the air
        let late = self.queue.len().saturating_sub(4 * AUDIO_RATE as usize);
        let n = (self.credit as usize).max(late).min(self.queue.len());
        self.credit = (self.credit - n as f64).max(0.0);
        if self.queue.len() == n {
            self.playing = false;
        }
        if n == 0 {
            return None;
        }
        Some(AudioBlock {
            rate: AUDIO_RATE,
            channels: 1,
            samples: self.queue.drain(..n).collect(),
        })
    }

    /// Everything that is still held (the end of a file).
    pub fn flush(&mut self) -> (Option<VoiceEvent>, Option<AudioBlock>) {
        let ev = (self.tn > 0).then(|| self.stop());
        self.playing = false;
        let a = (!self.queue.is_empty()).then(|| AudioBlock {
            rate: AUDIO_RATE,
            channels: 1,
            samples: self.queue.drain(..).collect(),
        });
        (ev, a)
    }
}
