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
//!    was not received) is concealed: the sound before it is repeated and fades out (`CallVoice::conceal`). The
//!    network takes bursts often, and silence there made the speech break up on a strong signal.
//!
//! The receiver decodes a block of 48 slots at a time, so the sound comes in pieces of about 0.7 s; `Voice` gives
//! it out at the speed of the input samples.

use super::phy::descramble;
use super::traffic::{BURST_BITS, FRAME_BITS, decode_tch_s};
use rusty_air_sdr_core::AudioBlock;
use rusty_air_sdr_core::codec::CallVoice;
use rusty_air_sdr_tetra::abi::CallInfo;
use std::collections::VecDeque;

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
/// A followed timeslot without clear voice for this long is left.
const QUIET_SEC: f64 = 1.5;
/// A burst of a call whose encryption state is not known yet waits this long for the set-up PDU.
const PENDING_SEC: f64 = 2.0;

/// A traffic burst that waits for the encryption state of its call (soft bits as received, not decoded).
struct Waiting {
    speech: i64,
    bits: [f32; BURST_BITS],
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

#[derive(Clone, Copy, Default)]
struct Entry {
    valid: bool,
    call_id: i32,
    /// 0 clear, 1 encrypted, -1 not stated.
    enc: i32,
    enc_seen: bool,
    t: f64,
}

/// The encryption state of the call in each downlink timeslot, from the call set-up PDUs (EN 300 392-2 clause 14.7).
/// A slot is clear only when a set-up PDU for the call in that slot said "clear" and the state is fresh. The call is
/// tied to the slot through the channel allocation, and only when it names the carrier that is received.
#[derive(Default)]
pub struct CallTracker {
    slot: [Entry; 4],
    main_carrier: Option<i32>,
}

impl CallTracker {
    /// The state is forgotten this long after the last PDU of the call.
    pub const TTL_SEC: f64 = 20.0;

    pub fn set_main_carrier(&mut self, c: i32) {
        self.main_carrier = Some(c);
    }

    pub fn on_event(&mut self, e: &CallInfo, now: f64) {
        match e.kind {
            3 => {
                for s in self.slot.iter_mut().filter(|s| s.call_id == e.call_id) {
                    s.valid = false;
                }
            }
            4 => {
                // a talk spurt of a call already known: its state is kept as it is
                for s in self.slot.iter_mut() {
                    if s.valid && s.call_id == e.call_id {
                        s.t = now;
                    }
                }
            }
            1 | 2 => {
                if self.main_carrier != Some(e.carrier) || e.slots <= 0 {
                    return;
                }
                for tn in 1..=4 {
                    if e.slots & (1 << (4 - tn)) == 0 {
                        continue;
                    }
                    let s = &mut self.slot[tn - 1];
                    if s.valid && s.call_id == e.call_id {
                        // "encrypted" is believed only after two messages in a row (one bad PDU must not mute a
                        // clear call); "clear" is accepted at once; "not stated" changes nothing
                        if e.enc == 1 {
                            if s.enc_seen {
                                s.enc = 1;
                            }
                            s.enc_seen = true;
                        } else if e.enc == 0 {
                            s.enc = 0;
                            s.enc_seen = false;
                        }
                        s.t = now;
                    } else {
                        *s = Entry {
                            valid: true,
                            call_id: e.call_id,
                            enc: if e.enc == 0 { 0 } else { -1 },
                            enc_seen: e.enc == 1,
                            t: now,
                        };
                    }
                }
            }
            _ => {}
        }
    }

    fn fresh(&self, tn: usize, now: f64) -> Option<&Entry> {
        let s = self.slot.get(tn.wrapping_sub(1))?;
        (s.valid && now - s.t <= Self::TTL_SEC && now >= s.t).then_some(s)
    }

    pub fn slot_state(&self, tn: usize, now: f64) -> CallEncryption {
        match self.fresh(tn, now) {
            Some(s) if s.enc >= 0 => CallEncryption {
                known: true,
                enc: s.enc == 1,
            },
            // one "encrypted" message is not yet believed, but such a call is not played as "unknown" either
            Some(s) if s.enc_seen => CallEncryption {
                known: false,
                enc: true,
            },
            _ => CallEncryption::default(),
        }
    }

    /// The call identifier of the clear call in the slot.
    pub fn slot_call(&self, tn: usize, now: f64) -> Option<i32> {
        self.fresh(tn, now)
            .filter(|s| s.enc == 0)
            .map(|s| s.call_id)
    }
}

/// What one TDMA frame of a timeslot holds.
#[derive(Clone, Copy)]
pub enum Slot<'a> {
    /// A traffic burst: its 432 soft bits, still scrambled.
    Traffic(&'a [f32]),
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
            Slot::Traffic(b) => (Some(b), false),
            Slot::Stolen => (None, true),
            Slot::Idle => (None, false),
        };
        let v = burst.map(|_| verdict(enc, self.play_unknown));
        if let Some(v) = v {
            self.last_verdict = Some(v);
        }
        let passed = v == Some(Verdict::Passed);
        let wanted = self.want_tn == 0 || self.want_tn == tn;
        let wait = self.pending.get_mut(tn.wrapping_sub(1))?;
        while wait.front().is_some_and(|w| now - w.now > PENDING_SEC) {
            wait.pop_front();
            self.refused += 1;
        }
        match (v, burst) {
            (Some(Verdict::Unknown), Some(b)) if !enc.enc && self.tn == 0 && wanted => {
                let mut bits = [0f32; BURST_BITS];
                bits.copy_from_slice(&b[..BURST_BITS]);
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

    /// One frame of the followed timeslot: `burst` is a clear traffic burst, or None. Without a burst, `lost` says
    /// that speech was lost (60 ms of concealment), else the frame is a pause (60 ms of silence).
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
            let mut l = [0f32; BURST_BITS];
            l.copy_from_slice(&b[..BURST_BITS]);
            descramble(&mut l, scr);
            match decode_tch_s(&l) {
                Some(fr) => {
                    spoke = true;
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
            let lead = (LEAD_SEC * f64::from(AUDIO_RATE)) as usize;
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
