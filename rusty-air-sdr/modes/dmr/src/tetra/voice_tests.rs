// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the TETRA voice path with a stand-in codec.

use super::frag::FragReassembler;
use super::phy::scramble;
use super::traffic::{BURST_BITS, FRAME_BITS, encode_tch_s};
use super::voice::*;
use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder, install_local};
use rusty_air_sdr_tetra::abi::CallInfo;
use std::sync::Arc;

struct Tone;
impl SpeechDecoder for Tone {
    fn sample_rate(&self) -> u32 {
        8000
    }
    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        assert_eq!(coded.len(), FRAME_BITS);
        vec![1000; 240]
    }
}
struct Set;
impl SpeechCodecs for Set {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        (id == "tetra").then(|| Box::new(Tone) as Box<dyn SpeechDecoder>)
    }
    fn available(&self, id: &str) -> bool {
        id == "tetra"
    }
}

const SCR: u32 = 0x1234_5677;

fn burst() -> Vec<f32> {
    let a: Vec<u8> = (0..FRAME_BITS).map(|i| (i % 3 == 0) as u8).collect();
    let b: Vec<u8> = (0..FRAME_BITS).map(|i| (i % 5 == 0) as u8).collect();
    let mut t = encode_tch_s(&a, &b);
    scramble(&mut t, SCR);
    t.iter().map(|&x| if x == 1 { 1.0 } else { -1.0 }).collect()
}

fn setup(call_id: i32, enc: i32, slots: i32) -> CallInfo {
    CallInfo {
        kind: 1,
        call_id,
        enc,
        slots,
        carrier: 3711,
        ..CallInfo::default()
    }
}

const CLEAR: CallEncryption = CallEncryption {
    known: true,
    enc: false,
};

#[test]
fn tracker_gates_by_set_up() {
    let mut t = CallTracker::default();
    t.on_event(&setup(7, 0, 0b0100), 1.0);
    assert!(!t.slot_state(2, 1.0).known, "no main carrier yet");
    t.set_main_carrier(3711);
    t.on_event(&setup(7, 0, 0b0100), 1.0);
    assert_eq!(verdict(t.slot_state(2, 2.0), false), Verdict::Passed);
    assert_eq!(t.slot_call(2, 2.0), Some(7));
    assert_eq!(verdict(t.slot_state(3, 2.0), false), Verdict::Unknown);
    assert_eq!(verdict(t.slot_state(3, 2.0), true), Verdict::Passed);
    assert_eq!(
        verdict(t.slot_state(2, 30.0), false),
        Verdict::Unknown,
        "expired"
    );
    // encrypted needs two messages; then it wins until a clear one
    t.on_event(&setup(9, 1, 0b0010), 3.0);
    assert_eq!(verdict(t.slot_state(3, 3.0), true), Verdict::Unknown);
    t.on_event(&setup(9, 1, 0b0010), 3.1);
    assert_eq!(verdict(t.slot_state(3, 3.2), true), Verdict::Encrypted);
    // another carrier: ignored
    let mut other = setup(11, 0, 0b0001);
    other.carrier = 3700;
    t.on_event(&other, 3.0);
    assert!(!t.slot_state(4, 3.0).known);
    // release
    t.on_event(
        &CallInfo {
            kind: 3,
            call_id: 7,
            ..CallInfo::default()
        },
        4.0,
    );
    assert!(!t.slot_state(2, 4.0).known);
}

#[test]
fn clear_call_is_played_with_its_pauses() {
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let b = burst();
    // two bursts before the set-up is known: they wait
    assert!(
        v.frame(
            2,
            10,
            Slot::Traffic(&b),
            CallEncryption::default(),
            SCR,
            0.00
        )
        .is_none()
    );
    assert!(
        v.frame(
            2,
            11,
            Slot::Traffic(&b),
            CallEncryption::default(),
            SCR,
            0.06
        )
        .is_none()
    );
    assert_eq!((v.frames, v.timeslot()), (0, 0));
    // the set-up said clear: the waiting bursts and this one are played
    let ev = v.frame(2, 12, Slot::Traffic(&b), CLEAR, SCR, 0.12);
    assert_eq!(ev, Some(VoiceEvent::Start { tn: 2 }));
    assert_eq!((v.frames, v.timeslot()), (6, 2));
    // another timeslot is not played; a frame without a burst and a lost frame give silence
    v.frame(3, 12, Slot::Traffic(&b), CLEAR, SCR, 0.13);
    v.frame(2, 13, Slot::Idle, CLEAR, SCR, 0.18);
    v.frame(2, 15, Slot::Traffic(&b), CLEAR, SCR, 0.30);
    assert_eq!(v.frames, 8);
    // 4 bursts of speech and 2 of silence, 480 samples each, and the lead
    let a = v.take_audio(10.0).unwrap();
    assert_eq!(a.rate, AUDIO_RATE);
    assert_eq!(a.samples.len(), 6 * 480 + 1200);
    assert!(a.samples[1200 + 100] > 0.0 && a.samples[1200 + 3 * 480 + 100] == 0.0);
    assert!(v.end_of_block(0.5).is_none());
    let end = v.end_of_block(3.0);
    assert!(
        matches!(
            end,
            Some(VoiceEvent::End {
                tn: 2,
                frames: 8,
                ..
            })
        ),
        "{end:?}"
    );
    assert_eq!(v.timeslot(), 0);
}

#[test]
fn encrypted_and_unknown_calls_are_not_decoded() {
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let b = burst();
    let enc = CallEncryption {
        known: true,
        enc: true,
    };
    for i in 0..5 {
        assert!(
            v.frame(1, i, Slot::Traffic(&b), enc, SCR, i as f64 * 0.06)
                .is_none()
        );
    }
    // unknown: waits 2 s, then is dropped
    for i in 0..50 {
        v.frame(
            2,
            i,
            Slot::Traffic(&b),
            CallEncryption::default(),
            SCR,
            i as f64 * 0.06,
        );
    }
    assert_eq!((v.frames, v.timeslot()), (0, 0));
    assert!(v.refused >= 5 + 10 && v.take_audio(1.0).is_none());
    assert_eq!(v.status(), Verdict::Unknown.text());
    // the user's choice: play it
    v.play_unknown = true;
    assert!(
        v.frame(
            2,
            50,
            Slot::Traffic(&b),
            CallEncryption::default(),
            SCR,
            3.0
        )
        .is_some()
    );
    assert!(v.frames >= 2);
}

#[test]
fn missing_codec_and_bad_bursts() {
    let mut v = Voice::default();
    let b = burst();
    v.frame(2, 0, Slot::Traffic(&b), CLEAR, SCR, 0.0);
    assert!(v.codec_missing() && v.take_audio(1.0).is_none());
    assert!(v.status().contains("codec tetra missing"));
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let noise: Vec<f32> = (0..BURST_BITS)
        .map(|i| if i * 7 % 3 == 0 { 1.0 } else { -1.0 })
        .collect();
    v.frame(2, 0, Slot::Traffic(&noise), CLEAR, SCR, 0.0);
    assert_eq!((v.frames, v.crc_bad), (0, 1));
}

#[test]
fn fragments_join() {
    let mut f = FragReassembler::default();
    assert!(f.feed(2, &[1, 1], (0, 0, 0)).is_none(), "no start");
    assert!(f.feed(1, &[1, 0], (5, 4, 3711)).is_none());
    assert!(f.feed(2, &[0, 1], (0, 0, 0)).is_none());
    let (sdu, meta) = f.feed(3, &[1], (0, 0, 0)).unwrap();
    assert_eq!((sdu, meta), (vec![1, 0, 0, 1, 1], (5, 4, 3711)));
    assert!(f.feed(3, &[1], (0, 0, 0)).is_none());
}

#[test]
fn lost_speech_is_concealed_and_a_pause_is_silent() {
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let b = burst();
    let noise: Vec<f32> = (0..BURST_BITS)
        .map(|i| if (i * 7919) % 13 < 6 { 1.0 } else { -1.0 })
        .collect();
    // speech, a stolen burst, speech, a burst that fails its check, a frame that was not received (5), speech,
    // then two stolen bursts and a pause
    v.frame(2, 0, Slot::Traffic(&b), CLEAR, SCR, 0.00);
    v.frame(2, 1, Slot::Stolen, CLEAR, SCR, 0.06);
    v.frame(2, 2, Slot::Traffic(&b), CLEAR, SCR, 0.12);
    v.frame(2, 3, Slot::Traffic(&noise), CLEAR, SCR, 0.18);
    v.frame(2, 4, Slot::Traffic(&b), CLEAR, SCR, 0.24);
    v.frame(2, 6, Slot::Traffic(&b), CLEAR, SCR, 0.36);
    v.frame(2, 7, Slot::Stolen, CLEAR, SCR, 0.42);
    v.frame(2, 8, Slot::Stolen, CLEAR, SCR, 0.48);
    v.frame(2, 9, Slot::Idle, CLEAR, SCR, 0.54);
    v.frame(2, 10, Slot::Stolen, CLEAR, SCR, 0.60);
    assert_eq!((v.frames, v.crc_bad), (8, 1));
    let a = v.take_audio(10.0).unwrap();
    assert_eq!(a.samples.len(), 11 * 480 + 1200);
    let fr = |i: usize| &a.samples[1200 + i * 480..1200 + (i + 1) * 480];
    let level = 1000.0 / 32768.0;
    // each lost burst continues the sound and gets quieter; it is not a hole
    for i in [1, 3, 5, 7] {
        assert!((fr(i)[0] - level).abs() < 1e-4, "frame {i}: {}", fr(i)[0]);
        assert!(fr(i)[479] > 0.0 && fr(i)[479] < 0.5 * level, "frame {i}");
    }
    // the speech after it fades in and then has its full level
    for i in [2, 4, 6] {
        assert!(fr(i)[0] == 0.0 && fr(i)[20] < level && fr(i)[100] == level);
    }
    // a long loss is silent after 90 ms; a pause is silence, and a stolen burst after a pause too
    assert!(fr(8)[..240].iter().any(|&s| s > 0.0) && fr(8)[240..].iter().all(|&s| s == 0.0));
    assert!(fr(9).iter().all(|&s| s == 0.0));
    assert!(fr(10).iter().all(|&s| s == 0.0));
}
