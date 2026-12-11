// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the TETRA voice path with a stand-in codec.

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
        v.frame(2, 10, Some(&b), CallEncryption::default(), SCR, 0.00)
            .is_none()
    );
    assert!(
        v.frame(2, 11, Some(&b), CallEncryption::default(), SCR, 0.06)
            .is_none()
    );
    assert_eq!((v.frames, v.timeslot()), (0, 0));
    // the set-up said clear: the waiting bursts and this one are played
    let ev = v.frame(2, 12, Some(&b), CLEAR, SCR, 0.12);
    assert_eq!(ev, Some(VoiceEvent::Start { tn: 2 }));
    assert_eq!((v.frames, v.timeslot()), (6, 2));
    // another timeslot is not played; a frame without a burst and a lost frame give silence
    v.frame(3, 12, Some(&b), CLEAR, SCR, 0.13);
    v.frame(2, 13, None, CLEAR, SCR, 0.18);
    v.frame(2, 15, Some(&b), CLEAR, SCR, 0.30);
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
        assert!(v.frame(1, i, Some(&b), enc, SCR, i as f64 * 0.06).is_none());
    }
    // unknown: waits 2 s, then is dropped
    for i in 0..50 {
        v.frame(
            2,
            i,
            Some(&b),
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
        v.frame(2, 50, Some(&b), CallEncryption::default(), SCR, 3.0)
            .is_some()
    );
    assert!(v.frames >= 2);
}

#[test]
fn missing_codec_and_bad_bursts() {
    let mut v = Voice::default();
    let b = burst();
    v.frame(2, 0, Some(&b), CLEAR, SCR, 0.0);
    assert!(v.codec_missing() && v.take_audio(1.0).is_none());
    assert!(v.status().contains("codec tetra missing"));
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let noise: Vec<f32> = (0..BURST_BITS)
        .map(|i| if i * 7 % 3 == 0 { 1.0 } else { -1.0 })
        .collect();
    v.frame(2, 0, Some(&noise), CLEAR, SCR, 0.0);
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

/// The decodes of a call carry what the Calls tab needs: the call identifier on the signalling and on the voice of its
/// timeslot, the length at the end, and a call identifier that the network uses again is a new call.
#[test]
fn the_decodes_of_a_call_feed_the_call_list() {
    use rusty_air_sdr_tetra::abi::MacBlock;
    let mut rx = super::TetraReceiver::new();
    rx.calls.set_main_carrier(3711);
    let block = |rx: &mut super::TetraReceiver, c: CallInfo, now: f64| {
        let mut b = MacBlock {
            n_call: 1,
            ..MacBlock::default()
        };
        b.call[0] = c;
        rx.apply_block(&b, &[], &[], now);
        std::mem::take(&mut rx.out)
    };
    let get = |d: &rusty_air_sdr_core::Decode, k: &str| {
        d.fields.iter().find(|f| f.0 == k).map(|f| f.1.clone())
    };
    let release = CallInfo {
        kind: 3,
        call_id: 7,
        enc: -1,
        slots: -1,
        carrier: -1,
        ..CallInfo::default()
    };
    for round in 0..2 {
        let t = f64::from(round) * 30.0;
        let d = block(&mut rx, setup(7, 0, 0b0100), t);
        assert_eq!(d.len(), 1, "round {round}");
        assert_eq!(d[0].summary, "TETRA call 7: set-up on timeslots 0100");
        assert_eq!(
            (get(&d[0], "call_id").as_deref(), get(&d[0], "released")),
            (Some("7"), None)
        );
        assert!(
            block(&mut rx, setup(7, 0, 0b0100), t + 1.0).is_empty(),
            "the repeated set-up is one decode"
        );
        rx.voice_event(VoiceEvent::Start { tn: 2 }, t + 1.0);
        let mut v = std::mem::take(&mut rx.out);
        let d = block(&mut rx, release, t + 5.0);
        // no channel allocation: no timeslots are named
        assert_eq!(d[0].summary, "TETRA call 7: release");
        assert_eq!(get(&d[0], "released").as_deref(), Some("yes"));
        rx.voice_event(
            VoiceEvent::End {
                tn: 2,
                sec: 4.0,
                frames: 66,
            },
            t + 5.0,
        );
        v.append(&mut rx.out);
        assert_eq!(v.len(), 2);
        assert!(v.iter().all(|d| get(d, "call_id").as_deref() == Some("7")
            && get(d, "timeslot").as_deref() == Some("2")));
        assert_eq!(
            (
                get(&v[1], "duration_s").as_deref(),
                get(&v[1], "voice_frames").as_deref()
            ),
            (Some("4.00"), Some("66"))
        );
    }
    // voice on a timeslot whose set-up was not heard has no call identifier
    rx.voice_event(VoiceEvent::Start { tn: 3 }, 70.0);
    assert_eq!((rx.out.len(), get(&rx.out[0], "call_id")), (1, None));
}
