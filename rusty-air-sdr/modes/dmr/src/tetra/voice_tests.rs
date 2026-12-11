// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the TETRA voice path with a stand-in codec.

use super::frag::FragReassembler;
use super::phy::scramble;
use super::traffic::{BURST_BITS, FRAME_BITS, HALF_BITS, encode_tch_s, encode_tch_s_half};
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
    // the set-up is repeated at 2.5 s: a burst at 2.2 s (before it, in the same block) is still clear; a burst
    // before the first set-up is not
    t.on_event(&setup(7, 0, 0b0100), 2.5);
    assert_eq!(verdict(t.slot_state(2, 2.2), false), Verdict::Passed);
    assert_eq!(verdict(t.slot_state(2, 0.9), false), Verdict::Unknown);
    assert_eq!(verdict(t.slot_state(2, 30.0), false), Verdict::Unknown);
    // encrypted needs two messages; then it wins until a clear one
    t.on_event(&setup(9, 1, 0b0010), 3.0);
    assert_eq!(verdict(t.slot_state(3, 3.0), true), Verdict::Unknown);
    t.on_event(&setup(9, 1, 0b0010), 3.1);
    assert_eq!(verdict(t.slot_state(3, 3.2), true), Verdict::Encrypted);
    // a clear message after that: clear from its time on, the bursts before it stay refused
    t.on_event(&setup(9, 0, 0b0010), 3.5);
    assert_eq!(verdict(t.slot_state(3, 3.6), true), Verdict::Passed);
    assert_ne!(verdict(t.slot_state(3, 3.3), false), Verdict::Passed);
    // a state that is too old does not come back with a repeat: it starts again at the repeat
    t.on_event(&setup(9, 0, 0b0010), 40.0);
    assert_eq!(verdict(t.slot_state(3, 39.0), false), Verdict::Unknown);
    assert_eq!(verdict(t.slot_state(3, 40.5), false), Verdict::Passed);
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
    // 4 bursts of speech and 2 of silence, 480 samples each, and silence in front: the sound that starts lasts 0.8 s
    let a = v.take_audio(10.0).unwrap();
    assert_eq!(a.rate, AUDIO_RATE);
    assert_eq!(a.samples.len(), 6400);
    let lead = 6400 - 6 * 480;
    assert!(a.samples[..lead].iter().all(|&s| s == 0.0));
    assert!(a.samples[lead + 100] > 0.0 && a.samples[lead + 3 * 480 + 100] == 0.0);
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
    // a long loss is silent after 60 ms; a pause is silence, and a stolen burst after a pause too
    assert!(fr(8).iter().all(|&s| s == 0.0));
    assert!(fr(9).iter().all(|&s| s == 0.0));
    assert!(fr(10).iter().all(|&s| s == 0.0));
}

#[test]
fn a_stolen_first_half_keeps_the_speech_of_the_second_half() {
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let b = burst();
    let a: Vec<u8> = (0..FRAME_BITS).map(|i| (i % 7 == 0) as u8).collect();
    let mut t = encode_tch_s_half(&a);
    scramble(&mut t, SCR);
    let h: Vec<f32> = t.iter().map(|&x| if x == 1 { 1.0 } else { -1.0 }).collect();
    assert_eq!(h.len(), HALF_BITS);
    let noise: Vec<f32> = (0..HALF_BITS)
        .map(|i| if (i * 7919) % 13 < 6 { 1.0 } else { -1.0 })
        .collect();
    v.frame(2, 0, Slot::Traffic(&b), CLEAR, SCR, 0.00);
    v.frame(2, 1, Slot::Half(&h), CLEAR, SCR, 0.06);
    v.frame(2, 2, Slot::Traffic(&b), CLEAR, SCR, 0.12);
    // a second half that is not speech: the full 60 ms are lost
    v.frame(2, 3, Slot::Half(&noise), CLEAR, SCR, 0.18);
    assert_eq!((v.frames, v.crc_bad), (5, 1));
    let au = v.take_audio(10.0).unwrap();
    // each frame gives 60 ms, also the one with a stolen half
    let lead = au.samples.len() - 4 * 480;
    let fr = |i: usize| &au.samples[lead + i * 480..lead + (i + 1) * 480];
    let level = 1000.0 / 32768.0;
    // 30 ms of concealment (it gets quieter), then the speech frame at its full level
    assert!((fr(1)[0] - level).abs() < 1e-4 && fr(1)[239] < 0.6 * level);
    assert!(fr(1)[240] == 0.0 && fr(1)[300..].iter().all(|&s| s == level));
    assert!(fr(2).iter().all(|&s| s == level));
    // an encrypted call: the half slot is not decoded
    let mut v = Voice::default();
    let enc = CallEncryption {
        known: true,
        enc: true,
    };
    v.frame(2, 0, Slot::Half(&h), enc, SCR, 0.0);
    assert_eq!((v.frames, v.refused), (0, 1));
    assert!(v.take_audio(1.0).is_none());
}

#[test]
fn a_call_that_starts_with_one_burst_has_no_hole() {
    let _g = install_local(Arc::new(Set));
    let mut v = Voice::default();
    let b = burst();
    // the first block of the call holds one burst, the next blocks (0.68 s each) hold twelve
    v.frame(2, 0, Slot::Traffic(&b), CLEAR, SCR, 0.0);
    let mut out = Vec::new();
    let mut speech = 1;
    for _ in 0..3 {
        for _ in 0..68 {
            let a = v
                .take_audio(0.01)
                .expect("the output ran empty inside the call");
            out.extend(a.samples);
        }
        for _ in 0..12 {
            v.frame(2, speech, Slot::Traffic(&b), CLEAR, SCR, 0.0);
            speech += 1;
        }
    }
    // silence only in front of the speech
    let first = out.iter().position(|&s| s != 0.0).unwrap();
    assert!(out[first..].iter().all(|&s| s != 0.0));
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
