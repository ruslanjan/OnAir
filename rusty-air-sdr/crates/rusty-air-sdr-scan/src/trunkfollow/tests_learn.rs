// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the DMR Tier III channel learner: a grant names a channel number only, and the follower finds its
//! frequency from the network's announcements, from the voice it hears, and from the line through two channels.

use super::*;
use rusty_air_sdr_core::{Decode, ModeId};
use rusty_air_sdr_engine::{Command, Snapshot};

/// The control channel, 962 kHz above the capture centre (as a real Tier III recording).
const CC: f64 = 425.975e6;
const CENTRE: f64 = 425.013e6;

/// A talkgroup voice grant as the DMR receiver gives it: channel number and voice slot, no frequency.
fn grant(ch: i64, slot: i32, tg: i64, src: i64) -> Decode {
    Decode::new(ModeId("dmr"), "Slot 1: CSBK talkgroup voice channel grant")
        .field("slot", 1)
        .field("opcode", "0x31")
        .field("source", src)
        .field("destination", tg)
        .field("type", "grant")
        .field("kind", "group")
        .field("group", true)
        .field("channel", ch)
        .field("channel_slot", slot)
}

/// The voice of a call on `slot`; `wide_hz`: heard by a whole-span receiver on that carrier.
fn voice(slot: i32, tg: i64, src: i64, wide_hz: Option<f64>) -> Decode {
    let d = Decode::new(ModeId("dmr"), "group call")
        .field("slot", slot)
        .field("kind", "group")
        .field("source", src)
        .field("destination", tg);
    match wide_hz {
        Some(h) => d.field("wide_freq_hz", format!("{h:.0}")),
        None => d,
    }
}

fn snap(second_active: bool) -> Snapshot {
    let mut s = Snapshot {
        running: true,
        center: CENTRE,
        sample_rate: 2.4e6,
        ..Default::default()
    };
    s.second.active = second_active;
    s
}

fn follower() -> Follower {
    let mut f = Follower::new(PoolConfig::default());
    f.set_control_channel(CC);
    f.step(&snap(false), &[], 0.0);
    f
}

#[test]
fn a_channel_heard_on_the_control_carrier_is_learnt_and_followed() {
    let mut f = follower();
    // channel 578 slot 2 has no frequency: nothing is followed, the grant waits for its voice
    let g = grant(578, 2, 1391, 1397);
    assert!(
        f.step(&snap(false), std::slice::from_ref(&g), 1.0)
            .is_empty()
    );
    // the voice of that call on slot 2 of the control carrier itself (the main receiver)
    f.step(&snap(false), &[voice(2, 1391, 1397, None)], 1.4);
    assert_eq!(f.last_learnt, Some((578, CC)));
    assert_eq!(f.learner.freq(578), Some((CC, Learnt::Heard)));
    // the next grant of that channel goes there: the second mode on slot 2 of the control carrier
    let cmds = f.step(&snap(false), &[grant(578, 2, 3041, 3012)], 10.0);
    match cmds.as_slice() {
        [Command::SetSecondMode(Some(s))] => assert_eq!((s.mode.0, s.freq), ("dmr", CC)),
        c => panic!("{c:?}"),
    }
}

#[test]
fn whole_span_receivers_teach_channels_and_the_line_gives_the_rest() {
    let mut f = follower();
    let other = 425.1625e6;
    f.step(&snap(false), &[grant(578, 1, 100, 1)], 1.0);
    f.step(&snap(false), &[voice(1, 100, 1, Some(CC + 300.0))], 1.5);
    f.step(&snap(false), &[grant(513, 2, 200, 2)], 2.0);
    // another talkgroup's voice on that carrier does not count, the right one does
    f.step(&snap(false), &[voice(2, 999, 2, Some(other))], 2.2);
    assert_eq!(f.learner.freq(513), None);
    f.step(&snap(false), &[voice(2, 200, 2, Some(other))], 2.5);
    assert_eq!(f.learner.freq(513), Some((other, Learnt::Heard)));
    // two channels 65 numbers and 812.5 kHz apart: a 12.5 kHz raster. Channel 611 is outside the capture.
    let (base, spacing) = f.learner.line().unwrap();
    assert_eq!(spacing, 12_500.0);
    assert!((base - (CC - 578.0 * 12_500.0)).abs() < 400.0, "{base}");
    let (hz, how) = f.learner.freq(611).unwrap();
    assert_eq!(how, Learnt::Estimated);
    assert!((hz - 426.3875e6).abs() < 400.0, "{hz}");
}

#[test]
fn unclear_matches_teach_nothing() {
    let mut l = ChannelLearner::default();
    let ev = |ch: i64, slot: i32, tg: i64, src: i64| crate::trunkpool::GrantEvent {
        proto: crate::trunkpool::Proto::DmrTier3,
        channel: ch,
        slot,
        tg,
        src,
        ..Default::default()
    };
    // the same talkgroup granted on two channels: the newer grant is where the call is now
    l.note_grant(0.0, &ev(10, 1, 5, 7));
    l.note_grant(0.1, &ev(11, 1, 5, 7));
    assert_eq!(
        l.note_decode(0.5, &voice(1, 5, 7, Some(430e6)), None),
        Some((11, 430e6))
    );
    l.clear();
    // too late after the grant
    l.note_grant(10.0, &ev(12, 1, 6, 8));
    assert_eq!(
        l.note_decode(
            10.0 + learn::MATCH_S + 1.0,
            &voice(1, 6, 8, Some(430e6)),
            None
        ),
        None
    );
    // another talker, another slot, no carrier known: nothing
    l.note_grant(20.0, &ev(13, 2, 6, 8));
    assert_eq!(
        l.note_decode(20.1, &voice(2, 6, 9, Some(430e6)), None),
        None
    );
    assert_eq!(
        l.note_decode(20.1, &voice(1, 6, 8, Some(430e6)), None),
        None
    );
    assert_eq!(l.note_decode(20.1, &voice(2, 6, 8, None), None), None);
    // a newer grant of the talkgroup replaces the older one: a reply after it is not on the old channel
    l.note_grant(30.0, &ev(40, 1, 9, 1));
    l.note_grant(30.5, &ev(41, 1, 9, 2));
    assert_eq!(
        l.note_decode(31.0, &voice(1, 9, 1, Some(431e6)), None),
        None
    );
    assert_eq!(
        l.note_decode(31.0, &voice(1, 9, 2, Some(431e6)), None),
        Some((41, 431e6))
    );
    // one carrier is one channel: a second channel heard there once does not take it from one heard twice
    l.note_grant(32.0, &ev(41, 1, 9, 2));
    assert!(
        l.note_decode(32.1, &voice(1, 9, 2, Some(431e6)), None)
            .is_some()
    );
    l.note_grant(33.0, &ev(42, 1, 9, 3));
    assert_eq!(
        l.note_decode(33.1, &voice(1, 9, 3, Some(431e6)), None),
        None
    );
    assert_eq!((l.freq(41).map(|x| x.0), l.freq(42)), (Some(431e6), None));
    l.clear();
    l.note_grant(20.0, &ev(13, 2, 6, 8));
    // a control block that names the talkgroup is not its voice
    assert_eq!(
        l.note_decode(
            20.2,
            &grant(13, 2, 6, 8).field("wide_freq_hz", "430000000"),
            None
        ),
        None
    );
    assert!(l.known().is_empty());
    // one channel known: no line
    assert_eq!(
        l.note_decode(20.3, &voice(2, 6, 8, Some(430e6)), None),
        Some((13, 430e6))
    );
    assert_eq!(l.line(), None);
    assert_eq!(l.freq(14), None);
    // a spacing that is not on the 6.25 kHz raster is no line
    assert!(l.announce(14, 430.004e6));
    assert_eq!(l.line(), None);
}

#[test]
fn the_networks_announcement_wins_and_is_read_from_its_decode() {
    let mut f = follower();
    let ann = Decode::new(ModeId("dmr"), "Slot 1: channel 611 is 426.38750 MHz")
        .field("type", "channel_freq")
        .field("kind", "control")
        .field("channel", 611)
        .field("freq_hz", "426387500");
    f.step(&snap(false), &[ann], 0.5);
    assert_eq!(f.learner.freq(611), Some((426.3875e6, Learnt::Announced)));
    // a grant with its frequency (absolute parameters) needs no plan
    let g = grant(611, 1, 3041, 3002).field("freq_hz", "426387500");
    let pg = grant_from_decode(&g, &f.pool.plan).unwrap();
    assert_eq!(pg.freq_hz, 426.3875e6);
    // while the second mode decodes another carrier, the main receiver's voice teaches nothing
    f.step(&snap(true), &[grant(700, 1, 1, 1)], 1.0);
    f.step(&snap(true), &[voice(1, 1, 1, None)], 1.2);
    assert_eq!(f.learner.freq(700), None);
}
