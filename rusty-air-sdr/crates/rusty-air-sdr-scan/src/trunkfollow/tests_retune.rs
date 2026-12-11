// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of one radio that leaves the control channel for a call outside
//! its capture and comes back when the call ends.

use super::*;
use crate::trunkpool::{CallState, PoolConfig};
use rusty_air_sdr_core::{Decode, ModeId};
use rusty_air_sdr_engine::{Command, Snapshot};

const CC: f64 = 425.0125e6;
/// The capture centre: the control channel is 300 kHz above it.
const HOME: f64 = 424.7125e6;
const VOICE: f64 = 427.5e6;

fn grant(tg: &str, hz: f64) -> Decode {
    Decode::new(ModeId("dmr"), "TV_GRANT")
        .field("type", "grant")
        .field("tg", tg)
        .field("freq_hz", format!("{hz}"))
}

fn snap(centre: f64, second_active: bool, locked: bool) -> Snapshot {
    let mut s = Snapshot {
        running: true,
        center: centre,
        sample_rate: 2.4e6,
        ..Default::default()
    };
    s.second.active = second_active;
    s.second.status.locked = locked;
    s
}

fn follower(leave: bool, can_retune: bool) -> Follower {
    let mut f = Follower::new(PoolConfig {
        leave_control: leave,
        ..PoolConfig::default()
    });
    f.set_can_retune(can_retune);
    f.set_control_channel(CC);
    f
}

#[test]
fn a_call_outside_the_capture_is_followed_by_a_retune_and_back() {
    let mut f = follower(true, true);
    let home = snap(HOME, false, false);
    assert!(f.step(&home, &[], 0.0).is_empty());
    let cmds = f.step(&home, &[grant("90", VOICE)], 1.0);
    // The voice channel goes where the control channel was: 300 kHz above the centre.
    let centre = VOICE - (CC - HOME);
    match cmds.as_slice() {
        [Command::SetCenter(c), Command::SetSecondMode(Some(s))] => {
            assert_eq!(
                (*c, s.mode.0, s.freq, s.audio),
                (centre, "dmr", VOICE, true)
            )
        }
        c => panic!("{c:?}"),
    }
    let a = f.away().expect("away");
    assert_eq!(
        (a.home_hz, a.call_centre_hz, a.voice_hz),
        (HOME, centre, VOICE)
    );
    // The host shows the voice channel now: the control channel stays.
    f.set_control_channel(VOICE);
    assert_eq!(f.pool.control_channel_hz(), CC);
    assert_eq!(f.pool.now_talking()[0].state, CallState::Tuning);
    // The radio is still on its way: no voice yet, nothing new to send.
    assert!(f.step(&snap(HOME, false, false), &[], 1.2).is_empty());
    // At the call, the second mode hears it.
    let call = snap(centre, true, true);
    assert!(f.step(&call, &[], 1.6).is_empty());
    let c = f.pool.now_talking();
    assert_eq!(
        (c.len(), c[0].tg, c[0].state, c[0].followed),
        (1, 90, CallState::Active, true)
    );
    assert!(
        f.pool.status_line(1.6).contains("left the control channel"),
        "{}",
        f.pool.status_line(1.6)
    );
    // A long call: no grants for many seconds, the control channel is not "lost".
    for k in 0..20 {
        assert!(f.step(&call, &[], 2.0 + f64::from(k)).is_empty());
    }
    assert!(!f.pool.control_lost(21.0), "{}", f.pool.status_line(21.0));
    // Another call meanwhile is missed (one radio).
    f.step(&call, &[grant("91", 428.0e6)], 21.5);
    assert!(f.pool.calls().iter().any(|r| r.tg == 91 && !r.followed));
    // Voice stops: after the hang time the radio goes back.
    let quiet = snap(centre, true, false);
    let mut back = Vec::new();
    for k in 0..6 {
        back.extend(f.step(&quiet, &[], 22.0 + f64::from(k)));
    }
    assert!(
        matches!(back.as_slice(), [Command::SetSecondMode(None), Command::SetCenter(c)] if *c == HOME),
        "{back:?}"
    );
    assert!(f.away().is_none() && f.pool.now_talking().is_empty());
    let r = f.pool.calls().iter().find(|r| r.tg == 90).unwrap();
    assert_eq!(r.end_reason, "hang time over");
    // Back home: the control channel has its time to be heard again.
    assert!(!f.pool.control_lost(28.0));
    f.set_control_channel(CC);
    // The next call outside goes the same way.
    let cmds = f.step(&home, &[grant("92", VOICE)], 30.0);
    assert!(
        matches!(cmds.first(), Some(Command::SetCenter(_))),
        "{cmds:?}"
    );
    // Off while away: back to the control channel.
    let off = f.stop(31.0);
    assert!(
        matches!(off.as_slice(), [Command::SetSecondMode(None), Command::SetCenter(c)] if *c == HOME),
        "{off:?}"
    );
}

#[test]
fn a_retune_that_never_hears_the_call_comes_back() {
    let mut f = follower(true, true);
    let home = snap(HOME, false, false);
    f.step(&home, &[grant("90", VOICE)], 1.0);
    let centre = f.away().unwrap().call_centre_hz;
    let mut back = Vec::new();
    for k in 0..10 {
        back.extend(f.step(&snap(centre, true, false), &[], 1.5 + 0.5 * f64::from(k)));
    }
    assert!(
        matches!(back.last(), Some(Command::SetCenter(c)) if *c == HOME),
        "{back:?}"
    );
    let r = &f.pool.calls()[0];
    assert!(r.missed && r.note.contains("no signal"), "{r:?}");
}

#[test]
fn no_retune_when_off_for_a_recording_or_inside_the_capture() {
    // Off (the default): logged as outside, the hint names the setting.
    let mut f = follower(false, true);
    assert!(
        f.step(&snap(HOME, false, false), &[grant("90", VOICE)], 1.0)
            .is_empty()
    );
    assert!(
        f.pool.calls()[0].note.contains("Retune for calls outside"),
        "{:?}",
        f.pool.calls()
    );
    // A recording cannot retune.
    let mut f = follower(true, false);
    assert!(
        f.step(&snap(HOME, false, false), &[grant("90", VOICE)], 1.0)
            .is_empty()
    );
    assert!(
        f.pool.calls()[0].note.contains("cannot retune"),
        "{:?}",
        f.pool.calls()
    );
    // Inside the capture: a slice as before, no retune.
    let mut f = follower(true, true);
    let cmds = f.step(&snap(HOME, false, false), &[grant("90", 425.3e6)], 1.0);
    assert!(
        matches!(cmds.as_slice(), [Command::SetSecondMode(Some(_))]),
        "{cmds:?}"
    );
    assert!(f.away().is_none());
    // A call outside while the slice is busy: not followed, the radio stays.
    let cmds = f.step(&snap(HOME, true, true), &[grant("91", VOICE)], 1.5);
    assert!(cmds.is_empty(), "{cmds:?}");
    assert!(f.away().is_none());
    assert!(
        f.pool
            .calls()
            .iter()
            .any(|r| r.tg == 91 && r.note.contains("on another call"))
    );
}

#[test]
fn encrypted_calls_never_move_the_radio() {
    let mut f = follower(true, true);
    let g = grant("90", VOICE).field("encrypted", "true");
    assert!(f.step(&snap(HOME, false, false), &[g], 1.0).is_empty());
    assert!(f.away().is_none());
}
