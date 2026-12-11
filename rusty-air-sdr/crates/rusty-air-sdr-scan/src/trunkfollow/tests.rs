// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the trunking follower: grants from decodes, and one radio that
//! follows a call inside its capture as the second mode.

use super::*;
use crate::trunkpool::{CallState, ChannelPlan, IdenRow, PoolConfig, Proto};
use rusty_air_sdr_core::{Decode, ModeId};
use rusty_air_sdr_engine::Command;

fn grant_tg(mode: &'static str, tg: &str) -> Decode {
    Decode::new(ModeId(mode), "GRP_V_CH_GRANT")
        .field("type", "grant")
        .field("tg", tg)
        .field("src", "7001")
}

fn grant(mode: &'static str) -> Decode {
    grant_tg(mode, "101")
}

#[test]
fn grants_are_read_from_decodes() {
    let mut plan = ChannelPlan::default();
    plan.set_iden(IdenRow {
        id: 1,
        base_hz: 851.0e6,
        spacing_hz: 12_500.0,
        tx_offset_hz: -45e6,
        bw_hz: 12_500.0,
        slots: 1,
    });
    plan.set_channel(5, 460.125e6);
    let g = grant_from_decode(&grant("p25").field("freq_hz", "851012500"), &plan).unwrap();
    assert_eq!(
        (g.proto, g.tg, g.src, g.freq_hz, g.encrypted),
        (Proto::P25p1, 101, 7001, 851_012_500.0, false)
    );
    let g = grant_from_decode(
        &grant("p25").field("channel", "1-4").field("freq_hz", "0"),
        &plan,
    )
    .unwrap();
    assert_eq!((g.channel, g.freq_hz), ((1 << 12) | 4, 851.05e6));
    let g = grant_from_decode(&grant("edacs_trunking").field("lcn", "5"), &plan).unwrap();
    assert_eq!((g.proto, g.freq_hz), (Proto::Edacs, 460.125e6));
    let enc = Decode::new(ModeId("dmr"), "grant TG 9, encrypted")
        .field("type", "grant")
        .field("tg", "9")
        .field("freq_mhz", "439.5");
    let g = grant_from_decode(&enc, &plan).unwrap();
    assert!(g.encrypted && g.freq_hz == 439.5e6 && g.group);
    let unit = grant("nxdn")
        .field("group", "false")
        .field("encrypted", "no")
        .field("emergency", "1");
    let g = grant_from_decode(&unit, &plan).unwrap();
    assert!(!g.group && !g.encrypted && g.emergency);
    assert!(
        grant_from_decode(&Decode::new(ModeId("p25"), "x").field("tg", "1"), &plan).is_none(),
        "not a grant"
    );
    assert!(
        grant_from_decode(&grant("fm"), &plan).is_none(),
        "not a trunk mode"
    );
    assert!(
        grant_from_decode(
            &Decode::new(ModeId("p25"), "x").field("type", "grant"),
            &plan
        )
        .is_none(),
        "no talkgroup"
    );
    assert_eq!(voice_mode(Proto::DmrCapPlus), "dmr");
    assert_eq!(voice_mode(Proto::Mpt1327), "nfm");
}

fn snap(running: bool, second_active: bool, locked: bool) -> rusty_air_sdr_engine::Snapshot {
    let mut s = rusty_air_sdr_engine::Snapshot {
        running,
        center: 851.5e6,
        sample_rate: 2.4e6,
        ..Default::default()
    };
    s.second.active = second_active;
    s.second.status.locked = locked;
    s
}

#[test]
fn one_radio_follows_a_call_inside_its_capture() {
    let mut f = Follower::new(PoolConfig::default());
    f.pool.set_control_channel(851.5e6);
    // The radio is not running: no call is followed.
    assert!(f.step(&snap(false, false, false), &[], 0.0).is_empty());
    let g = grant("p25").field("freq_hz", "851012500");
    let cmds = f.step(&snap(true, false, false), std::slice::from_ref(&g), 1.0);
    match cmds.as_slice() {
        [Command::SetSecondMode(Some(s))] => assert_eq!(
            (s.mode, s.freq, s.audio),
            (ModeId("p25"), 851_012_500.0, true)
        ),
        c => panic!("{c:?}"),
    }
    assert_eq!(f.grants_seen, 1);
    // The second mode hears the call: active; repeats of the grant keep it.
    assert!(
        f.step(&snap(true, true, true), std::slice::from_ref(&g), 1.5)
            .is_empty()
    );
    let c = f.pool.now_talking();
    assert_eq!((c.len(), c[0].tg, c[0].state), (1, 101, CallState::Active));
    // A second call while the one slice is busy is not followed.
    let g2 = grant_tg("p25", "202").field("freq_hz", "851100000");
    f.step(&snap(true, true, true), &[g2], 2.0);
    assert!(
        f.pool.calls().iter().any(|r| r.tg == 202 && !r.followed),
        "{:?}",
        f.pool.calls()
    );
    // Silence for longer than the hang time: the call ends, the second mode goes off.
    let mut off = Vec::new();
    for k in 0..10 {
        off.extend(f.step(&snap(true, true, false), &[], 3.0 + f64::from(k)));
    }
    assert!(
        matches!(off.as_slice(), [Command::SetSecondMode(None)]),
        "{off:?}"
    );
    assert!(f.pool.now_talking().is_empty());
    // A call outside the capture cannot be followed with one radio.
    let far = grant_tg("p25", "303").field("freq_hz", "860000000");
    assert!(f.step(&snap(true, false, false), &[far], 20.0).is_empty());
    assert!(
        f.pool.status_line(20.0).contains("Control channel only"),
        "{}",
        f.pool.status_line(20.0)
    );
    // Encrypted calls are never followed.
    let enc = grant_tg("p25", "404")
        .field("freq_hz", "851200000")
        .field("encrypted", "true");
    assert!(f.step(&snap(true, false, false), &[enc], 21.0).is_empty());
    assert!(
        f.pool
            .calls()
            .iter()
            .any(|r| r.tg == 404 && r.encrypted && !r.followed)
    );
    // Stop: nothing open, nothing to send.
    assert!(f.stop(22.0).is_empty());
}

#[test]
fn p25_update_gives_two_grants_and_nxdn_reads_dst() {
    let plan = ChannelPlan::default();
    // as the P25 receiver writes a GRP_V_CH_GRANT_UPDT whose identifier table is known
    let d = Decode::new(
        ModeId("p25"),
        "GRP_V_CH_GRANT_UPDT TG 100 on 1-1, TG 200 on 1-2",
    )
    .field("type", "grant")
    .field("tg", "100")
    .field("channel", "1-1 (851.01250 MHz)")
    .field("channel_id", "1-1")
    .field("freq_hz", "851012500")
    .field("tg2", "200")
    .field("channel_id2", "1-2")
    .field("freq_hz2", "851025000");
    let g = grants_from_decode(&d, &plan);
    assert_eq!(g.len(), 2);
    assert_eq!(
        (g[0].tg, g[0].channel, g[0].freq_hz),
        (100, (1 << 12) | 1, 851_012_500.0)
    );
    assert_eq!(
        (g[1].tg, g[1].channel, g[1].freq_hz, g[1].src),
        (200, (1 << 12) | 2, 851_025_000.0, -1)
    );
    // the display channel text alone still gives the channel number
    let d = grant("p25").field("channel", "1-7 (851.08750 MHz)");
    assert_eq!(grant_from_decode(&d, &plan).unwrap().channel, (1 << 12) | 7);
    let n = Decode::new(ModeId("nxdn"), "NXDN VCALL_ASSGN")
        .field("type", "grant")
        .field("src", "12")
        .field("dst", "34")
        .field("channel", "5");
    let g = grant_from_decode(&n, &plan).unwrap();
    assert_eq!((g.tg, g.src, g.channel), (34, 12, 5));
}

#[test]
fn p25_tdma_grant_opens_phase_2_with_the_site_keys() {
    let plan = ChannelPlan::default();
    let d = grant("p25")
        .field("channel_id", "2-11")
        .field("freq_hz", "851075000")
        .field("tdma", "yes")
        .field("slot", "1")
        .field("nac", "3D0")
        .field("wacn", "BEE00")
        .field("system", "3D1");
    let g = grant_from_decode(&d, &plan).unwrap();
    assert_eq!((g.proto, g.slot), (Proto::P25p2, 1));
    assert_eq!(
        g.keys,
        vec![
            ("wacn".into(), "BEE00".into()),
            ("system".into(), "3D1".into()),
            ("nac".into(), "3D0".into())
        ]
    );
    let mut f = Follower::new(PoolConfig::default());
    f.pool.set_control_channel(851.0e6);
    let s = snap(true, false, false);
    let cmds = f.step(&s, &[d], 0.0);
    assert!(
        matches!(cmds.as_slice(), [Command::SetSecondMode(Some(m)), Command::SetSecondParams(k)]
            if m.mode.0 == "p25_phase_2" && k.len() == 3),
        "{cmds:?}"
    );
}

#[test]
fn dmr_grant_reads_the_voice_slot() {
    let mut plan = ChannelPlan::default();
    plan.set_channel(3, 425.0125e6);
    let d = Decode::new(ModeId("dmr"), "TS1: CSBK TV_GRANT")
        .field("type", "grant")
        .field("slot", "1")
        .field("source", "2001")
        .field("destination", "90")
        .field("group", "true")
        .field("channel", "3")
        .field("channel_slot", "2");
    let g = grant_from_decode(&d, &plan).unwrap();
    assert_eq!(
        (g.proto, g.tg, g.src, g.channel, g.slot, g.freq_hz),
        (Proto::DmrTier3, 90, 2001, 3, 2, 425.0125e6)
    );
}

/// A TETRA set-up with a channel allocation, as the TETRA receiver writes it: keyed on the call identifier (the
/// group address is never in a decode), the timeslot and "play the clear call" go to the voice receiver.
#[test]
fn tetra_set_up_is_followed_on_its_carrier_and_timeslot() {
    let d = |enc: &str| {
        Decode::new(ModeId("tetra"), "TETRA call 77: set-up on timeslots 0010")
            .field("call_id", 77)
            .field("event", "set-up")
            .field("encrypted", enc)
            .field("timeslots", "0010")
            .field("type", "grant")
            .field("carrier", 3712)
            .field("channel_slot", 3)
            .field("freq_hz", "392800000")
    };
    let plan = ChannelPlan::default();
    let g = grant_from_decode(&d("no"), &plan).unwrap();
    assert_eq!(
        (
            g.proto,
            g.tg,
            g.src,
            g.channel,
            g.slot,
            g.freq_hz,
            g.encrypted
        ),
        (Proto::Tetra, 77, -1, 3712, 3, 392.8e6, false)
    );
    assert_eq!(
        g.keys,
        [
            ("timeslot".into(), "3".into()),
            ("play_unknown".into(), "true".into())
        ]
    );
    // not stated: the voice receiver keeps its own check
    let g = grant_from_decode(&d("not stated"), &plan).unwrap();
    assert_eq!((g.encrypted, g.keys.len()), (false, 1));
    let g = grant_from_decode(&d("yes"), &plan).unwrap();
    assert!(g.encrypted);
    // the follower opens the second mode on the carrier with the timeslot
    let mut f = Follower::new(PoolConfig::default());
    f.pool.set_control_channel(392.775e6);
    let mut s = snap(true, false, false);
    s.center = 392.75e6;
    let cmds = f.step(&s, &[d("no")], 1.0);
    match cmds.as_slice() {
        [Command::SetSecondMode(Some(m)), Command::SetSecondParams(p)] => {
            assert_eq!((m.mode, m.freq), (ModeId("tetra"), 392.8e6));
            assert_eq!(p[0], ("timeslot".to_string(), "3".to_string()));
        }
        c => panic!("{c:?}"),
    }
}
