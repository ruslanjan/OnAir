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
