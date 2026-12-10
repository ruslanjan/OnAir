// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::signal::{DmoGen, RATE, demo_calls, scene_iq};
use super::*;
use crate::testutil::{field_of, run};
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};

#[test]
fn pdu_round_trips() {
    let s = SyncS {
        comm_type: 1,
        ms_flag: true,
        slot: 3,
        frame: 17,
        ai_enc_state: 2,
        tvp: 0x1234567,
        ksg: 5,
        key_number: 9,
        ..SyncS::default()
    };
    let b = encode_sync_s(&s);
    assert_eq!(b.len(), 60);
    assert_eq!(parse_sync_s(&b), Some(s));
    let m = DmMessage {
        repeater_address: 0,
        dest: 0x4D5E6F,
        src: 0x1A2B3C,
        mni: (262 << 14) | 1001,
        message_type: DM_SETUP,
        setup_known: true,
        group_call: false,
        e2e_encrypted: true,
        circuit_mode: 3,
        priority: 2,
        power_class: 4,
        timing_flag: true,
        ..DmMessage::default()
    };
    let h = encode_sync_h(&m, 0);
    assert_eq!(h.len(), 124);
    assert_eq!(parse_sync_h(&h), Some(m));
    let d = DmacData {
        ai_enc_state: 1,
        msg: DmMessage {
            dest: 77,
            src: 88,
            mni: 99,
            message_type: DM_OCCUPIED,
            group_call: true,
            ..DmMessage::default()
        },
        ..DmacData::default()
    };
    assert_eq!(parse_dmac_data(&encode_dmac_data(&d, 0, 268), 0), Some(d));
    assert!(parse_sync_s(&[0; 10]).is_none());
    assert_eq!(dm_name(15), "DM-TX CEASED");
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
    let has = |p: &dyn Fn(&Decode) -> bool| d.iter().any(p);
    assert!(
        has(&|d| field_of(d, "type") == "DM-SETUP"
            && field_of(d, "src") == "1715004"
            && field_of(d, "dest") == "5070447"
            && field_of(d, "mni") == "262/1001"),
        "{s:#?}"
    );
    assert!(has(&|d| field_of(d, "type") == "DM-OCCUPIED"), "{s:#?}");
    assert!(has(&|d| field_of(d, "type") == "DM-TX CEASED"), "{s:#?}");
    assert!(
        has(&|d| field_of(d, "type") == "call"
            && field_of(d, "src") == "1715004"
            && field_of(d, "group") == "true"
            && field_of(d, "encrypted") == "false"
            && field_of(d, "traffic_bursts") == "40"),
        "{s:#?}"
    );
    assert!(
        has(&|d| field_of(d, "type") == "call"
            && field_of(d, "src") == "2001"
            && field_of(d, "dest") == "3003"
            && field_of(d, "group") == "false"
            && field_of(d, "e2e") == "true"
            && field_of(d, "traffic_bursts") == "20"),
        "{s:#?}"
    );
    // one decode per set-up
    assert_eq!(
        d.iter()
            .filter(|d| field_of(d, "type") == "DM-SETUP" && field_of(d, "src") == "1715004")
            .count(),
        1,
        "{s:#?}"
    );
}

fn secs() -> f64 {
    scene_iq(&demo_calls(), 5).len() as f64 / RATE
}

#[test]
fn generator_through_receiver() {
    let t = secs();
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (10.0, 600.0, 0.0), (14.0, -900.0, 20.0)] {
        let mut g = DmoGen::new(ID, snr, cfo, ppm);
        let mut r = rx::DmoRx::new();
        let d = run(&mut g, &mut r, RATE, t, 4096);
        check(&d);
    }
}

#[test]
fn block_sizes_agree() {
    let t = secs();
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = DmoGen::new(ID, 18.0, 300.0, 0.0);
        let mut r = rx::DmoRx::new();
        res.push(
            run(&mut g, &mut r, RATE, t, b)
                .into_iter()
                .map(|d| d.summary)
                .collect::<Vec<_>>(),
        );
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::DmoRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(9);
    let v: Vec<Complex32> = (0..72_000 * 3)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(1e30, -1e30); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    let _ = r.status();
}
