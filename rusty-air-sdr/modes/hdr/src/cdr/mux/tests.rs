// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables_and_frames_round_trip() {
    let smct = Smct {
        seg_count: 1,
        frames: vec![SmctEntry {
            smf_id: 1,
            hier: false,
            high: false,
            tx_mode: 0xF,
            services: vec![0x1001, 0x1002],
        }],
        ..Default::default()
    };
    let nit = Nit {
        seg_count: 1,
        country: "CHN".into(),
        network_id: 0x100,
        freqs: vec![10_610_000],
        name: b"RustyAirSDR CDR".to_vec(),
        ..Default::default()
    };
    let cf = control_frame_bytes(&[smct_bytes(&smct), nit_bytes(&nit)]);
    let p = parse_control_frame(&cf).expect("control frame");
    assert_eq!(p.smct, Some(smct));
    assert_eq!(p.nit, Some(nit));
    let sf = MuxSubFrame {
        has_audio: true,
        has_data: true,
        has_ext: true,
        streams: vec![AudioStreamDesc {
            rate100: 640,
            sample_rate_code: 7,
            channels_code: 2,
            ..Default::default()
        }],
        audio: vec![AudioUnit {
            stream: 0,
            rel_time: 5,
            data: vec![1, 2, 3],
        }],
        data: vec![DataUnit {
            utype: 160,
            data: b"hello".to_vec(),
        }],
        ..Default::default()
    };
    let b = sub_frame_bytes(&sf);
    let f = service_frame_bytes(
        &ServiceFrameHeader {
            version: 1,
            smf_id: 1,
            ..Default::default()
        },
        &[b],
        500,
    );
    let p = parse_service_frame(&f).expect("service frame");
    assert!(p.subs[0].header_ok && p.subs[0].audio_ok && p.subs[0].data_ok);
    assert_eq!(p.subs[0].sf, sf);
}
