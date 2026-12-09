// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Inmarsat-C TDM packets (port of inmc_pkt.cpp and inmc_egc.cpp): a decoded 640-byte frame -> bulletin board, signalling
// channel and EGC (SafetyNET / FleetNET) messages assembled across packets and frames, with the NAVAREA / METAREA, subject and
// warning number read from the text; and the builders of the test signal. The EGC address bytes are shown as hex, not decoded
// (their layout is not in a public specification).

use super::*;

#[test]
fn ita2_round_trip() {
    let t = "NAVAREA IX 123/26 WRECK IN 25-10.5N 056-30.2E, BUOY: OK?";
    assert_eq!(ita2_to_text(&text_to_ita2(t)), t);
}

#[test]
fn classify() {
    let i = classify_egc(0x31, 1, "NAVAREA IX 123/26\nGULF OF OMAN. GALE WARNING");
    assert_eq!(i.area, "NAVAREA IX");
    assert_eq!(i.ident, "123/26");
    assert_eq!(i.subject, "Weather warning");
    assert_eq!(
        classify_egc(0x31, 1, "METAREA 9 FORECAST").area,
        "METAREA 9"
    );
}

#[test]
fn frame_with_two_part_message() {
    let mut f = vec![0u8; FRAME_BYTES];
    let mut pos = 0;
    for p in [
        build_bulletin_board(&BulletinBoard {
            frame_no: 77,
            ..Default::default()
        }),
        build_egc(&EgcPacket {
            desc: 0xb1,
            service: 0x31,
            continuation: true,
            priority: 1,
            repetition: 0,
            msg_id: 42,
            packet_no: 1,
            presentation: 0,
            address: vec![0xc4, 9, 0, 0],
            payload: b"NAVAREA IX 12/26 ".to_vec(),
        }),
        build_egc(&EgcPacket {
            desc: 0xb1,
            service: 0x31,
            continuation: false,
            priority: 1,
            repetition: 0,
            msg_id: 42,
            packet_no: 2,
            presentation: 0,
            address: vec![0xc4, 9, 0, 0],
            payload: b"MINE SWEEPING".to_vec(),
        }),
    ] {
        f[pos..pos + p.len()].copy_from_slice(&p);
        pos += p.len();
    }
    let mut ps = FrameParser::default();
    let (bb, done) = ps.parse_frame(&f);
    assert!(bb);
    assert_eq!(ps.ncs.frame_no, 77);
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].text, "NAVAREA IX 12/26 MINE SWEEPING");
    assert_eq!(done[0].info.area, "NAVAREA IX");
    // the same broadcast again: no second decode, the message counts as seen twice
    let (_, again) = ps.parse_frame(&f);
    assert!(again.is_empty());
    assert_eq!(ps.messages()[0].seen, 2);
    f[20] ^= 1;
    let (_, bad) = ps.parse_frame(&f);
    assert!(bad.is_empty());
    assert!(ps.packets_bad > 0);
}

#[test]
fn multiframe_packet() {
    let inner = build_egc(&EgcPacket {
        desc: 0xb1,
        service: 0x31,
        continuation: false,
        priority: 1,
        repetition: 0,
        msg_id: 7,
        packet_no: 1,
        presentation: 0,
        address: vec![0xc4, 9, 0, 0],
        payload: b"NAVAREA IX 99/26 SPLIT ACROSS TWO FRAMES".to_vec(),
    });
    let wrap = |d: u8, body: &[u8]| {
        let mut p = vec![d, (body.len() + 2) as u8];
        p.extend_from_slice(body);
        p.extend_from_slice(&[0, 0]);
        crate::inmc::code::packet_check_set(&mut p);
        p
    };
    let (a, b) = inner.split_at(20);
    let mut ps = FrameParser::default();
    let mut done = Vec::new();
    for pk in [wrap(0xbd, a), wrap(0xbe, b)] {
        let mut f = vec![0u8; FRAME_BYTES];
        f[..pk.len()].copy_from_slice(&pk);
        done.extend(ps.parse_frame(&f).1);
    }
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].text, "NAVAREA IX 99/26 SPLIT ACROSS TWO FRAMES");
}
