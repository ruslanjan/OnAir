// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Data bursts as a Capacity Plus network with restricted access sends them (as seen off the air): CSBKs of
//! the manufacturer, and blocks whose CRC is not the standard's.

use super::*;
use rusty_air_sdr_dmr::burst::make_data_burst;
use rusty_air_sdr_dmr::lc::{Csbk, crc_block_info, csbk_info, lc_burst_info};
use rusty_air_sdr_dmr::product::bptc196_encode;

fn burst(dt: i32, info: &[u8; 96]) -> [u8; 264] {
    let mut b = [0u8; 264];
    make_data_burst(1, dt, &bptc196_encode(info), 1, &mut b);
    b
}

fn csbk(fid: i32, opcode: i32, data: [u8; 8]) -> [u8; 264] {
    let c = Csbk {
        opcode,
        fid,
        data,
        ..Csbk::default()
    };
    let mut info = [0u8; 96];
    csbk_info(&c, &mut info);
    burst(DT_CSBK, &info)
}

/// A data burst into the receiver, with the soft bits of its bits.
fn data(rx: &mut DmrReceiver, slot: usize, cc: i32, dt: i32, z: &[f32; 144], bits: &[u8; 264]) {
    let soft: [f32; 264] = std::array::from_fn(|i| 1.0 - 2.0 * f32::from(bits[i]));
    rx.data_burst(slot, cc, dt, z, bits, &soft);
}

fn has_field(d: &Decode, key: &str) -> bool {
    d.fields.iter().any(|f| f.0 == key)
}

/// The octets of a manufacturer's CSBK are not two addresses: the decode has no `source` and no `destination` (the
/// Calls tab makes a call of a decode that has one), and the channel status says the rest channel.
#[test]
fn manufacturer_csbk_has_no_addresses() {
    let mut rx = DmrReceiver::new();
    let z = [0f32; 144];
    data(
        &mut rx,
        1,
        1,
        DT_CSBK,
        &z,
        &csbk(0x10, 0x3E, [0xE2, 0, 0, 0x80, 0x80, 0x12, 0x34, 0]),
    );
    data(
        &mut rx,
        0,
        1,
        DT_CSBK,
        &z,
        &csbk(0x10, 0x29, [1, 2, 3, 4, 5, 6, 7, 8]),
    );
    data(
        &mut rx,
        0,
        1,
        DT_CSBK,
        &z,
        &csbk(0, 0x04, [0, 0, 0, 0, 9, 0, 0, 7]),
    );
    assert_eq!(rx.out.len(), 3);
    assert_eq!(
        rx.out[0].summary,
        "Slot 2: CSBK Capacity Plus: channel status, rest channel 2"
    );
    assert!(has_field(&rx.out[0], "rest_channel"));
    assert_eq!(rx.out[1].summary, "Slot 1: CSBK Capacity Plus");
    for d in &rx.out[..2] {
        assert!(
            !has_field(d, "source") && !has_field(d, "destination"),
            "{}",
            d.summary
        );
        assert!(has_field(d, "data"));
    }
    // a CSBK of the standard keeps its addresses
    assert!(
        rx.out[2].summary.ends_with("7 -> 9"),
        "{}",
        rx.out[2].summary
    );
    assert!(has_field(&rx.out[2], "source") && has_field(&rx.out[2], "destination"));
}

/// The same status again within 3 s is not repeated; a status with another rest channel is a new decode.
#[test]
fn channel_status_repeats_once_per_change() {
    let mut rx = DmrReceiver::new();
    let z = [0f32; 144];
    for d0 in [0xC1, 0xC1, 0xC2, 0xC2] {
        data(
            &mut rx,
            0,
            1,
            DT_CSBK,
            &z,
            &csbk(0x10, 0x3E, [d0, 0, 0, 0, 0, 0, 0, 0]),
        );
    }
    assert_eq!(rx.out.len(), 2);
}

/// A block with no bit error and a CRC that is not the standard's is counted apart: it is not a failed burst, and
/// nothing is read from it. With a repaired bit it is a failed burst as before.
#[test]
fn another_checksum_is_no_reception_error() {
    let mut rx = DmrReceiver::new();
    let z = [0f32; 144];
    let d10 = [0xBD, 0x10, 0x80, 2, 0, 0x12, 0x34, 2, 0x56, 0x78];
    let mut info = [0u8; 96];
    crc_block_info(&d10, 0x1234, &mut info);
    let clean = burst(DT_CSBK, &info);
    data(&mut rx, 0, 1, DT_CSBK, &z, &clean);
    data(
        &mut rx,
        0,
        1,
        DT_DATA_HEADER,
        &z,
        &burst(DT_DATA_HEADER, &info),
    );
    assert_eq!((rx.bursts_marked, rx.bursts_bad, rx.out.len()), (2, 0, 0));
    assert!(
        rx.quality_table()
            .rows
            .iter()
            .any(|r| r[0] == "other checksum")
    );
    let mut hit = clean;
    hit[20] ^= 1;
    data(&mut rx, 0, 1, DT_CSBK, &z, &hit);
    assert_eq!((rx.bursts_marked, rx.bursts_bad), (2, 1));
    // an empty block (no signal) is a failed burst
    data(&mut rx, 0, 1, DT_CSBK, &z, &burst(DT_CSBK, &[0u8; 96]));
    assert_eq!((rx.bursts_marked, rx.bursts_bad), (2, 2));
}

/// A header or terminator with the parity changed in all three octets, as a network with restricted access sends it.
fn marked_lc(dt: i32, lc: &[u8; 9]) -> [u8; 264] {
    let mut info = [0u8; 96];
    lc_burst_info(lc, dt == DT_TLC, &mut info);
    for i in [72, 75, 81, 86, 90, 95] {
        info[i] ^= 1;
    }
    burst(dt, &info)
}

/// The voice header of Capacity Plus (16-bit addresses, the rest channel between them) under a parity that is not
/// the standard's: the first one is only counted, the second starts the call; the terminator ends it. None is a
/// failed burst. With a repaired bit nothing is read.
#[test]
fn capacity_plus_call_with_another_parity() {
    let mut rx = DmrReceiver::new();
    let z = [0f32; 144];
    let header = marked_lc(DT_VLC, &[0x04, 0x10, 0x40, 0, 0x01, 0x02, 0x07, 0x03, 0x04]);
    data(&mut rx, 0, 1, DT_VLC, &z, &header);
    assert_eq!((rx.bursts_marked, rx.bursts_bad, rx.out.len()), (1, 0, 0));
    data(&mut rx, 0, 1, DT_VLC, &z, &header);
    assert_eq!((rx.bursts_marked, rx.bursts_bad, rx.out.len()), (2, 0, 1));
    let d = &rx.out[0];
    assert_eq!(d.summary, "Slot 1: group call 772 -> TG 258, encrypted");
    let term = marked_lc(DT_TLC, &[0x00, 0x10, 0x40, 0, 0x01, 0x02, 0, 0x03, 0x04]);
    data(&mut rx, 0, 1, DT_TLC, &z, &term);
    assert!(rx.slots[0].call.is_some());
    data(&mut rx, 0, 1, DT_TLC, &z, &term);
    assert!(rx.slots[0].call.is_none());
    assert_eq!((rx.bursts_marked, rx.bursts_bad), (4, 0));
    // a bit error: the block is not as it was sent, nothing is read from it
    let mut rx = DmrReceiver::new();
    let mut hit = header;
    hit[20] ^= 1;
    data(&mut rx, 0, 1, DT_VLC, &z, &hit);
    data(&mut rx, 0, 1, DT_VLC, &z, &hit);
    assert_eq!((rx.bursts_marked, rx.bursts_bad, rx.out.len()), (0, 2, 0));
}

/// The embedded LC of Capacity Plus (opcode 0x20) is a group call; opcode 4 of the manufacturer is the call of
/// the header and not the talker alias header of the standard.
#[test]
fn capacity_plus_lc_layouts() {
    let e = vendor::call_lc(&parse_full_lc(&[
        0x20, 0x10, 0x60, 0, 0x01, 0x02, 0, 0x03, 0x04,
    ]))
    .unwrap();
    assert_eq!(
        (e.flco, e.dst, e.src, e.svc),
        (FLCO_GROUP_VOICE, 258, 772, 0x60)
    );
    let h = vendor::call_lc(&parse_full_lc(&[
        0x04, 0x10, 0x60, 0, 0x01, 0x02, 9, 0x03, 0x04,
    ]))
    .unwrap();
    assert_eq!((h.flco, h.dst, h.src), (FLCO_GROUP_VOICE, 258, 772));
    assert!(vendor::call_lc(&parse_full_lc(&[0x04, 0, 0, 0, 0, 0, 0, 0, 0])).is_none());
    let mut seen = VecDeque::new();
    assert!(!vendor::again(&mut seen, [1; 9]));
    assert!(vendor::again(&mut seen, [1; 9]));
    assert!(!vendor::again(&mut seen, [0; 9]) && !vendor::again(&mut seen, [0; 9]));
}

/// An aloha's octets are the system code and a mask, not two addresses (they made a call "0 -> 12845057" in the
/// Calls tab); a voice grant says its channel and slot and that it is a grant.
#[test]
fn aloha_has_no_addresses_and_a_grant_names_its_channel() {
    let mut rx = DmrReceiver::new();
    let z = [0f32; 144];
    data(
        &mut rx,
        0,
        1,
        DT_CSBK,
        &z,
        &csbk(0, 0x19, [0, 0, 0xC4, 0, 1, 0, 0, 0]),
    );
    data(
        &mut rx,
        0,
        1,
        DT_CSBK,
        &z,
        &csbk(0, 0x31, [0x12, 0x3C, 0, 0, 100, 0, 0, 200]),
    );
    assert_eq!(rx.out.len(), 2);
    let aloha = &rx.out[0];
    assert!(
        !has_field(aloha, "source") && !has_field(aloha, "destination"),
        "{}",
        aloha.summary
    );
    assert!(
        aloha
            .fields
            .iter()
            .any(|f| f.0 == "kind" && f.1 == "control")
    );
    let g = &rx.out[1];
    let f = |k: &str| g.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str());
    assert_eq!(
        g.summary,
        "Slot 1: CSBK talkgroup voice channel grant 200 -> TG 100 on channel 291 slot 2"
    );
    assert_eq!(
        (f("type"), f("channel"), f("channel_slot"), f("kind")),
        (Some("grant"), Some("291"), Some("2"), Some("group"))
    );
    assert_eq!(
        (f("source"), f("destination"), f("slot")),
        (Some("200"), Some("100"), Some("1"))
    );
}
