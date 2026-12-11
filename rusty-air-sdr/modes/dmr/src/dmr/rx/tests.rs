// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Data bursts as a Capacity Plus network with restricted access sends them (as seen off the air): CSBKs of
//! the manufacturer, and blocks whose CRC is not the standard's.

use super::*;
use rusty_air_sdr_dmr::burst::make_data_burst;
use rusty_air_sdr_dmr::lc::{Csbk, crc_block_info, csbk_info};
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
