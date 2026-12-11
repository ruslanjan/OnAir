// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BLE tracker detector: item trackers (Apple Find My accessories such as AirTag, Tile, Chipolo, Samsung SmartTag, Google Find My
//! Device tags) recognised from their advertisements, how long and how close each stays, and an alert for one that follows the
//! receiver. No DSP of its own: the Bluetooth LE demodulator runs on the samples. Port of core/src/bletrk.
//!
//! Privacy: identifiers are kept in memory for a short window only, never saved, and shown as the last two address bytes. Only the
//! public structure of an advertisement is read (company, service UUID, type and status bytes); key bytes are neither read nor kept.

pub mod book;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;

use crate::ble::proto::*;
use crate::ble::signal::{GenConfig, GenPacket, GfskGen};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const ID: ModeId = ModeId("ble_tracker_detector");

/// The advertisers of the test signal (an Apple Find My network frame, Tile, Chipolo, Samsung SmartTag, a Google Find My Device tag
/// at different levels, and a phone that is not a tracker); `only1`: just the Find My frame. channel 0: round 37, 38, 39.
pub fn test_schedule(only1: bool, channel: i32) -> Vec<GenPacket> {
    let mut v = Vec::new();
    let mut rot = 0;
    let mut add = |pdu: Vec<u8>, gap: f64, amp: f64, cfo: f64| {
        let ch = if channel != 0 { channel } else { 37 + rot % 3 };
        rot += 1;
        let mut p = GenPacket::adv(&pdu, ch, gap, cfo);
        p.amp_scale = amp;
        v.push(p);
    };
    let airtag = [0x5A, 0x31, 0xC4, 0x77, 0x2E, 0xE9];
    let tile = [0x21, 0x43, 0x65, 0x87, 0xA9, 0xCB];
    let chipolo = [0x11, 0x22, 0x33, 0x44, 0x55, 0xF6];
    let tag = [0x66, 0x55, 0x44, 0x33, 0x22, 0xD1];
    let goog = [0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0xCF];
    let phone = [0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC];
    let mut fm = vec![0x12, 0x19, 0x10];
    fm.extend((0..22).map(|i| (0x40 + 7 * i) as u8));
    fm.extend_from_slice(&[0x01, 0x00]);
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(&airtag, &AdBuilder::new().mfr(0x004C, &fm).b),
            false,
        ),
        0.004,
        1.0,
        5e3,
    );
    if only1 {
        return v;
    }
    add(
        make_pdu(
            ADV_IND,
            true,
            &adv_payload(
                &tile,
                &AdBuilder::new()
                    .flags(0x06)
                    .uuid16(&[0xFEED])
                    .service_data16(0xFEED, &[0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77])
                    .b,
            ),
            false,
        ),
        0.006,
        0.6,
        -10e3,
    );
    add(
        make_pdu(
            ADV_IND,
            true,
            &adv_payload(&chipolo, &AdBuilder::new().flags(0x06).uuid16(&[0xFE33]).b),
            false,
        ),
        0.007,
        0.35,
        15e3,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(
                &tag,
                &AdBuilder::new()
                    .flags(0x06)
                    .service_data16(0xFD5A, &[0x01, 0x40, 0x8A, 0x13, 0x77, 0x02, 0x55, 0x61])
                    .b,
            ),
            false,
        ),
        0.006,
        0.8,
        -5e3,
    );
    add(
        make_pdu(
            ADV_NONCONN_IND,
            true,
            &adv_payload(
                &goog,
                &AdBuilder::new()
                    .service_data16(
                        0xFEAA,
                        &[0x41, 0xC2, 0x31, 0x77, 0x08, 0x19, 0xAB, 0x4E, 0x02],
                    )
                    .b,
            ),
            false,
        ),
        0.008,
        0.5,
        8e3,
    );
    add(
        make_pdu(
            ADV_IND,
            true,
            &adv_payload(
                &phone,
                &AdBuilder::new()
                    .flags(0x1A)
                    .mfr(0x004C, &[0x10, 0x05, 0x01, 0x18, 0x44, 0x22, 0x11])
                    .b,
            ),
            false,
        ),
        0.004,
        0.9,
        0.0,
    );
    v
}

/// The test signal of the tracker detector.
pub struct TrackerGen(pub GfskGen);

impl Default for TrackerGen {
    fn default() -> Self {
        TrackerGen(GfskGen::new(GenConfig {
            rate: crate::ble::RATE,
            pkts: test_schedule(false, 0),
            ..GenConfig::default()
        }))
    }
}

impl Generator for TrackerGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
