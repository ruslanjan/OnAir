// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Auracast (Bluetooth LE Audio broadcast) monitor: the broadcasts around, from their announcements (name, Broadcast ID, public
//! announcement features, program and language) and their periodic advertising (BASE: codec, BIS count; BIGInfo), over the BLE channels
//! a 16 Msps capture holds. Port of core/src/auracast (proto, the receiver's channelizer and announcement path, and the test signal).
//! Receive only; no audio stream is followed and nothing encrypted is decrypted.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;

use crate::ble::proto::{ADV_ACCESS, ADV_CRC_INIT, channel_mhz, packet_bits_aa};
pub use crate::ble::signal::{GenConfig as GfskConfig, GenPacket, GfskGen};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use proto::*;

pub const ID: ModeId = ModeId("auracast");
pub const RATE: f64 = 16e6;
pub const CENTER: f64 = 2440e6;

/// The BASE of the test broadcast.
pub fn default_base() -> Base {
    Base {
        presentation_delay_us: 40000,
        subgroups: vec![BaseSubgroup {
            num_bis: 2,
            coding_format: 0x06,
            sampling_hz: 48000,
            frame_ms: 10.,
            octets: 100,
            frames_per_sdu: 1,
            program_info: "Gate 12 announcements".into(),
            language: "eng".into(),
            streaming_contexts: 0x0004,
            bis_index: vec![1, 2],
            bis_chan_alloc: vec![1, 2],
            ..Default::default()
        }],
    }
}

/// One broadcaster: the announcement (AUX_ADV_IND) on `adv_channel` and, 6 ms later, its periodic advertising (AUX_SYNC_IND) on
/// `sync_channel`, every `interval_sec`.
#[derive(Clone, Debug)]
pub struct Broadcaster {
    pub adv_a: [u8; 6],
    pub sid: i32,
    pub did: i32,
    pub broadcast_id: u32,
    pub public: bool,
    pub features: u8,
    pub name: String,
    pub base: Base,
    pub big_info: Vec<u8>,
    pub sync_aa: u32,
    pub sync_crc_init: u32,
    pub adv_channel: i32,
    pub sync_channel: i32,
    pub interval_sec: f64,
}

impl Default for Broadcaster {
    fn default() -> Self {
        Broadcaster {
            adv_a: [0x11, 0x22, 0x33, 0x44, 0x55, 0xC6],
            sid: 3,
            did: 0x123,
            broadcast_id: 0x0A1B2C,
            public: true,
            features: 0x06,
            name: "RustyAirSDR Auracast".into(),
            base: default_base(),
            big_info: (0..BIGINFO_PLAIN).map(|i| (i * 7 + 3) as u8).collect(),
            sync_aa: 0x5065_5F2A,
            sync_crc_init: 0x12_34AB,
            adv_channel: 16,
            sync_channel: 18,
            interval_sec: 0.02,
        }
    }
}

impl Broadcaster {
    pub fn sync_info(&self) -> SyncInfo {
        SyncInfo {
            offset_units: 100,
            us300: true,
            interval_units: (self.interval_sec / 1.25e-3).round() as i32,
            ch_map: [0xFF, 0xFF, 0xFF, 0xFF, 0x1F],
            sca: 2,
            aa: self.sync_aa,
            crc_init: self.sync_crc_init,
            event_counter: 7,
        }
    }
    pub fn aux_adv(&self) -> Vec<u8> {
        build_ext(&ExtPdu {
            adv_mode: 0,
            adv_a: Some(self.adv_a),
            sid: self.sid,
            did: self.did,
            sync: Some(self.sync_info()),
            tx_power: 0,
            data: ad_announcement(self.broadcast_id, self.public, self.features, &self.name),
            ..Default::default()
        })
    }
    pub fn aux_sync(&self) -> Vec<u8> {
        build_ext(&ExtPdu {
            adv_mode: 0,
            tx_power: 0,
            acad: ad_struct(AD_BIGINFO, &self.big_info),
            data: ad_base(&self.base),
            ..Default::default()
        })
    }
    /// The two packets of one interval, for a capture centred on `center`.
    pub fn packets(&self, center: f64, cfo_hz: f64) -> Vec<GenPacket> {
        let a = packet_bits_aa(&self.aux_adv(), self.adv_channel, ADV_ACCESS, ADV_CRC_INIT);
        let s = packet_bits_aa(
            &self.aux_sync(),
            self.sync_channel,
            self.sync_aa,
            self.sync_crc_init,
        );
        let dur = |b: &Vec<u8>| (b.len() as f64 + 6.) / 1e6;
        let ga = 0.006 - dur(&a);
        let gs = self.interval_sec - 0.006 - dur(&s);
        vec![
            GenPacket {
                gap_sec: ga,
                amp_scale: 1.,
                cfo_hz,
                off_hz: channel_mhz(self.adv_channel) * 1e6 - center,
                bits: a,
            },
            GenPacket {
                gap_sec: gs,
                amp_scale: 1.,
                cfo_hz,
                off_hz: channel_mhz(self.sync_channel) * 1e6 - center,
                bits: s,
            },
        ]
    }
}

/// A GFSK capture of the broadcasters' packets (one after the other) over noise; `snr_db` is C/N in 1 MHz.
pub fn capture(
    bs: &[Broadcaster],
    rate: f64,
    center: f64,
    snr_db: f64,
    cfo_hz: f64,
    clock_ppm: f64,
    seed: u32,
) -> GfskGen {
    let pkts = bs.iter().flat_map(|b| b.packets(center, 0.)).collect();
    GfskGen::new(GfskConfig {
        rate,
        snr_db,
        cfo_hz,
        clock_ppm,
        amp: 0.3,
        lead_sec: 0.002,
        looped: true,
        seed,
        pkts,
    })
}

/// The built-in test signal: one public broadcast, 20 ms interval, on channels 16 (2438 MHz) and 18 (2442 MHz) at 25 dB.
pub struct AuracastGen(GfskGen);

impl Default for AuracastGen {
    fn default() -> Self {
        AuracastGen(capture(
            &[Broadcaster::default()],
            RATE,
            CENTER,
            25.,
            0.,
            0.,
            1,
        ))
    }
}

impl Generator for AuracastGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
