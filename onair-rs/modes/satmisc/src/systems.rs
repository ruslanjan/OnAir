// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The satellite systems handled by detection only (port of `core/src/satmisc/satdetect_systems.cpp`). Every frequency
//! comes from a public source named in `docs/SAT-MISC-3.8.md` of the C++ app; a system's note says what is not known.

/// How a system is detected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    /// Narrow carriers followed over time (Doppler curves).
    Carrier,
    /// Energy in fixed-width channels (bursts, activity).
    Channel,
    /// A periodic gap in the power envelope (Starlink).
    FrameGap,
    /// A sequence repeated every frame (OneWeb).
    RepeatSeq,
}

/// One listed channel of a system.
#[derive(Clone, Copy, Debug)]
pub struct ChannelDef {
    pub mhz: f64,
    pub name: &'static str,
}

const fn ch(mhz: f64, name: &'static str) -> ChannelDef {
    ChannelDef { mhz, name }
}

/// One system.
#[derive(Clone, Copy, Debug)]
pub struct SatSystem {
    pub id: &'static str,
    pub name: &'static str,
    pub def_mhz: f64,
    pub min_mhz: f64,
    pub max_mhz: f64,
    /// The receiver's input rate.
    pub rate: f64,
    pub method: Method,
    /// Wanted FFT resolution, Hz (carrier and channel methods).
    pub bin_hz: f64,
    pub threshold_db: f64,
    /// Frame rate, Hz (frame methods).
    pub frame_hz: f64,
    /// Channel width, Hz (channel method).
    pub channel_hz: f64,
    pub channels: &'static [ChannelDef],
    pub note: &'static str,
    /// Carriers are matched against orbital elements when they are loaded.
    pub tle_match: bool,
}

pub const ZOMBIE: SatSystem = SatSystem {
    id: "zombie_satellites",
    name: "Zombie satellites",
    def_mhz: 145.970,
    min_mhz: 100.0,
    max_mhz: 3000.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 8.0,
    threshold_db: 12.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[
        ch(145.970, "AO-7 VHF beacon"),
        ch(435.106, "AO-7 UHF beacon"),
        ch(136.650, "Transit 5B-5"),
        ch(237.000, "LES-1"),
        ch(236.750, "LES-5"),
        ch(2272.500, "IMAGE"),
    ],
    note: "Defunct satellites reported still transmitting. A carrier is matched by frequency and, with elements loaded, by its Doppler curve.",
    tle_match: true,
};

pub const WHATSAT: SatSystem = SatSystem {
    id: "what_satellite_is_this",
    name: "What satellite is this?",
    def_mhz: 437.500,
    min_mhz: 30.0,
    max_mhz: 6000.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 8.0,
    threshold_db: 12.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[],
    note: "Follows every carrier in the capture and names the satellite whose predicted Doppler curve fits (needs elements and your location).",
    tle_match: true,
};

pub const UHFSATCOM: SatSystem = SatSystem {
    id: "uhf_satcom_skimmer",
    name: "UHF SATCOM skimmer",
    def_mhz: 255.000,
    min_mhz: 225.0,
    max_mhz: 400.0,
    rate: 2.4e6,
    method: Method::Channel,
    bin_hz: 1000.0,
    threshold_db: 8.0,
    frame_hz: 0.0,
    channel_hz: 5000.0,
    channels: &[ch(250.650, "UFO voice"), ch(252.150, "FLTSATCOM")],
    note: "Skims the 240 - 270 MHz military satellite downlinks for active channels (5 and 25 kHz). Energy and width only: no decoding.",
    tle_match: false,
};

pub const GMR1: SatSystem = SatSystem {
    id: "thuraya_gmr_1_channels",
    name: "Thuraya GMR-1 channels",
    def_mhz: 1535.000,
    min_mhz: 1525.0,
    max_mhz: 1559.0,
    rate: 2.4e6,
    method: Method::Channel,
    bin_hz: 2000.0,
    threshold_db: 8.0,
    frame_hz: 0.0,
    channel_hz: 31250.0,
    channels: &[],
    note: "Thuraya's GMR-1 downlink, 1525 - 1559 MHz. The standard is public (ETSI TS 101 376) but no decoder is implemented: active 31.25 kHz channels only.",
    tle_match: false,
};

pub const STARLINK: SatSystem = SatSystem {
    id: "starlink_detector",
    name: "Starlink detector",
    def_mhz: 11325.000,
    min_mhz: 10700.0,
    max_mhz: 12700.0,
    rate: 2.4e6,
    method: Method::FrameGap,
    bin_hz: 0.0,
    threshold_db: 8.0,
    frame_hz: 750.0,
    channel_hz: 0.0,
    channels: &[],
    note: "Starlink's Ku downlink has no public specification. The 750 Hz frame rate is from published reverse engineering (Humphreys et al.). Detects the frame gap only; needs an LNB and a dish.",
    tle_match: false,
};

pub const ONEWEB: SatSystem = SatSystem {
    id: "oneweb_detector",
    name: "OneWeb detector",
    def_mhz: 11075.000,
    min_mhz: 10700.0,
    max_mhz: 12700.0,
    rate: 2.4e6,
    method: Method::RepeatSeq,
    bin_hz: 0.0,
    threshold_db: 8.0,
    frame_hz: 1000.0,
    channel_hz: 0.0,
    channels: &[],
    note: "OneWeb has no public specification. The 1 ms repeating sequence is from published reverse engineering (Komodromos and Humphreys). Detects that repetition only; needs an LNB and a dish.",
    tle_match: false,
};

pub const TDRS: SatSystem = SatSystem {
    id: "tdrs_carriers",
    name: "TDRS carriers",
    def_mhz: 2106.400,
    min_mhz: 2025.0,
    max_mhz: 2300.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 30.0,
    threshold_db: 10.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[ch(2106.400, "TDRS MA forward")],
    note: "NASA TDRS forward links. The band is public (NTIA); the data is spread and not decoded. Reception from the ground has not been verified.",
    tle_match: false,
};

pub const CSS: SatSystem = SatSystem {
    id: "tiangong_shenzhou_carriers",
    name: "Tiangong / Shenzhou carriers",
    def_mhz: 2224.075,
    min_mhz: 130.0,
    max_mhz: 2300.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 10.0,
    threshold_db: 10.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[
        ch(2224.075, "Tiangong / Shenzhou TT&C"),
        ch(2224.065, "Shenzhou beacon"),
        ch(2232.220, "Tiangong telemetry"),
        ch(2250.720, "Tiangong telemetry"),
        ch(145.985, "Tiangong amateur"),
        ch(436.510, "Tiangong amateur"),
    ],
    note: "Chinese crewed spacecraft. Carrier frequencies as reported by SatNOGS and Orbital Focus; the telemetry format is not public, so carriers only.",
    tle_match: true,
};

pub const TSIKADA: SatSystem = SatSystem {
    id: "tsikada_parus",
    name: "Tsikada / Parus",
    def_mhz: 150.000,
    min_mhz: 140.0,
    max_mhz: 410.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 8.0,
    threshold_db: 10.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[
        ch(150.000, "Tsikada / Parus 150 MHz"),
        ch(400.000, "Tsikada / Parus 400 MHz"),
    ],
    note: "Russian Transit-type navigation satellites, nominally 150 and 400 MHz. The data format is not public; carriers and Doppler only.",
    tle_match: true,
};

pub const GONETS: SatSystem = SatSystem {
    id: "gonets",
    name: "Gonets",
    def_mhz: 388.500,
    min_mhz: 380.0,
    max_mhz: 395.0,
    rate: 2.4e6,
    method: Method::Channel,
    bin_hz: 500.0,
    threshold_db: 8.0,
    frame_hz: 0.0,
    channel_hz: 25000.0,
    channels: &[],
    note: "Russian store-and-forward messaging, 387 - 390 MHz downlink. No public protocol description was found: bursts and channels only.",
    tle_match: false,
};

pub const TIANTONG: SatSystem = SatSystem {
    id: "tiantong_signalling",
    name: "Tiantong signalling",
    def_mhz: 2185.000,
    min_mhz: 2170.0,
    max_mhz: 2200.0,
    rate: 2.4e6,
    method: Method::Channel,
    bin_hz: 2000.0,
    threshold_db: 8.0,
    frame_hz: 0.0,
    channel_hz: 25000.0,
    channels: &[],
    note: "Chinese S-band mobile satellite. No public air interface and the band is the ITU allocation, not a confirmed plan: channel energy only.",
    tle_match: false,
};

pub const ISS: SatSystem = SatSystem {
    id: "space_station",
    name: "Space station",
    def_mhz: 145.800,
    min_mhz: 130.0,
    max_mhz: 3000.0,
    rate: 250e3,
    method: Method::Carrier,
    bin_hz: 10.0,
    threshold_db: 10.0,
    frame_hz: 0.0,
    channel_hz: 0.0,
    channels: &[
        ch(145.800, "FM voice / SSTV"),
        ch(145.825, "APRS packet"),
        ch(437.800, "Voice repeater"),
        ch(437.550, "UHF simplex"),
    ],
    note: "Every ISS downlink: FM voice and SSTV on 145.800, APRS on 145.825, the repeater on 437.800. Shows which is on; only one is usually active at a time.",
    tle_match: true,
};
