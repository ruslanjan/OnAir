// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: HFDL (HF data link), UAT (978 MHz) and the aviation, rail and road modes of the C++ `core/src/avroad`:
//! FANET, OGN tracker, GBAS VDB, LDACS and AeroMACS (structure), end of train (AAR EOT / HOT), ERMES paging, DSRC road toll,
//! 802.11p V2X, C-V2X (structure), marine and weather radar detection.
//!
//! Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

// Ported index-heavy DSP code reads closest to its source with index loops.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

pub mod avroad;
pub mod hfdl;
pub mod uat;
pub mod util;

use avroad::AvRx;
use util::LoopGen;

pub const FANET: ModeId = ModeId("fanet");
pub const OGN: ModeId = ModeId("ogn_tracker");
pub const GBAS: ModeId = ModeId("gbas_vdb");
pub const LDACS: ModeId = ModeId("ldacs");
pub const AEROMACS: ModeId = ModeId("aeromacs");
pub const EOT: ModeId = ModeId("eot");
pub const DSRC: ModeId = ModeId("dsrc_toll");
pub const ITS: ModeId = ModeId("its_g5");
pub const CV2X: ModeId = ModeId("cv2x");
pub const ERMES: ModeId = ModeId("ermes");
pub const MRADAR: ModeId = ModeId("marine_radar");
pub const WRADAR: ModeId = ModeId("weather_radar");
pub const UAT: ModeId = ModeId("uat");
pub const HFDL: ModeId = ModeId("hfdl");

pub const FANET_RATE: f64 = 1e6;
pub const OGN_RATE: f64 = 1e6;
pub const DSRC_RATE: f64 = 4e6;
pub const ITS_RATE: f64 = 10e6;
pub const RADAR_RATE: f64 = 2e6;

fn rx_fanet() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        FANET,
        "FANET",
        FANET_RATE,
        Box::new(avroad::fanet::Fanet::new(FANET_RATE)),
    ))
}
fn gen_fanet() -> Box<dyn Generator> {
    use avroad::fanet::{fanet_iq, fanet_track};
    let pk = [fanet_track(1, 77, 47.3, 8.5, 900), {
        let mut p = vec![2, 1, 77, 0];
        p.extend(b"Pilot");
        p
    }];
    Box::new(LoopGen::new(
        FANET,
        fanet_iq(FANET_RATE, &pk, 250e3, 0.0, 0.0),
        0.01,
    ))
}
fn rx_ogn() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        OGN,
        "OGN trackers",
        OGN_RATE,
        Box::new(avroad::ogn::Ogn::new(OGN_RATE)),
    ))
}
fn gen_ogn() -> Box<dyn Generator> {
    use avroad::ogn::{ogn_packet, ogn_scene};
    let mut x = ogn_scene(
        OGN_RATE,
        -100e3,
        &[ogn_packet(0x111111, 1, 46.5, 7.9, 1800)],
        0.0,
        0.1,
    );
    let y = ogn_scene(
        OGN_RATE,
        100e3,
        &[ogn_packet(0x222222, 7, 46.6, 8.0, 2400)],
        0.0,
        0.05,
    );
    x.extend(y);
    Box::new(LoopGen::new(OGN, x, 0.01))
}
fn rx_gbas() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        GBAS,
        "GBAS VDB",
        avroad::gbas::RATE,
        Box::new(avroad::gbas::Gbas::new()),
    ))
}
fn gen_gbas() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        GBAS,
        avroad::gbas::gbas_scene(avroad::gbas::RATE, &[1, 3, 5], 4, 7),
        0.02,
    ))
}
fn ofdm_rx(id: ModeId, nu: avroad::detect::Numerology) -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        id,
        nu.name,
        nu.rate,
        Box::new(avroad::detect::OfdmDetect::new(nu)),
    ))
}
fn ofdm_gen(
    id: ModeId,
    nu: avroad::detect::Numerology,
    frame: f64,
    duty: f64,
) -> Box<dyn Generator> {
    let n = (nu.rate * if frame > 0.0 { frame * 20.0 } else { 0.1 }) as usize;
    Box::new(LoopGen::new(
        id,
        avroad::detect::ofdm_signal(&nu, n, frame, duty, 1000.0, 3),
        0.1,
    ))
}
fn rx_ldacs() -> Box<dyn Receiver> {
    ofdm_rx(LDACS, avroad::detect::LDACS)
}
fn gen_ldacs() -> Box<dyn Generator> {
    ofdm_gen(LDACS, avroad::detect::LDACS, 0.0, 1.0)
}
fn rx_aeromacs() -> Box<dyn Receiver> {
    ofdm_rx(AEROMACS, avroad::detect::AEROMACS)
}
fn gen_aeromacs() -> Box<dyn Generator> {
    ofdm_gen(AEROMACS, avroad::detect::AEROMACS, 5e-3, 0.6)
}
fn rx_cv2x() -> Box<dyn Receiver> {
    ofdm_rx(CV2X, avroad::detect::CV2X)
}
fn gen_cv2x() -> Box<dyn Generator> {
    ofdm_gen(CV2X, avroad::detect::CV2X, 0.0, 1.0)
}
fn rx_eot() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        EOT,
        "End of train",
        avroad::eot::RATE,
        Box::new(avroad::eot::Eot::new()),
    ))
}
fn gen_eot() -> Box<dyn Generator> {
    use avroad::eot::{EotFields, scene};
    let f = [
        EotFields::default(),
        EotFields {
            unit: 4242,
            psi: 0,
            motion: 0,
            ..EotFields::default()
        },
    ];
    Box::new(LoopGen::new(
        EOT,
        scene(avroad::eot::RATE, &f, 0.3, 0.0),
        0.01,
    ))
}
fn rx_dsrc() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        DSRC,
        "DSRC toll",
        DSRC_RATE,
        Box::new(avroad::dsrc::Dsrc::new(DSRC_RATE)),
    ))
}
fn gen_dsrc() -> Box<dyn Generator> {
    use avroad::dsrc::{dsrc_scene, dsrc_test_frames};
    Box::new(LoopGen::new(
        DSRC,
        dsrc_scene(DSRC_RATE, &dsrc_test_frames(), 0.0, 1.0),
        0.003,
    ))
}
fn rx_its() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        ITS,
        "802.11p V2X",
        ITS_RATE,
        Box::new(avroad::its::Its::new(ITS_RATE)),
    ))
}
fn gen_its() -> Box<dyn Generator> {
    use avroad::its::{its_scene, test_frames};
    Box::new(LoopGen::new(
        ITS,
        its_scene(ITS_RATE, &test_frames(), true),
        0.001,
    ))
}
fn rx_ermes() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        ERMES,
        "ERMES",
        avroad::ermes::RATE,
        Box::new(avroad::ermes::Ermes::new()),
    ))
}
fn gen_ermes() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        ERMES,
        avroad::ermes::test_scene(avroad::ermes::RATE, 0.0),
        0.003,
    ))
}
fn rx_mradar() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        MRADAR,
        "Marine radar",
        RADAR_RATE,
        Box::new(avroad::radar::Radar::new(false, RADAR_RATE)),
    ))
}
fn gen_mradar() -> Box<dyn Generator> {
    Box::new(avroad::radar::RadarGen::new(MRADAR, false, RADAR_RATE))
}
fn rx_wradar() -> Box<dyn Receiver> {
    Box::new(AvRx::new(
        WRADAR,
        "Weather radar",
        RADAR_RATE,
        Box::new(avroad::radar::Radar::new(true, RADAR_RATE)),
    ))
}
fn gen_wradar() -> Box<dyn Generator> {
    Box::new(avroad::radar::RadarGen::new(WRADAR, true, RADAR_RATE))
}

const fn info(
    id: ModeId,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    freq: f64,
    rate: f64,
    source: f64,
    bw: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id,
        name,
        group,
        blurb,
        default_frequency: freq,
        sample_rate: rate,
        source_rate: source,
        bandwidth: bw,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

const AIR: &str = "Aircraft Datalinks";
const NAV: &str = "Navaids & Radar";
const RADAR: &str = "Radar";
const LIGHT: &str = "Drones & Light Aviation";
const RAIL: &str = "Cellular & Rail";
const PAGERS: &str = "Pagers";
const ROAD: &str = "Vehicles & Roads";

/// The modes of this crate.
fn rx_uat() -> Box<dyn Receiver> {
    Box::new(uat::UatRx::new(uat::demod::WORK_RATE))
}
fn gen_uat() -> Box<dyn Generator> {
    Box::new(LoopGen::new(
        UAT,
        uat::signal::demo_scene(uat::demod::WORK_RATE),
        1e-3,
    ))
}

fn rx_hfdl() -> Box<dyn Receiver> {
    Box::new(hfdl::HfdlRx::new(hfdl::chan::IN_RATE))
}
fn gen_hfdl() -> Box<dyn Generator> {
    Box::new(hfdl::signal::HfdlGen::new(hfdl::chan::IN_RATE, 8.9e6))
}

pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            HFDL,
            "HFDL",
            AIR,
            "HFDL: ACARS, squitters and positions of aircraft over oceans and remote areas, on HF (ARINC 635). Every ground station channel in the band at once",
            8.9e6,
            hfdl::chan::IN_RATE,
            2e6,
            225e3,
            "hfdl hf data link acars aircraft arinc 635 squitter oceanic",
        ),
        receiver: rx_hfdl,
        generator: Some(gen_hfdl),
    },
    ModeDef {
        info: info(
            UAT,
            "UAT",
            AIR,
            "UAT on 978 MHz: ADS-B position and identity reports, FIS-B weather text products and TIS-B traffic relay (DO-282). Receive only",
            978e6,
            uat::demod::WORK_RATE,
            2.4e6,
            1.3e6,
            "uat 978 uat978 ads-b fis-b tis-b do-282 universal access transceiver weather metar taf nexrad",
        ),
        receiver: rx_uat,
        generator: Some(gen_uat),
    },
    ModeDef {
        info: info(
            LDACS,
            "LDACS (structure)",
            AIR,
            "LDACS L-band digital aeronautical link, 625 kHz OFDM: detected by its cyclic prefix (symbol period, prefix, carrier offset). Structure only, nothing is decoded.",
            1000e6,
            625e3,
            2e6,
            500e3,
            "ldacs l-band aeronautical datalink ofdm 1000 mhz future",
        ),
        receiver: rx_ldacs,
        generator: Some(gen_ldacs),
    },
    ModeDef {
        info: info(
            AEROMACS,
            "AeroMACS (structure)",
            AIR,
            "AeroMACS airport data link, 5091 - 5150 MHz, 5 MHz WiMAX-profile OFDM: detected by its cyclic prefix and 5 ms frames. Structure only, nothing is decoded. Needs at least 5.6 Msps.",
            5095e6,
            5.6e6,
            5.6e6,
            5e6,
            "aeromacs airport wimax 5 ghz 802.16 ofdm",
        ),
        receiver: rx_aeromacs,
        generator: Some(gen_aeromacs),
    },
    ModeDef {
        info: info(
            GBAS,
            "GBAS VDB",
            NAV,
            "GBAS VHF data broadcast (108 - 118 MHz) for satellite landing systems. Bursts in 62.5 ms slots and the 10 500 symbol/s line are detected. The message content is not read: the burst format is only in documents that are not public.",
            113e6,
            avroad::gbas::RATE,
            250e3,
            25e3,
            "gbas vdb laas lcgs d8psk vhf landing 108 117",
        ),
        receiver: rx_gbas,
        generator: Some(gen_gbas),
    },
    ModeDef {
        info: info(
            MRADAR,
            "Marine radar (detect)",
            RADAR,
            "Pulse radar detection (S or X band with a suitable receiver): rotation rate, pulse repetition frequency, pulse width and beamwidth from the beam passing. A bearing needs direction finding with two coherent channels. FMCW radars are not seen.",
            3050e6,
            RADAR_RATE,
            RADAR_RATE,
            1e6,
            "marine radar ship rotation rpm pulse s band x band 3 ghz 9 ghz",
        ),
        receiver: rx_mradar,
        generator: Some(gen_mradar),
    },
    ModeDef {
        info: info(
            WRADAR,
            "Weather radar (detect)",
            RADAR,
            "Weather radar detection (C or S band): rotation, single or dual pulse repetition frequency, pulse width and the elevation sweeps of the scan pattern.",
            5625e6,
            RADAR_RATE,
            RADAR_RATE,
            1e6,
            "weather radar nexrad wsr-88d c band s band scan pattern volume prf",
        ),
        receiver: rx_wradar,
        generator: Some(gen_wradar),
    },
    ModeDef {
        info: info(
            FANET,
            "FANET",
            LIGHT,
            "FANET (Skytraxx open protocol, LoRa SF7 at 868.2 MHz in Europe, 920.8 MHz elsewhere): paragliders and hang gliders. Tracking, ground status, names, messages and weather stations in a table and on a map. Receive only.",
            868.2e6,
            FANET_RATE,
            FANET_RATE,
            250e3,
            "fanet skytraxx paraglider hang glider lora sf7 868 flarm ogn",
        ),
        receiver: rx_fanet,
        generator: Some(gen_fanet),
    },
    ModeDef {
        info: info(
            OGN,
            "OGN tracker",
            LIGHT,
            "OGN tracker radio protocol on 868.2 and 868.4 MHz, 100 kchip/s Manchester FSK with LDPC, the FLARM air format with its own sync word. Gliders and light aircraft, position, altitude and speed in a table and on a map. Positions marked encrypted are counted and not read. Receive only.",
            868.3e6,
            OGN_RATE,
            OGN_RATE,
            600e3,
            "ogn open glider network ogntp tracker flarm glider ldpc 868",
        ),
        receiver: rx_ogn,
        generator: Some(gen_ogn),
    },
    ModeDef {
        info: info(
            EOT,
            "End of train (AAR EOT/HOT)",
            RAIL,
            "US end-of-train telemetry on 457.9375 MHz and head-of-train commands on 452.9375 MHz: 1200 bit/s AFSK on FM, the AAR frame with its BCH check. Unit number, brake pipe pressure, motion and battery from the end of the train (tested on a real recording). Head-of-train frames are shown only when they use the same frame check; their fields are not decoded. Receive only.",
            457.9375e6,
            avroad::eot::RATE,
            1e6,
            12.5e3,
            "eot hot end of train head of train aar s-9152 softeot pyeot rail train freight 457 452",
        ),
        receiver: rx_eot,
        generator: Some(gen_eot),
    },
    ModeDef {
        info: info(
            ERMES,
            "ERMES paging",
            PAGERS,
            "ERMES (ETS 300 133) pan-European paging, 169.4 - 169.8 MHz, 4-level FM at 6250 bit/s: network identity, addresses, and numeric or text messages. Tune one 25 kHz channel. Receive only.",
            169.65e6,
            avroad::ermes::RATE,
            1e6,
            25e3,
            "ermes paging pager 169 ets 300 133 4-pam",
        ),
        receiver: rx_ermes,
        generator: Some(gen_ermes),
    },
    ModeDef {
        info: info(
            DSRC,
            "DSRC road toll (EN 12253)",
            ROAD,
            "5.8 GHz tolling, EN 12253 downlink at 500 kbit/s: frames and their class are counted. Identifying structure only: link identifiers and any content are not shown or saved.",
            5802.5e6,
            DSRC_RATE,
            DSRC_RATE,
            1e6,
            "dsrc toll tolling en 12253 12795 5.8 ghz obu rsu efc road",
        ),
        receiver: rx_dsrc,
        generator: Some(gen_dsrc),
    },
    ModeDef {
        info: info(
            ITS,
            "802.11p V2X (ITS-G5, DSRC)",
            ROAD,
            "Vehicle safety messages on 5.9 GHz, 802.11p 10 MHz channels at 3 and 6 Mbit/s: BSM (SAE J2735) and CAM (ETSI) positions in a table and on a map. Needs at least 10 Msps. Receive only.",
            5900e6,
            ITS_RATE,
            ITS_RATE,
            10e6,
            "802.11p v2x its-g5 dsrc bsm cam denm j2735 etsi 5.9 ghz vehicle",
        ),
        receiver: rx_its,
        generator: Some(gen_its),
    },
    ModeDef {
        info: info(
            CV2X,
            "C-V2X (structure)",
            ROAD,
            "LTE sidelink vehicle links on 5.9 GHz (10 MHz): detected by the 1 ms subframe and SC-FDMA cyclic prefix. Structure only: the safety messages are not decoded. Needs at least 15.36 Msps.",
            5915e6,
            15.36e6,
            15.36e6,
            10e6,
            "c-v2x cv2x pc5 lte sidelink 5.9 ghz vehicle",
        ),
        receiver: rx_cv2x,
        generator: Some(gen_cv2x),
    },
];
