// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: weather satellites (wxsat). Port of core/src/wxsat, core/src/meteor, core/src/goes and
//! the shared CCSDS pieces they use. Formats and parameters of the wxsat links follow SatDump
//! (GPL-3.0, Copyright Aang23 and contributors), as the C++ app does; see THIRD_PARTY.md.

// index loops mirror the C++ they port; nested ifs keep its structure
#![allow(
    clippy::needless_range_loop,
    clippy::collapsible_if,
    clippy::should_implement_trait
)]

pub mod apt;
pub mod ccsds;
pub mod demod;
pub mod filecast;
pub mod ggak;
pub mod goes;
pub mod lrpt;
pub mod util;
pub mod wx;

use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
use wx::Profile;

const LOW: &str = "Weather Sats - Low Rate";
const HIGH: &str = "Weather Sats - High Rate";

#[allow(clippy::too_many_arguments)]
const fn info(
    id: &'static str,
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
        id: ModeId(id),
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

fn apt_rx() -> Box<dyn Receiver> {
    Box::new(apt::AptReceiver::new(apt::RATE))
}
fn apt_gen() -> Box<dyn Generator> {
    Box::new(apt::AptGen::new(apt::RATE, 30.0, 1))
}

macro_rules! wx_mode {
    ($rx:ident, $gen:ident, $p:expr, $snr:expr) => {
        fn $rx() -> Box<dyn Receiver> {
            Box::new(wx::rx::WxReceiver::new($p))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(wx::signal::WxGen::new(
                $p,
                $p.info().rate,
                $snr,
                0.0,
                0.0,
                1,
            ))
        }
    };
}
wx_mode!(hrpt_rx, hrpt_gen, Profile::NoaaHrpt, 20.0);
wx_mode!(gac_rx, gac_gen, Profile::NoaaGac, 20.0);
wx_mode!(dsb_rx, dsb_gen, Profile::NoaaDsb, 20.0);
wx_mode!(mhrpt_rx, mhrpt_gen, Profile::MeteorHrpt, 20.0);
wx_mode!(elektro_rx, elektro_gen, Profile::ElektroRdas, 20.0);
wx_mode!(arktika_rx, arktika_gen, Profile::ArktikaRdas, 20.0);
wx_mode!(aws_rx, aws_gen, Profile::Aws, 15.0);
wx_mode!(msg_rx, msg_gen, Profile::MsgRaw, 15.0);

fn lrpt_rx() -> Box<dyn Receiver> {
    Box::new(lrpt::rx::LrptReceiver::new(lrpt::rx::RATE))
}
fn lrpt_gen() -> Box<dyn Generator> {
    Box::new(lrpt::signal::LrptGen::new(
        lrpt::rx::RATE,
        1,
        15.0,
        0.0,
        0.0,
        1,
    ))
}
fn ggak_rx() -> Box<dyn Receiver> {
    Box::new(ggak::GgakReceiver::new(ggak::RATE))
}
fn ggak_gen() -> Box<dyn Generator> {
    Box::new(ggak::GgakGen::new(ggak::RATE, 20.0, 0.0, 0.0, 1))
}
fn goes_rx() -> Box<dyn Receiver> {
    Box::new(goes::rx::GoesReceiver::new(goes::rx::RATE))
}
fn goes_gen() -> Box<dyn Generator> {
    Box::new(goes::signal::GoesGen::new(
        goes::rx::RATE,
        10.0,
        0.0,
        0.0,
        1,
    ))
}
fn himawari_rx() -> Box<dyn Receiver> {
    Box::new(filecast::FilecastStub::new(
        ModeId("himawaricast"),
        "HimawariCast",
    ))
}
fn gnc_rx() -> Box<dyn Receiver> {
    Box::new(filecast::FilecastStub::new(
        ModeId("geonetcast"),
        "GeoNetCast",
    ))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            "noaa_apt",
            "NOAA APT",
            LOW,
            "NOAA APT: 137 MHz analogue weather pictures (retired 2025, recordings)",
            137.1e6,
            apt::RATE,
            1_024_000.0,
            50_000.0,
            "noaa apt 137 analogue picture retired noaa15 noaa18 noaa19 fm 2400 sync",
        ),
        receiver: apt_rx,
        generator: Some(apt_gen),
    },
    ModeDef {
        info: info(
            "noaa_dsb",
            "NOAA DSB",
            LOW,
            "NOAA DSB: TIP telemetry and HIRS at 137 MHz (retired 2025, recordings)",
            137.77e6,
            128_000.0,
            1_024_000.0,
            50_000.0,
            "noaa dsb tip hirs 137.35 137.77 retired",
        ),
        receiver: dsb_rx,
        generator: Some(dsb_gen),
    },
    ModeDef {
        info: info(
            "elektro_l_rdas",
            "Elektro-L RDAS",
            LOW,
            "Elektro-L RDAS: MSU-GS discs at X-band (dish, 40 Msps)",
            7500.0e6,
            45e6,
            45e6,
            45e6,
            "elektro rdas msu-gs msugs 7500 x-band 30.72 geostationary dish",
        ),
        receiver: elektro_rx,
        generator: Some(elektro_gen),
    },
    ModeDef {
        info: info(
            "arktika_m_rdas",
            "Arktika-M RDAS",
            LOW,
            "Arktika-M RDAS: MSU-GS discs at X-band (dish, 40 Msps)",
            7865.0e6,
            45e6,
            45e6,
            45e6,
            "arktika rdas msu-gs 7865 x-band heo molniya",
        ),
        receiver: arktika_rx,
        generator: Some(arktika_gen),
    },
    ModeDef {
        info: info(
            "meteor_m_lrpt",
            "Meteor-M LRPT",
            LOW,
            "Meteor-M LRPT: weather satellite pictures as the satellite passes",
            137.9e6,
            lrpt::rx::RATE,
            1_024_000.0,
            150_000.0,
            "meteor meteor-m m2 n2-3 n2-4 lrpt msu-mr weather satellite picture image 137 137.1 137.9 oqpsk qpsk",
        ),
        receiver: lrpt_rx,
        generator: Some(lrpt_gen),
    },
    ModeDef {
        info: info(
            "arktika_m_ggak",
            "Arktika-M GGAK",
            LOW,
            "Arktika-M GGAK (experimental): space-weather telemetry on 1703 MHz",
            1703.0e6,
            ggak::RATE,
            1_024_000.0,
            50_000.0,
            "arktika ggak sem 1703 magnetometer heo space weather",
        ),
        receiver: ggak_rx,
        generator: Some(ggak_gen),
    },
    ModeDef {
        info: info(
            "goes_hrit",
            "GOES HRIT",
            HIGH,
            "GOES HRIT: geostationary weather images and EMWIN text (needs a dish and an LNA)",
            1694.1e6,
            goes::rx::RATE,
            2_400_000.0,
            1_400_000.0,
            "goes goes-16 goes-18 goes-19 goes-r hrit lrit emwin full disk mesoscale abi weather satellite geostationary image 1694 1694.1 l-band dish lna noaa",
        ),
        receiver: goes_rx,
        generator: Some(goes_gen),
    },
    ModeDef {
        info: info(
            "himawaricast",
            "HimawariCast",
            HIGH,
            "HimawariCast: Himawari full-disc pictures by C-band DVB-S2 (needs DVB-S2: not decoded yet)",
            1002.0e6,
            6e6,
            6e6,
            3_200_000.0,
            "himawari himawaricast jma jcsat hrit c-band 4148 dvb-s2 fazzt ahi geostationary",
        ),
        receiver: himawari_rx,
        generator: None,
    },
    ModeDef {
        info: info(
            "geonetcast",
            "GeoNetCast",
            HIGH,
            "GeoNetCast: weather product files by C-band DVB-S2 (needs DVB-S2: not decoded yet)",
            1070.0e6,
            52e6,
            52e6,
            36_000_000.0,
            "geonetcast gnc americas noaa c-band 4080 dvb-s2 fazzt files weather products",
        ),
        receiver: gnc_rx,
        generator: None,
    },
    ModeDef {
        info: info(
            "noaa_hrpt",
            "NOAA HRPT",
            HIGH,
            "NOAA HRPT: AVHRR pictures at 1.7 GHz (retired 2025, recordings)",
            1698.0e6,
            4e6,
            6e6,
            1_863_120.0,
            "noaa hrpt avhrr 1698 1702.5 1707 manchester retired tip hirs",
        ),
        receiver: hrpt_rx,
        generator: Some(hrpt_gen),
    },
    ModeDef {
        info: info(
            "noaa_gac",
            "NOAA GAC",
            HIGH,
            "NOAA GAC: AVHRR tape dump (retired 2025, recordings)",
            1702.5e6,
            8e6,
            8e6,
            3_726_240.0,
            "noaa gac avhrr 2661600 retired dump recorder",
        ),
        receiver: gac_rx,
        generator: Some(gac_gen),
    },
    ModeDef {
        info: info(
            "meteor_hrpt",
            "Meteor HRPT",
            HIGH,
            "Meteor HRPT: MSU-MR pictures at 1.7 GHz (needs a dish)",
            1700.0e6,
            4e6,
            6e6,
            1_863_120.0,
            "meteor m hrpt msumr msu-mr 1700 665.4 manchester lrpt polar russian",
        ),
        receiver: mhrpt_rx,
        generator: Some(mhrpt_gen),
    },
    ModeDef {
        info: info(
            "aws_l_band",
            "AWS L-band",
            HIGH,
            "AWS: microwave sounder pictures on 1707 MHz (needs a dish)",
            1707.0e6,
            6e6,
            6e6,
            2_499_000.0,
            "aws arctic weather satellite 1707 mwr microwave radiometer eumetsat sterna",
        ),
        receiver: aws_rx,
        generator: Some(aws_gen),
    },
    ModeDef {
        info: info(
            "msg_raw_data",
            "MSG Raw Data",
            HIGH,
            "MSG Raw Data: SEVIRI discs from Meteosat at 1686.83 MHz (needs a dish)",
            1686.83e6,
            6e6,
            6e6,
            5_250_000.0,
            "msg meteosat seviri raw eumetsat 1686 hrv geostationary second generation",
        ),
        receiver: msg_rx,
        generator: Some(msg_gen),
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modes_are_consistent() {
        for d in MODES {
            let rx = (d.receiver)();
            assert_eq!(rx.mode(), d.info.id);
            if let Some(g) = d.generator {
                assert_eq!(g().mode(), d.info.id);
            }
            assert!(rusty_air_sdr_core::GROUPS.contains(&d.info.group));
            assert!(d.info.source_rate >= d.info.sample_rate);
        }
        for p in [Profile::NoaaHrpt, Profile::Aws] {
            assert!(
                MODES
                    .iter()
                    .any(|d| d.info.id == p.info().id && d.info.sample_rate == p.info().rate)
            );
        }
    }
}
