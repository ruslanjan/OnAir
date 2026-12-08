// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: weather satellites (wxsat). Port of core/src/wxsat, core/src/meteor, core/src/goes and
//! the shared CCSDS pieces they use. Formats and parameters of the wxsat links follow SatDump
//! (GPL-3.0, Copyright Aang23 and contributors), as the C++ app does; see THIRD_PARTY.md.

pub mod apt;
pub mod ccsds;
pub mod demod;
pub mod util;
pub mod wx;

use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};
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
            Box::new(wx::signal::WxGen::new($p, $p.info().rate, $snr, 0.0, 0.0, 1))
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
            assert!(onair_core::GROUPS.contains(&d.info.group));
            assert!(d.info.source_rate >= d.info.sample_rate);
        }
        for p in [Profile::NoaaHrpt, Profile::Aws] {
            assert!(MODES.iter().any(|d| d.info.id == p.info().id && d.info.sample_rate == p.info().rate));
        }
    }
}
