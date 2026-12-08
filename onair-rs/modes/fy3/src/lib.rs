// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: FY-3 AHRPT, FY-3 MPT and the generic HRPT / AHRPT (MetOp AHRPT, NOAA HRPT). Port of
//! core/src/fy3 and core/src/hrpt. Formats follow SatDump (GPL-3.0, Aang23 and contributors), as the
//! C++ app does; see THIRD_PARTY.md.

// index loops mirror the C++ they port; nested ifs keep its structure
#![allow(clippy::needless_range_loop, clippy::collapsible_if)]

pub mod ccsds;
pub mod demod;
pub mod fy3;
pub mod util;

use fy3::rx::Fy3Receiver;
use fy3::signal::{Fy3Gen, Fy3GenConfig};
use onair_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const HIGH: &str = "Weather Sats - High Rate";

pub const FY3_AHRPT: ModeId = ModeId("fy_3_ahrpt");
pub const FY3_MPT: ModeId = ModeId("fy_3_mpt");
/// Input rates: AHRPT as the C++ (6 Msps), MPT 28 Msps (the whole 18.7 Msym/s signal; the C++
/// allowed 20 Msps with a reduced result).
pub const AHRPT_RATE: f64 = 6e6;
pub const MPT_RATE: f64 = 28e6;

#[allow(clippy::too_many_arguments)]
const fn info(
    id: ModeId,
    name: &'static str,
    blurb: &'static str,
    freq: f64,
    rate: f64,
    bw: f64,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id,
        name,
        group: HIGH,
        blurb,
        default_frequency: freq,
        sample_rate: rate,
        source_rate: rate,
        bandwidth: bw,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

fn ahrpt_rx() -> Box<dyn Receiver> {
    Box::new(Fy3Receiver::new(FY3_AHRPT, 0, AHRPT_RATE))
}
fn ahrpt_gen() -> Box<dyn Generator> {
    let mut c = Fy3GenConfig::new(AHRPT_RATE, 0);
    c.snr_db = 12.0;
    c.lead_frames = 16;
    Box::new(Fy3Gen::new(FY3_AHRPT, c))
}
fn mpt_rx() -> Box<dyn Receiver> {
    Box::new(Fy3Receiver::new(FY3_MPT, 1, MPT_RATE))
}
fn mpt_gen() -> Box<dyn Generator> {
    let mut c = Fy3GenConfig::new(MPT_RATE, 1);
    c.snr_db = 12.0;
    c.lead_frames = 120;
    Box::new(Fy3Gen::new(FY3_MPT, c))
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            FY3_AHRPT,
            "FY-3 AHRPT",
            "FY-3 AHRPT: Fengyun-3 VIRR / MERSI pictures at 1.7 GHz (needs a dish and a fast radio)",
            1701.4e6,
            AHRPT_RATE,
            4_200_000.0,
            "fy3 fy-3 fengyun fengyun-3 fy3c fy3a fy3b fy3d fy3e fy3f fy3g fy3h ahrpt virr mersi mwri china cma nsmc weather satellite picture image 1701.4 1704.5 l-band x-band dish lna qpsk polar orbit",
        ),
        receiver: ahrpt_rx,
        generator: Some(ahrpt_gen),
    },
    ModeDef {
        info: info(
            FY3_MPT,
            "FY-3 MPT",
            "FY-3 MPT: Fengyun-3 MERSI pictures in X-band (needs a dish, a down-converter and a very fast radio)",
            7750.0e6,
            MPT_RATE,
            28_000_000.0,
            "fy3 fy-3 fengyun mpt mersi medium rate picture transmission 7750 7780 x-band 18.7 weather satellite picture image",
        ),
        receiver: mpt_rx,
        generator: Some(mpt_gen),
    },
];
