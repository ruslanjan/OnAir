// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: the X-band, S-band and L-band direct-broadcast and dump links of polar weather and
//! earth-observation satellites (port of core/src/xband): JPSS HRD, EOS DB, MetOp X-band dump, MetOp-SG DDB,
//! Landsat, Proba, GCOM, STEREO, Oceansat, Saral, Kanopus-V and DMSP RTD. One parameterised receiver and
//! generator over a table of links (`link`), the shared CADU layer (`cadu`) and the instrument decoders
//! (`instr`). Link parameters and frame layouts follow SatDump's pipelines and plugins
//! (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and contributors).

// the ports keep the index loops and nested conditions of the C++ they follow
#![allow(
    clippy::needless_range_loop,
    clippy::collapsible_if,
    clippy::should_implement_trait,
    clippy::too_many_arguments
)]

pub mod cadu;
pub mod ccsds;
pub mod demod;
pub mod instr;
pub mod link;
pub mod oceansat_pn;
pub mod products;
pub mod rx;
pub mod signal;
pub mod store;
pub mod util;

#[cfg(test)]
mod tests;

use link::Profile;
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const GROUP: &str = "Weather Sats - High Rate";

const fn info(p: Profile, blurb: &'static str, keys: &'static str) -> ModeInfo {
    let l = &link::LINKS[p as usize];
    ModeInfo {
        id: ModeId(l.id),
        name: l.name,
        group: GROUP,
        blurb,
        default_frequency: l.mhz * 1e6,
        sample_rate: l.sample_rate,
        source_rate: l.sample_rate,
        bandwidth: l.symbol_rate * 1.4,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

/// The test signal of the mode list: 20 dB Es/N0, 5 kHz off.
fn test_gen(p: Profile) -> Box<dyn Generator> {
    let mut c = signal::GenConfig::new(p);
    c.snr_db = 20.0;
    c.cfo_hz = 5000.0;
    Box::new(signal::XbandGen::new(c))
}

fn rx_npp() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Npp))
}
fn gen_npp() -> Box<dyn Generator> {
    test_gen(Profile::Npp)
}
fn rx_jpss2() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Jpss2))
}
fn gen_jpss2() -> Box<dyn Generator> {
    test_gen(Profile::Jpss2)
}
fn rx_aquaaura() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::AquaAura))
}
fn gen_aquaaura() -> Box<dyn Generator> {
    test_gen(Profile::AquaAura)
}
fn rx_terra() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Terra))
}
fn gen_terra() -> Box<dyn Generator> {
    test_gen(Profile::Terra)
}
fn rx_metopdump() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::MetopDump))
}
fn gen_metopdump() -> Box<dyn Generator> {
    test_gen(Profile::MetopDump)
}
fn rx_metopsg() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::MetopSg))
}
fn gen_metopsg() -> Box<dyn Generator> {
    test_gen(Profile::MetopSg)
}
fn rx_landsatx() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::LandsatX))
}
fn gen_landsatx() -> Box<dyn Generator> {
    test_gen(Profile::LandsatX)
}
fn rx_landsats() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::LandsatS))
}
fn gen_landsats() -> Box<dyn Generator> {
    test_gen(Profile::LandsatS)
}
fn rx_probas() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::ProbaS))
}
fn gen_probas() -> Box<dyn Generator> {
    test_gen(Profile::ProbaS)
}
fn rx_probavx() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::ProbaVX))
}
fn gen_probavx() -> Box<dyn Generator> {
    test_gen(Profile::ProbaVX)
}
fn rx_gcomw1() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::GcomW1))
}
fn gen_gcomw1() -> Box<dyn Generator> {
    test_gen(Profile::GcomW1)
}
fn rx_gcomc1() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::GcomC1))
}
fn gen_gcomc1() -> Box<dyn Generator> {
    test_gen(Profile::GcomC1)
}
fn rx_stereo() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Stereo))
}
fn gen_stereo() -> Box<dyn Generator> {
    test_gen(Profile::Stereo)
}
fn rx_oceansat2() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Oceansat2))
}
fn gen_oceansat2() -> Box<dyn Generator> {
    test_gen(Profile::Oceansat2)
}
fn rx_oceansat3() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Oceansat3))
}
fn gen_oceansat3() -> Box<dyn Generator> {
    test_gen(Profile::Oceansat3)
}
fn rx_sarall() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::SaralL))
}
fn gen_sarall() -> Box<dyn Generator> {
    test_gen(Profile::SaralL)
}
fn rx_oceansat3x() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Oceansat3X))
}
fn gen_oceansat3x() -> Box<dyn Generator> {
    test_gen(Profile::Oceansat3X)
}
fn rx_saralx() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::SaralX))
}
fn gen_saralx() -> Box<dyn Generator> {
    test_gen(Profile::SaralX)
}
fn rx_kanopus() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Kanopus))
}
fn gen_kanopus() -> Box<dyn Generator> {
    test_gen(Profile::Kanopus)
}
fn rx_dmsp() -> Box<dyn Receiver> {
    Box::new(rx::XbandRx::new(Profile::Dmsp))
}
fn gen_dmsp() -> Box<dyn Generator> {
    test_gen(Profile::Dmsp)
}

/// The modes of this crate, in the order of the C++ mode table.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            Profile::Npp,
            "JPSS HRD (NPP, NOAA-20): X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording jpss hrd (npp, noaa-20)",
        ),
        receiver: rx_npp,
        generator: Some(gen_npp),
    },
    ModeDef {
        info: info(
            Profile::Jpss2,
            "JPSS HRD (NOAA-21): X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording jpss hrd (noaa-21)",
        ),
        receiver: rx_jpss2,
        generator: Some(gen_jpss2),
    },
    ModeDef {
        info: info(
            Profile::AquaAura,
            "EOS DB (Aqua, Aura): X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording eos db (aqua, aura)",
        ),
        receiver: rx_aquaaura,
        generator: Some(gen_aquaaura),
    },
    ModeDef {
        info: info(
            Profile::Terra,
            "EOS DB (Terra): X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording eos db (terra)",
        ),
        receiver: rx_terra,
        generator: Some(gen_terra),
    },
    ModeDef {
        info: info(
            Profile::MetopDump,
            "MetOp X-band dump: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording metop x-band dump",
        ),
        receiver: rx_metopdump,
        generator: Some(gen_metopdump),
    },
    ModeDef {
        info: info(
            Profile::MetopSg,
            "MetOp-SG DDB: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording metop-sg ddb",
        ),
        receiver: rx_metopsg,
        generator: Some(gen_metopsg),
    },
    ModeDef {
        info: info(
            Profile::LandsatX,
            "Landsat 8/9 X-band: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording landsat 8/9 x-band",
        ),
        receiver: rx_landsatx,
        generator: Some(gen_landsatx),
    },
    ModeDef {
        info: info(
            Profile::LandsatS,
            "Landsat 8/9 S-band: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording landsat 8/9 s-band",
        ),
        receiver: rx_landsats,
        generator: Some(gen_landsats),
    },
    ModeDef {
        info: info(
            Profile::ProbaS,
            "Proba S-band dump: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording proba s-band dump",
        ),
        receiver: rx_probas,
        generator: Some(gen_probas),
    },
    ModeDef {
        info: info(
            Profile::ProbaVX,
            "Proba-V X-band dump: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording proba-v x-band dump",
        ),
        receiver: rx_probavx,
        generator: Some(gen_probavx),
    },
    ModeDef {
        info: info(
            Profile::GcomW1,
            "GCOM-W1: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording gcom-w1",
        ),
        receiver: rx_gcomw1,
        generator: Some(gen_gcomw1),
    },
    ModeDef {
        info: info(
            Profile::GcomC1,
            "GCOM-C1: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording gcom-c1",
        ),
        receiver: rx_gcomc1,
        generator: Some(gen_gcomc1),
    },
    ModeDef {
        info: info(
            Profile::Stereo,
            "STEREO high rate: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording stereo high rate",
        ),
        receiver: rx_stereo,
        generator: Some(gen_stereo),
    },
    ModeDef {
        info: info(
            Profile::Oceansat2,
            "Oceansat-2 DB: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording oceansat-2 db",
        ),
        receiver: rx_oceansat2,
        generator: Some(gen_oceansat2),
    },
    ModeDef {
        info: info(
            Profile::Oceansat3,
            "Oceansat-3 L-band: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording oceansat-3 l-band",
        ),
        receiver: rx_oceansat3,
        generator: Some(gen_oceansat3),
    },
    ModeDef {
        info: info(
            Profile::SaralL,
            "Saral L-band: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording saral l-band",
        ),
        receiver: rx_sarall,
        generator: Some(gen_sarall),
    },
    ModeDef {
        info: info(
            Profile::Oceansat3X,
            "Oceansat-3 X-band dump: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording oceansat-3 x-band dump",
        ),
        receiver: rx_oceansat3x,
        generator: Some(gen_oceansat3x),
    },
    ModeDef {
        info: info(
            Profile::SaralX,
            "Saral X-band dump: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording saral x-band dump",
        ),
        receiver: rx_saralx,
        generator: Some(gen_saralx),
    },
    ModeDef {
        info: info(
            Profile::Kanopus,
            "Kanopus-V: X-band direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording kanopus-v",
        ),
        receiver: rx_kanopus,
        generator: Some(gen_kanopus),
    },
    ModeDef {
        info: info(
            Profile::Dmsp,
            "DMSP RTD: satellite direct downlink, needs a dish; recordings",
            "xband direct broadcast satellite cadu recording dmsp rtd",
        ),
        receiver: rx_dmsp,
        generator: Some(gen_dmsp),
    },
];
