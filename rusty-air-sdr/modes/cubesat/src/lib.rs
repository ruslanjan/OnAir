// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: CubeSat telemetry and its single-framing views (AX100 Mode 5, AX100 Mode 6, USP, NGHam, U482C, BEESAT / Mobitex).
//!
//! Port of `core/src/cubesat/` (the receiver, the framings and the test signal). One receiver decodes every framing on one FM channel;
//! the views are the same receiver reporting one framing only, with a test signal of that framing.

pub mod demod;
pub mod fec;
pub mod framing;
pub mod hunter;
pub mod rx;
pub mod telem;
#[cfg(test)]
mod tests;
pub mod tx;

use framing::Framing;
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

/// The receiver's input rate.
pub const RATE: f64 = demod::RATE;

const GROUP: &str = "CubeSats & Small Sats";

const fn info(
    id: &'static str,
    name: &'static str,
    blurb: &'static str,
    keys: &'static str,
) -> ModeInfo {
    ModeInfo {
        id: ModeId(id),
        name,
        group: GROUP,
        blurb,
        default_frequency: 145.825e6,
        sample_rate: RATE,
        source_rate: 2_000_000.0,
        bandwidth: 30_000.0,
        band_center: 0.0,
        audio: false,
        keys,
    }
}

macro_rules! view {
    ($rx:ident, $gen:ident, $id:literal, $fr:expr) => {
        fn $rx() -> Box<dyn Receiver> {
            Box::new(rx::CubesatReceiver::new(ModeId($id), 1 << ($fr as u32)))
        }
        fn $gen() -> Box<dyn Generator> {
            Box::new(tx::CubesatGen::new(ModeId($id), Some($fr)))
        }
    };
}

fn rx_all() -> Box<dyn Receiver> {
    Box::new(rx::CubesatReceiver::new(ModeId("cubesat_telemetry"), 0))
}
fn gen_all() -> Box<dyn Generator> {
    Box::new(tx::CubesatGen::new(ModeId("cubesat_telemetry"), None))
}
view!(rx_m5, gen_m5, "ax100_mode_5", Framing::Ax100Mode5);
view!(rx_m6, gen_m6, "ax100_mode_6", Framing::Ax100Mode6);
view!(rx_usp, gen_usp, "usp", Framing::Usp);
view!(rx_ngham, gen_ngham, "ngham", Framing::Ngham);
view!(rx_u482c, gen_u482c, "u482c", Framing::U482c);
view!(rx_mob, gen_mob, "beesat_mobitex", Framing::Mobitex);

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: info(
            "cubesat_telemetry",
            "CubeSat telemetry",
            "CubeSat telemetry: frames from amateur satellites, named and dumped",
            "cubesat cube sat satellite telemetry amateur ax.25 ax25 g3ruh 9600 afsk 1200 gmsk ax100 gomspace mode 5 mode 6 golay reed solomon ccsds csp u482c usp sputnix ngham mobitex beesat viterbi concatenated satnogs kiss beacon 435 437 145.8 70 cm 2 m doppler",
        ),
        receiver: rx_all,
        generator: Some(gen_all),
    },
    ModeDef {
        info: info(
            "ax100_mode_5",
            "AX100 Mode 5",
            "AX100 Mode 5 (ASM + Golay): GOMspace satellite frames, CSP packets",
            "ax100 gomspace nanocom mode 5 asm golay reed solomon csp gmsk fsk 9600 4800 cubesat satellite 435 437",
        ),
        receiver: rx_m5,
        generator: Some(gen_m5),
    },
    ModeDef {
        info: info(
            "ax100_mode_6",
            "AX100 Mode 6",
            "AX100 Mode 6 (Reed-Solomon): GOMspace satellite frames, CSP packets",
            "ax100 gomspace nanocom mode 6 reed solomon hdlc g3ruh csp 9600 cubesat satellite 435 437",
        ),
        receiver: rx_m6,
        generator: Some(gen_m6),
    },
    ModeDef {
        info: info(
            "usp",
            "USP",
            "USP (Sputnix): satellite frames with CRC",
            "usp sputnix universal space protocol tubsat russian cubesat satellite 9600 fsk 435 437",
        ),
        receiver: rx_usp,
        generator: Some(gen_usp),
    },
    ModeDef {
        info: info(
            "ngham",
            "NGHam",
            "NGHam: satellite frames with Reed-Solomon",
            "ngham floripasat next generation ham radio protocol reed solomon cubesat satellite 4800 gmsk 435 437",
        ),
        receiver: rx_ngham,
        generator: Some(gen_ngham),
    },
    ModeDef {
        info: info(
            "u482c",
            "U482C",
            "U482C (AFSK 4800): GOMspace satellite frames",
            "u482c gomspace gomx afsk 4800 3600 reed solomon cubesat satellite 435 437",
        ),
        receiver: rx_u482c,
        generator: Some(gen_u482c),
    },
    ModeDef {
        info: info(
            "beesat_mobitex",
            "BEESAT / Mobitex",
            "BEESAT (Mobitex): satellite frames from TU Berlin cubesats",
            "beesat mobitex technosat tu berlin gmsk 4800 cubesat satellite 435 437",
        ),
        receiver: rx_mob,
        generator: Some(gen_mob),
    },
];
