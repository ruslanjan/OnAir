// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: HF utility (port of core/src/hfutil, core/src/ale and core/src/pactorhf). Every receiver takes complex
//! baseband centred on the dial (suppressed carrier) frequency and reads its upper sideband (positive frequencies).

// Numeric code indexes several arrays with one counter, as the C++ it follows.
#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]

pub mod ale;
pub mod common;
pub mod fsk;
pub mod fskmode;
pub mod pactor;
pub mod pactor_dsp;
pub mod serial;
pub mod serialmode;

use common::{RATE24, SRC_RATE};
use fsk::FskKind;
use fskmode::{FskReceiver, default_gen};
use rusty_air_sdr_core::{Generator, ModeDef, ModeId, ModeInfo, Receiver};

const HF_DATA: &str = "HF Data";
const HF_FSK: &str = "HF Telegraph & FSK";
const HF_MON: &str = "HF Monitoring";

macro_rules! fsk_row {
    ($id:literal, $name:literal, $group:expr, $blurb:literal, $freq:expr, $keys:literal, $kind:expr, $rx:ident, $gen:ident) => {{
        fn $rx() -> Box<dyn Receiver> {
            Box::new(FskReceiver::new(ModeId($id), $kind))
        }
        fn $gen() -> Box<dyn Generator> {
            default_gen(ModeId($id), $kind)
        }
        ModeDef {
            info: ModeInfo {
                id: ModeId($id),
                name: $name,
                group: $group,
                blurb: $blurb,
                default_frequency: $freq,
                sample_rate: RATE24,
                source_rate: SRC_RATE,
                bandwidth: 3_000.0,
                band_center: 1_500.0,
                audio: false,
                keys: $keys,
            },
            receiver: $rx,
            generator: Some($gen),
        }
    }};
}

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[
    ModeDef {
        info: ModeInfo {
            id: serialmode::ID_110,
            name: "MIL-STD-188-110 serial",
            group: HF_DATA,
            blurb: "MIL-STD-188-110: serial tone HF data modem with STANAG 5066 framing (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: RATE24,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "mil-std-188-110 milstd 110a 110b 110c serial tone hf modem military stanag 5066 8psk 2400 baud utility",
        },
        receiver: serialmode::receiver_110,
        generator: Some(serialmode::generator_110),
    },
    ModeDef {
        info: ModeInfo {
            id: serialmode::ID_4285,
            name: "STANAG 4285",
            group: HF_DATA,
            blurb: "STANAG 4285: NATO HF data modem with STANAG 5066 framing (simulated signals only)",
            default_frequency: 7.0e6,
            sample_rate: RATE24,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "stanag 4285 nato hf modem 2400 baud psk 5066 data utility",
        },
        receiver: serialmode::receiver_4285,
        generator: Some(serialmode::generator_4285),
    },
    fsk_row!(
        "arq_e",
        "ARQ-E",
        HF_DATA,
        "ARQ-E: HF duplex ARQ teleprinter (simulated signals only)",
        7.0e6,
        "arq-e arqe arq-1000 duplex siemens ita2 fsk hf utility",
        FskKind::ArqE,
        rx_arqe,
        gen_arqe
    ),
    fsk_row!(
        "arq_n",
        "ARQ-N",
        HF_DATA,
        "ARQ-N: HF duplex ARQ teleprinter (simulated signals only)",
        7.0e6,
        "arq-n arqn arq-1000 duplex ita2 fsk hf utility",
        FskKind::ArqN,
        rx_arqn,
        gen_arqn
    ),
    fsk_row!(
        "autospec",
        "AUTOSPEC",
        HF_DATA,
        "AUTOSPEC: HF FEC teleprinter (simulated signals only)",
        7.0e6,
        "autospec bauer fsk hf fec ita2 utility",
        FskKind::Autospec,
        rx_autospec,
        gen_autospec
    ),
    fsk_row!(
        "spread",
        "SPREAD",
        HF_DATA,
        "SPREAD: HF FEC teleprinter with bit spreading (simulated signals only)",
        7.0e6,
        "spread 11 21 51 autospec bauer fsk hf fec utility",
        FskKind::Spread,
        rx_spread,
        gen_spread
    ),
    fsk_row!(
        "g_tor",
        "G-TOR",
        HF_DATA,
        "G-TOR: HF ARQ monitor (simulated signals only)",
        14.0e6,
        "g-tor gtor golay kantronics hf arq amateur fsk",
        FskKind::GTor,
        rx_gtor,
        gen_gtor
    ),
    fsk_row!(
        "efr_teleswitch",
        "EFR teleswitch",
        HF_MON,
        "EFR: DCF49 / DCF39 radio teleswitch telegrams (simulated signals only)",
        127_600.0,
        "efr dcf49 dcf39 teleswitch ripple control semagyr versacom 200 baud lf fsk din 19244 europe",
        FskKind::Efr,
        rx_efr,
        gen_efr
    ),
    fsk_row!(
        "piccolo_mk_vi",
        "Piccolo Mk VI",
        HF_FSK,
        "Piccolo Mk VI: HF MFSK teleprinter (simulated signals only)",
        7.0e6,
        "piccolo mk6 mk vi mfsk hf utility",
        FskKind::Piccolo6,
        rx_piccolo,
        gen_piccolo
    ),
    fsk_row!(
        "coquelet_8",
        "Coquelet-8",
        HF_FSK,
        "Coquelet-8: HF MFSK teleprinter (simulated signals only)",
        7.0e6,
        "coquelet 8 coq-8 mfsk hf utility",
        FskKind::Coquelet8,
        rx_coquelet,
        gen_coquelet
    ),
    ModeDef {
        info: ModeInfo {
            id: ale::ID,
            name: "HF ALE",
            group: HF_DATA,
            blurb: "HF ALE: who calls whom, soundings and AMD messages",
            default_frequency: 14.109e6,
            sample_rate: ale::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "ale 2g hf automatic link establishment 188-141 fed-std-1045 hfn sounding amd lqa amateur digital",
        },
        receiver: ale::receiver,
        generator: Some(ale::generator),
    },
    ModeDef {
        info: ModeInfo {
            id: pactor::ID_II,
            name: "PACTOR-II",
            group: HF_DATA,
            blurb: "PACTOR-II: two D-PSK carriers 200 Hz apart, 100 baud; identification and frame structure only (the coding is proprietary)",
            default_frequency: 14.072e6,
            sample_rate: pactor::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "pactor 2 pactor-ii p2 scs dpsk 100 baud winlink hf data",
        },
        receiver: pactor::receiver_ii,
        generator: Some(pactor::generator_ii),
    },
    ModeDef {
        info: ModeInfo {
            id: pactor::ID_III,
            name: "PACTOR-III",
            group: HF_DATA,
            blurb: "PACTOR-III: 2 .. 18 D-PSK carriers on a 120 Hz grid; speed level, symbols and frame structure only (the coding is proprietary)",
            default_frequency: 14.072e6,
            sample_rate: pactor::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "pactor 3 pactor-iii p3 scs dpsk multi carrier winlink hf data",
        },
        receiver: pactor::receiver_iii,
        generator: Some(pactor::generator_iii),
    },
    ModeDef {
        info: ModeInfo {
            id: pactor::ID_IV,
            name: "PACTOR-IV",
            group: HF_DATA,
            blurb: "PACTOR-IV: one 1800 baud carrier at 1500 Hz; identification and constellation estimate only (the coding is proprietary)",
            default_frequency: 14.072e6,
            sample_rate: pactor::RATE,
            source_rate: SRC_RATE,
            bandwidth: 3_000.0,
            band_center: 1_500.0,
            audio: false,
            keys: "pactor 4 pactor-iv p4 scs 1800 baud psk qam winlink hf data",
        },
        receiver: pactor::receiver_iv,
        generator: Some(pactor::generator_iv),
    },
];

#[cfg(test)]
mod tests_fsk;
#[cfg(test)]
mod tests_pactor;
#[cfg(test)]
mod tests_serial;
