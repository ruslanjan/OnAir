// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Channelised analog voice: CB, FRS / GMRS, PMR446, amateur FM repeaters, HF voice, MDC-1200, FleetSync and the wireless
//! microphone finder (a port of `core/src/chanvoice`).

pub mod chan;
pub mod ffsk;
pub mod plan;
pub mod rx;
pub mod signal;
pub mod tones;

#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use plan::{Service, plan_centre_mhz};

/// The input rate of a service's receiver (the span it watches).
pub const fn rate_of(s: Service) -> f64 {
    match s {
        Service::Cb => 400_000.0,
        Service::HfVoice => 96_000.0,
        Service::Mic => 2_000_000.0,
        _ => 250_000.0,
    }
}

/// The mode id of a service.
pub const fn id_of(s: Service) -> ModeId {
    ModeId(id_str(s))
}

/// The mode id text of a service.
pub const fn id_str(s: Service) -> &'static str {
    match s {
        Service::Cb => "cb_radio",
        Service::Frs => "frs_gmrs",
        Service::Pmr => "pmr446_analog",
        Service::Ham => "ham_fm_repeaters",
        Service::HfVoice => "hfgcs_hf_voice",
        Service::Mdc => "mdc_1200",
        Service::Mic => "wireless_mic_finder",
        Service::Fsync => "kenwood_fleetsync",
    }
}

/// The default tuning (the centre of the demonstration scene).
pub fn centre_hz(s: Service) -> f64 {
    plan_centre_mhz(s, 0) * 1e6
}

pub fn receiver(s: Service) -> Box<dyn Receiver> {
    Box::new(rx::ChvRx::new(id_of(s), s, rate_of(s)))
}

/// The test signal: the demonstration scene at 25 dB carrier-to-noise in 10 kHz.
pub fn generator(s: Service) -> Box<dyn Generator> {
    Box::new(signal::ChvGen::new(
        id_of(s),
        signal::demo_scene(s, 0, rate_of(s), 25.0),
    ))
}
