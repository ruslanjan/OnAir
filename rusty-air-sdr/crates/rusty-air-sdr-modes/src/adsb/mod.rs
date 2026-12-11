// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ADS-B / Mode S receiver and generator (1090 MHz, PPM 1 Mbit/s, complex input at 2 Msps).
//!
//! Port of core/src/adsb/adsb_rx.cpp, adsb_demod.cpp, adsb_track.cpp, adsb_gen.cpp and adsb_encode.cpp:
//! `demod` finds and slices the frames and checks the parity, `track` keeps the aircraft table and decodes
//! positions, `signal` makes the test signal. The message layer is `rusty_air_sdr_adsb`.

mod demod;
mod signal;
mod track;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_coherent;
#[cfg(test)]
mod tests_overlap;

use crate::ModeDef;
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeId, ModeInfo, Param, Receiver, Result, RxOutput, RxStatus,
};

pub use signal::{AdsbGen, GenOptions};

/// The ADS-B receiver.
pub struct AdsbReceiver {
    demod: demod::Demod,
    tracker: track::Tracker,
    decodes: u64,
    /// Stream time of the last good frame and of the input end, seconds.
    last_good: f64,
    now: f64,
    samples: u64,
    level_db: f32,
    snr_db: Option<f32>,
}

impl Default for AdsbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AdsbReceiver {
    pub fn new() -> Self {
        AdsbReceiver {
            demod: demod::Demod::new(),
            tracker: track::Tracker::default(),
            decodes: 0,
            last_good: -1e9,
            now: 0.0,
            samples: 0,
            level_db: -120.0,
            snr_db: None,
        }
    }
}

impl Receiver for AdsbReceiver {
    fn mode(&self) -> ModeId {
        crate::adsb::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let Self {
            demod,
            tracker,
            decodes,
            last_good,
            level_db,
            snr_db,
            ..
        } = self;
        let mut sink = |f: &demod::RawFrame| -> bool {
            let noise = f.noise.max(1e-9);
            let snr = 20.0 * (f.level / noise).max(1e-6).log10();
            let Some(d) = tracker.accept(
                &f.bytes[..(f.bits / 8) as usize],
                f.bits,
                f.time_s,
                f.fixed,
                snr,
            ) else {
                return false;
            };
            *decodes += 1;
            *last_good = f.time_s;
            *level_db = 20.0 * f.level.max(1e-9).log10();
            *snr_db = Some(match *snr_db {
                Some(s) => s + 0.2 * (snr - s),
                None => snr,
            });
            out.decodes.push(d);
            true
        };
        demod.feed(iq, &mut sink);
        self.samples += iq.len() as u64;
        self.now = self.samples as f64 / crate::adsb::RATE;
    }

    fn status(&self) -> RxStatus {
        let locked = self.now - self.last_good < 5.0;
        let noise_db = 20.0 * self.demod.noise().max(1e-9).log10();
        RxStatus {
            locked,
            level_db: if locked { self.level_db } else { noise_db },
            snr_db: if locked { self.snr_db } else { None },
            text: format!(
                "{} aircraft, {} preambles, {} frames",
                self.tracker.count_alive(self.now),
                self.demod.preambles,
                self.demod.good
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let (coherent, overlap) = (self.demod.coherent, self.demod.overlap);
        *self = Self::new();
        self.demod.coherent = coherent;
        self.demod.overlap = overlap;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "coherent",
                "Coherent slicer (weak signals)",
                self.demod.coherent,
            ),
            Param::bool(
                "overlap",
                "Separate two replies at the same time",
                self.demod.overlap,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let on = match value {
            "true" => true,
            "false" => false,
            _ => return Err(Error::Format(format!("{key}: \"{value}\""))),
        };
        match key {
            "coherent" => self.demod.coherent = on,
            "overlap" => self.demod.overlap = on,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}

pub const ID: ModeId = ModeId("adsb");
/// Complex input rate of the receiver and output rate of the generator.
pub const RATE: f64 = 2_000_000.0;

pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "ADS-B",
        group: "Aircraft Datalinks",
        blurb: "ADS-B / Mode S: aircraft on 1090 MHz",
        default_frequency: 1090.0e6,
        sample_rate: RATE,
        source_rate: 2_000_000.0,
        bandwidth: 2_000_000.0,
        band_center: 0.0,
        audio: false,
        keys: "adsb ads-b mode s aircraft planes 1090 transponder icao squawk",
    },
    receiver,
    generator: Some(generator),
}];

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(AdsbReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(AdsbGen::new(GenOptions::default()))
}
