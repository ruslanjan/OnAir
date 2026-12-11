// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacons: which NCDXF/IARU International Beacon Project beacons, Australian Long Dashes and Russian single-letter
//! beacons can be heard, by band, with SNR, distance and bearing. Port of core/src/hfbeacon (receiver, analyser, list,
//! test signal). The receiver watches every listed beacon inside 80 % of a wide capture at once.

pub mod dsp;
pub mod list;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::common::{clean, fmt_f, from_maidenhead, hms, now_utc};
use dsp::{Analyzer, HfbTelemetry};
use list::{Kind, default_beacons};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use rusty_air_sdr_dsp::{Agc, Mixer, Resampler, Sideband, SsbDemod};

pub const ID: ModeId = ModeId("hf_beacons");
/// The receiver's input rate: a wide capture (1.92 MHz watched).
pub const RATE: f64 = 2_400_000.0;
/// The mode's default frequency: the span holds the 13.5277 MHz single-letter cluster and the NCDXF 14.100 MHz channel.
pub const DEFAULT_HZ: f64 = 14.0e6;
const AUDIO_RATE: f64 = 48_000.0;

/// The receiver of the mode.
pub struct HfbReceiver {
    an: Analyzer,
    rate: f64,
    centre: f64,
    started: bool,
    clock: bool,
    origin: Option<f64>,
    ppm: f64,
    clock_off: f64,
    locator: String,
    list_file: String,
    list_note: String,
    n_in: u64,
    next_pub: u64,
    next_table: u64,
    logged: Vec<bool>,
    tel: HfbTelemetry,
    decodes: u64,
    // listening: one beacon's channel in USB, the carrier at 700 Hz
    listen_khz: f64,
    mix: Mixer,
    rs: Resampler,
    ssb: SsbDemod,
    agc: Agc,
    buf: Vec<Complex32>,
    base: Vec<Complex32>,
    aud: Vec<f32>,
    listen_shift: f64,
}

impl Default for HfbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl HfbReceiver {
    pub fn new() -> HfbReceiver {
        Self::with_rate(RATE)
    }
    pub fn with_rate(rate: f64) -> HfbReceiver {
        let mut an = Analyzer::new();
        an.set_beacons(default_beacons());
        HfbReceiver {
            an,
            rate,
            centre: DEFAULT_HZ,
            started: false,
            clock: true,
            origin: None,
            ppm: 0.0,
            clock_off: 0.0,
            locator: String::new(),
            list_file: String::new(),
            list_note: String::new(),
            n_in: 0,
            next_pub: 0,
            next_table: 0,
            logged: Vec::new(),
            tel: HfbTelemetry::default(),
            decodes: 0,
            listen_khz: 0.0,
            mix: Mixer::new(rate, 0.0),
            rs: Resampler::new(rate, AUDIO_RATE),
            ssb: SsbDemod::new(AUDIO_RATE as f32, Sideband::Upper, 200.0, 2800.0),
            agc: Agc::audio(AUDIO_RATE as f32),
            buf: Vec::new(),
            base: Vec::new(),
            aud: Vec::new(),
            listen_shift: f64::NAN,
        }
    }
    /// The UTC second of the stream's first sample (None: the computer clock when the stream starts) and whether that
    /// clock is true UTC (NCDXF slots are judged only then: a recording without a time has none).
    pub fn set_origin(&mut self, origin: Option<f64>, clock_valid: bool) {
        self.origin = origin;
        self.clock = clock_valid;
        self.started = false;
    }
    pub fn analyzer(&self) -> &Analyzer {
        &self.an
    }
    pub fn telemetry(&self) -> &HfbTelemetry {
        &self.tel
    }

    fn restart(&mut self) {
        let origin = self
            .origin
            .unwrap_or_else(|| if self.clock { now_utc() } else { 0.0 });
        self.an
            .configure(self.rate, self.centre, origin, self.clock);
        self.an.set_ppm(self.ppm);
        self.an.set_clock_offset(self.clock_off);
        self.started = true;
        self.n_in = 0;
        self.next_pub = 0;
        self.next_table = 0;
    }

    fn publish(&mut self, out: &mut RxOutput) {
        self.tel = self.an.fill();
        let list = self.an.beacons();
        if self.logged.len() != self.tel.beacons.len() {
            self.logged = vec![false; self.tel.beacons.len()];
        }
        for (i, s) in self.tel.beacons.iter().enumerate() {
            let h = s.heard && s.conf == 2;
            if h && !self.logged[i] {
                let b = &list[i];
                let mut d = Decode::new(
                    ID,
                    format!(
                        "{} {:.1} kHz heard, {:.1} dB in 100 Hz",
                        b.name, b.khz, s.snr
                    ),
                )
                .field("beacon", &b.name)
                .field("kHz", format!("{:.1}", b.khz))
                .field("kind", b.kind.name())
                .field("SNR dB (100 Hz)", fmt_f(s.snr as f64, 1))
                .field("how", &s.note)
                .field("UTC", hms(s.last_heard));
                if b.kind == Kind::Ncdxf {
                    d = d.field("power steps", s.steps);
                }
                if s.dist_km.is_finite() {
                    d = d
                        .field("distance km", format!("{:.0}", s.dist_km))
                        .field("bearing", format!("{:.0}", s.bearing));
                }
                if b.uncertain {
                    d = d.field("note", "position or identity uncertain in the source");
                }
                out.decodes.push(d.at(b.lat, b.lon));
                self.decodes += 1;
            }
            self.logged[i] = h;
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let list = self.an.beacons();
        let mut rows = Vec::new();
        for (i, s) in self.tel.beacons.iter().enumerate() {
            if !s.in_span && s.last_heard <= 0.0 {
                continue;
            }
            let b = &list[i];
            rows.push(vec![
                b.name.clone(),
                format!("{:.1}", b.khz),
                b.kind.name().into(),
                if s.heard {
                    if s.conf == 2 { "yes" } else { "likely" }
                } else if s.conf == 1 {
                    "energy"
                } else {
                    ""
                }
                .into(),
                if s.heard {
                    fmt_f(s.snr as f64, 1)
                } else {
                    "-".into()
                },
                if b.kind == Kind::Ncdxf && s.heard {
                    s.steps.to_string()
                } else {
                    "".into()
                },
                fmt_f(s.best1h as f64, 1),
                fmt_f(s.best24h as f64, 1),
                if s.last_heard > 0.0 {
                    hms(s.last_heard)
                } else {
                    "-".into()
                },
                fmt_f(s.dist_km, 0),
                fmt_f(s.bearing, 0),
                s.note.clone(),
            ]);
        }
        out.tables.push(TableOut {
            key: "hfb-beacons".into(),
            title: "Beacons in the span".into(),
            columns: [
                "Beacon",
                "kHz",
                "Kind",
                "Heard",
                "SNR dB",
                "Steps",
                "Best 1 h",
                "Best 24 h",
                "Last (UTC)",
                "km",
                "Bearing",
                "Note",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        out.tables.push(TableOut {
            key: "hfb-bands".into(),
            title: "Bands".into(),
            columns: ["Band", "Listed", "In span", "Heard", "Farthest km"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .tel
                .bands
                .iter()
                .map(|b| {
                    vec![
                        b.name.into(),
                        b.total.to_string(),
                        b.in_span.to_string(),
                        b.heard.to_string(),
                        fmt_f(b.best_km, 0),
                    ]
                })
                .collect(),
        });
    }

    fn listen(&mut self, x: &[Complex32], out: &mut RxOutput) {
        if self.listen_khz <= 0.0 {
            return;
        }
        // the dial 700 Hz below the carrier: USB puts the carrier at 700 Hz
        let off = self.listen_khz * 1e3 - 700.0 - self.centre;
        if off.abs() >= 0.45 * self.rate {
            return;
        }
        if off != self.listen_shift {
            self.mix.set_shift(-off);
            self.listen_shift = off;
        }
        self.buf.clear();
        self.buf.extend(x.iter().map(|v| clean(*v)));
        self.mix.process_in_place(&mut self.buf);
        self.rs.process(&self.buf, &mut self.base);
        self.ssb.process(&self.base, &mut self.aud);
        self.agc.process_in_place(&mut self.aud);
        if !self.aud.is_empty() {
            out.audio = Some(AudioBlock {
                rate: AUDIO_RATE as u32,
                channels: 1,
                samples: std::mem::take(&mut self.aud),
            });
        }
    }
}

mod hfb_receiver;

pub use hfb_receiver::*;
