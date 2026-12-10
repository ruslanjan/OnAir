// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Passive coherent location (port of `core/include/dect2/radar/passive.h`
//! and `core/src/radar/passive.cpp`): aircraft from the echoes of a
//! broadcast transmitter (FM, DVB-T) with two coherent channels, a
//! reference (antenna toward the transmitter) and a surveillance channel.
//! Chain: clutter and direct-path cancellation (ECA least squares or NLMS)
//! -> cross-ambiguity function (bistatic range x Doppler) -> 2-D CFAR ->
//! Kalman tracking -> range ellipses for a map. Textbook method
//! (Malanowski, "Signal Processing for Passive Bistatic Radar"; Colone et
//! al., ECA-B). A simulator with known targets is included: nothing here
//! needs hardware, and nothing has been run on a real radio.

mod dsp;
mod geo;
mod sim;
#[cfg(test)]
mod tests;
mod track;

pub use dsp::{cancel_eca, cancel_nlms, cfar_detect, cross_ambiguity};
pub use geo::{LatLon, bearing_deg, bistatic_ellipse, distance_m};
pub use sim::{
    PassiveSimConfig, PassiveSimSource, SimClutter, SimTarget, TwoChannel, TwoChannelFile, TwoFiles,
};
pub use track::{Track, Tracker, TrackerParams};

/// Complex samples, double precision.
pub type Cd = num_complex::Complex64;
/// The speed of light, m/s.
pub const C: f64 = 299_792_458.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CafParams {
    pub sample_rate: f64,
    pub carrier_hz: f64,
    /// Samples summed per slow-time sample.
    pub decim: usize,
    /// A power of two; the CPI is doppler_bins * decim samples.
    pub doppler_bins: usize,
    /// Delays 0 .. range_bins-1 samples.
    pub range_bins: usize,
}

impl Default for CafParams {
    fn default() -> Self {
        CafParams {
            sample_rate: 250e3,
            carrier_hz: 100e6,
            decim: 250,
            doppler_bins: 512,
            range_bins: 64,
        }
    }
}

impl CafParams {
    pub fn cpi_samples(&self) -> usize {
        self.decim * self.doppler_bins
    }
    /// Bistatic range per delay sample, m.
    pub fn range_step_m(&self) -> f64 {
        C / self.sample_rate
    }
    pub fn lambda(&self) -> f64 {
        C / self.carrier_hz
    }
    pub fn doppler_step_hz(&self) -> f64 {
        self.sample_rate / self.decim as f64 / self.doppler_bins as f64
    }
}

/// The range-Doppler map: power `[nd][nr]`, Doppler fft-shifted (row nd/2 is 0 Hz).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Caf {
    pub p: CafParams,
    pub nr: usize,
    pub nd: usize,
    pub pwr: Vec<f32>,
}

impl Caf {
    pub fn at(&self, d: usize, r: usize) -> f32 {
        self.pwr[d * self.nr + r]
    }
    pub fn range_m(&self, bin: f64) -> f64 {
        bin * self.p.range_step_m()
    }
    pub fn doppler_hz(&self, bin: f64) -> f64 {
        (bin - (self.nd / 2) as f64) * self.p.doppler_step_hz()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarParams {
    /// Per cell, for exponentially distributed noise power.
    pub pfa: f64,
    /// Cells each side, in both axes.
    pub guard: usize,
    pub train: usize,
    /// The cancelled zone and the direct-path residue are skipped.
    pub min_range_bin: usize,
    /// |Doppler| below this is clutter residue.
    pub zero_doppler_hz: f64,
}

impl Default for CfarParams {
    fn default() -> Self {
        CfarParams {
            pfa: 1e-6,
            guard: 2,
            train: 6,
            min_range_bin: 12,
            zero_doppler_hz: 6.0,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Detection {
    /// Bistatic range difference: transmitter-target-receiver minus the baseline, m.
    pub range_m: f64,
    pub doppler_hz: f64,
    pub snr_db: f64,
    pub r_bin: usize,
    pub d_bin: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RadarConfig {
    pub caf: CafParams,
    pub cfar: CfarParams,
    pub trk: TrackerParams,
    pub eca_taps: usize,
    pub use_nlms: bool,
}

impl Default for RadarConfig {
    fn default() -> Self {
        RadarConfig {
            caf: CafParams::default(),
            cfar: CfarParams::default(),
            trk: TrackerParams::default(),
            eca_taps: 12,
            use_nlms: false,
        }
    }
}

impl RadarConfig {
    /// The settings of the C++ window: a 1 kHz slow-time rate (+-500 Hz is
    /// +-750 m/s at 100 MHz), the CFAR skips the cancelled zone.
    pub fn for_rate(carrier_hz: f64, fs: f64, taps: usize, nlms: bool, pfa: f64) -> Self {
        let mut c = RadarConfig::default();
        c.caf.sample_rate = fs;
        c.caf.carrier_hz = carrier_hz;
        c.caf.decim = ((fs / 1000.0).round() as usize).max(1);
        c.eca_taps = taps;
        c.use_nlms = nlms;
        c.cfar.pfa = pfa;
        c.cfar.min_range_bin = taps;
        c
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct RadarResult {
    pub caf: Caf,
    pub dets: Vec<Detection>,
    pub cancel_db: f64,
    /// dB per Doppler bin: the strongest range cell beyond the cancelled
    /// zone (one waterfall line).
    pub doppler_row: Vec<f32>,
}

/// The whole chain.
#[derive(Debug, Clone)]
pub struct PassiveRadar {
    pub cfg: RadarConfig,
    trk: Tracker,
}

impl PassiveRadar {
    pub fn new(cfg: RadarConfig) -> Self {
        PassiveRadar {
            trk: Tracker::new(cfg.trk, cfg.caf.lambda()),
            cfg,
        }
    }

    /// One CPI: cancel, correlate, detect, track (dt = the CPI length when 0).
    pub fn process(&mut self, ref_: &[Cd], mut surv: Vec<Cd>, dt: f64) -> RadarResult {
        let cancel_db = if self.cfg.use_nlms {
            cancel_nlms(ref_, &mut surv, self.cfg.eca_taps, 0.5, 2)
        } else {
            cancel_eca(ref_, &mut surv, self.cfg.eca_taps)
        };
        let caf = cross_ambiguity(ref_, &surv, &self.cfg.caf);
        let dets = cfar_detect(&caf, &self.cfg.cfar);
        let dt = if dt > 0.0 {
            dt
        } else {
            self.cfg.caf.cpi_samples() as f64 / self.cfg.caf.sample_rate
        };
        self.trk.update(&dets, dt);
        let doppler_row = (0..caf.nd)
            .map(|d| {
                let m = (self.cfg.cfar.min_range_bin..caf.nr)
                    .map(|k| caf.at(d, k))
                    .fold(0.0f32, f32::max);
                dsp::db_of(f64::from(m)) as f32
            })
            .collect();
        RadarResult {
            caf,
            dets,
            cancel_db,
            doppler_row,
        }
    }

    pub fn tracker(&self) -> &Tracker {
        &self.trk
    }

    pub fn reset(&mut self) {
        self.trk.clear();
    }
}

/// The confirmed tracks as CSV (the Tracks table of the window).
pub fn tracks_csv(tracks: &[Track], lambda: f64) -> String {
    let mut o = String::from("track,range_km,rate_mps,doppler_hz,snr_db\n");
    for k in tracks.iter().filter(|k| k.confirmed) {
        o += &format!(
            "{},{:.1},{:+.0},{:+.1},{:.0}\n",
            k.id,
            k.r / 1e3,
            k.rdot,
            -k.rdot / lambda,
            k.snr_db
        );
    }
    o
}
