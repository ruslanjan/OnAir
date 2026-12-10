// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Meteor scatter: forward-scatter echoes of a fixed beacon (the GRAVES radar at 143.050 MHz, or any CW beacon) found
//! in a narrow spectrogram next to its line. Each ping is counted with its start, duration, peak over the background,
//! Doppler and drift; pings per hour and day with the annual showers, an echo waterfall, CSV lines. Port of
//! core/src/mscatter/mscatter_live.cpp, mscatter_dsp.cpp and mscatter_gen.cpp.

pub mod dsp;

#[cfg(test)]
mod tests;

use crate::util::{Rng, bar_chart, grid_image, now_utc, utc_text};
use dsp::{Counts, Detector, Front, RawPing, WF_COLS, WF_ROWS};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("meteor_scatter");
/// The receiver's input rate (decimated 4x to the 12 kHz work rate).
pub const RATE: f64 = 48_000.0;
const PINGS_MAX: usize = 500;

#[derive(Clone, Debug)]
pub struct Ping {
    pub id: u32,
    pub utc: i64,
    pub raw: RawPing,
}

pub struct MscatterRx {
    rate: f64,
    centre: Hz,
    threshold_db: f64,
    fft: usize,
    bandwidth: f64,
    front: Front,
    det: Detector,
    counts: Counts,
    pings: VecDeque<Ping>,
    next_id: u32,
    base_utc: Option<i64>,
    work: Vec<Complex32>,
    clean: Vec<Complex32>,
    since_out: u64,
    /// UTC of the first sample; None: the computer clock when the first block arrives.
    pub start_utc: Option<i64>,
}

impl MscatterRx {
    pub fn new(rate: f64) -> MscatterRx {
        let rate = if rate.is_finite() && rate >= 3000.0 {
            rate
        } else {
            RATE
        };
        let front = Front::new(rate, dsp::WORK_RATE);
        let det = Detector::new(front.work_rate(), dsp::FFT);
        MscatterRx {
            rate,
            centre: 143.050e6,
            threshold_db: 13.0,
            fft: dsp::FFT,
            bandwidth: dsp::WORK_RATE,
            front,
            det,
            counts: Counts::default(),
            pings: VecDeque::new(),
            next_id: 1,
            base_utc: None,
            work: Vec::new(),
            clean: Vec::new(),
            since_out: 0,
            start_utc: None,
        }
    }
    fn rebuild(&mut self) {
        self.front = Front::new(self.rate, self.bandwidth);
        self.det = Detector::new(self.front.work_rate(), self.fft);
        self.det.set_threshold_db(self.threshold_db);
        self.base_utc = None;
    }
    pub fn detector(&self) -> &Detector {
        &self.det
    }
    pub fn pings(&self) -> &VecDeque<Ping> {
        &self.pings
    }
    /// The pings as CSV, oldest first.
    pub fn csv(&self) -> String {
        let bh = self.centre + self.det.beacon_hz();
        let mut s = dsp::csv_header().to_string();
        for p in self.pings.iter().rev() {
            s += &dsp::csv_line(p.id, p.utc, &p.raw, bh);
        }
        s
    }

    fn report(&self, out: &mut RxOutput) {
        let d = &self.det;
        let now = self.base_utc.unwrap_or(0) + d.time_s().floor() as i64;
        let last_hour = self.pings.iter().take_while(|p| p.utc > now - 3600).count();
        let rate_h = last_hour as f64 * 3600.0 / d.time_s().clamp(300.0, 3600.0);
        out.tables.push(TableOut {
            key: "ms_stats".into(),
            title: "Meteor scatter".into(),
            columns: vec!["".into(), "".into()],
            rows: vec![
                vec![
                    "Beacon".into(),
                    if d.beacon_found() {
                        format!(
                            "{:+.1} Hz from the centre ({:.6} MHz), {:.1} dB over the noise in a bin, {:.1} dBFS",
                            d.beacon_hz(),
                            (self.centre + d.beacon_hz()) / 1e6,
                            d.beacon_snr_db(),
                            d.beacon_dbfs()
                        )
                    } else {
                        "not found".into()
                    },
                ],
                vec!["Pings".into(), self.next_id.saturating_sub(1).to_string()],
                vec!["Rate".into(), format!("{rate_h:.1} per hour")],
                vec!["Bursts rejected".into(), d.rejected().to_string()],
                vec![
                    "Echo now".into(),
                    if d.active() {
                        format!("{:.1} dB", d.active_snr())
                    } else {
                        "-".into()
                    },
                ],
                vec!["Noise".into(), format!("{:.1} dBFS per bin", d.noise_dbfs())],
                vec![
                    "Spectrogram".into(),
                    format!("{} bins of {:.2} Hz, threshold {:.0} dB", d.fft_size(), d.bin_hz(), d.threshold_db()),
                ],
            ],
        });
        out.tables.push(TableOut {
            key: "ms_pings".into(),
            title: "Pings (newest first)".into(),
            columns: [
                "Id",
                "Start (UTC)",
                "Duration s",
                "Peak dB",
                "Doppler Hz",
                "Drift Hz/s",
                "Type",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .pings
                .iter()
                .take(100)
                .map(|p| {
                    vec![
                        p.id.to_string(),
                        utc_text(p.utc),
                        format!("{:.2}", p.raw.dur_s),
                        format!("{:.1}", p.raw.peak_snr_db),
                        format!("{:+.1}", p.raw.doppler_hz),
                        format!("{:+.1}", p.raw.drift_hz_per_s),
                        if p.raw.kind == 1 {
                            "overdense"
                        } else {
                            "underdense"
                        }
                        .into(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "ms_showers".into(),
            title: "Meteor showers around today".into(),
            columns: ["Shower", "Peak in days", "ZHR", "Active", "Daytime"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: dsp::showers(now)
                .iter()
                .map(|s| {
                    vec![
                        s.name.into(),
                        format!("{:+}", s.peak_day_delta),
                        s.zhr.to_string(),
                        if s.active { "yes" } else { "" }.into(),
                        if s.daytime { "yes" } else { "" }.into(),
                    ]
                })
                .collect(),
        });
        let (hourly, daily, _, _) = self.counts.fill(now);
        let h: Vec<f64> = hourly.iter().map(|&v| v as f64).collect();
        if let Some(img) = bar_chart(
            "ms_hourly",
            "Pings per UTC hour, last 24 hours",
            &h,
            360,
            100,
        ) {
            out.images.push(img);
        }
        let dd: Vec<f64> = daily.iter().map(|&v| v as f64).collect();
        if let Some(img) = bar_chart("ms_daily", "Pings per UTC day, last 30 days", &dd, 360, 100) {
            out.images.push(img);
        }
        let (wf, _) = d.waterfall();
        // newest row at the top
        let mut v = Vec::with_capacity(WF_ROWS * WF_COLS);
        for r in (0..WF_ROWS).rev() {
            v.extend(wf[r * WF_COLS..(r + 1) * WF_COLS].iter().map(|&x| x as f32));
        }
        if let Some(img) = grid_image(
            "ms_waterfall",
            "Echoes around the beacon (+-500 Hz), 0.5 s per row, newest at the top, 0 .. 30 dB over the background",
            &v,
            WF_COLS,
            WF_ROWS,
            0.0,
            255.0,
        ) {
            out.images.push(img);
        }
    }
}

impl Receiver for MscatterRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let base = *self
            .base_utc
            .get_or_insert_with(|| self.start_utc.unwrap_or_else(now_utc));
        let src: &[Complex32] = if iq.iter().all(|v| v.re.is_finite() && v.im.is_finite()) {
            iq
        } else {
            self.clean.clear();
            self.clean.extend(iq.iter().map(|&v| {
                if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::default()
                }
            }));
            &self.clean
        };
        self.work.clear();
        self.front.process(src, &mut self.work);
        self.det.push(&self.work);
        for r in self.det.take() {
            let p = Ping {
                id: self.next_id,
                utc: base + r.start_s.floor() as i64,
                raw: r,
            };
            self.next_id += 1;
            self.counts.add(p.utc);
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "ping {:.2} s, {:.0} dB, {:+.0} Hz ({})",
                        p.raw.dur_s,
                        p.raw.peak_snr_db,
                        p.raw.doppler_hz,
                        if p.raw.kind == 1 {
                            "overdense"
                        } else {
                            "underdense"
                        }
                    ),
                )
                .field("id", p.id)
                .field("utc", utc_text(p.utc))
                .field("start_s", format!("{:.3}", p.raw.start_s))
                .field("duration_s", format!("{:.2}", p.raw.dur_s))
                .field("peak_db", format!("{:.1}", p.raw.peak_snr_db))
                .field("doppler_hz", format!("{:.1}", p.raw.doppler_hz))
                .field("drift_hz_s", format!("{:.1}", p.raw.drift_hz_per_s))
                .field(
                    "kind",
                    if p.raw.kind == 1 {
                        "overdense"
                    } else {
                        "underdense"
                    },
                ),
            );
            self.pings.push_front(p);
            while self.pings.len() > PINGS_MAX {
                self.pings.pop_back();
            }
        }
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        let d = &self.det;
        let n = self.next_id.saturating_sub(1);
        RxStatus {
            locked: d.beacon_found(),
            level_db: d.beacon_dbfs() as f32,
            snr_db: d.beacon_found().then_some(d.beacon_snr_db() as f32),
            text: if !d.beacon_found() {
                "Meteor scatter: looking for the beacon".into()
            } else {
                format!(
                    "Meteor scatter: beacon {:+.1} Hz, {:.1} dB, {} pings, {} bursts rejected",
                    d.beacon_hz(),
                    d.beacon_snr_db(),
                    n,
                    d.rejected()
                )
            },
            decodes: n as u64,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
        self.since_out = 0;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold_db",
                "Echo threshold over the background, dB",
                self.threshold_db,
                6.0,
                30.0,
            ),
            Param::choice(
                "fft",
                "Spectrogram size",
                &self.fft.to_string(),
                &["1024", "2048", "4096", "8192"],
            ),
            Param::float(
                "bandwidth_hz",
                "Analysis bandwidth, Hz",
                self.bandwidth,
                3000.0,
                48000.0,
            ),
            Param::bool("clear", "Clear the pings and counts", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "threshold_db" => {
                self.threshold_db = f().clamp(6.0, 30.0);
                self.det.set_threshold_db(self.threshold_db);
            }
            "fft" => {
                self.fft = dsp::clamp_fft(f() as usize);
                self.rebuild();
            }
            "bandwidth_hz" => {
                self.bandwidth = dsp::clamp_bandwidth_hz(f());
                self.rebuild();
            }
            "clear" if value == "true" => {
                self.pings.clear();
                self.counts.clear();
                self.next_id = 1;
            }
            _ => {}
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.centre = f;
        }
    }
}

// ---------------------------------------------------------------------------------------------- generator
/// A planned ping of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct TruePing {
    pub start_s: f64,
    pub dur_s: f64,
    pub doppler_hz: f64,
    pub peak_snr_db: f64,
    pub overdense: bool,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// Beacon over the noise in 100 Hz; None: no noise.
    pub snr_db: Option<f64>,
    /// Beacon offset from the centre.
    pub carrier_hz: f64,
    pub amp: f64,
    /// Mean gap between random pings; <= 0: none.
    pub mean_gap_s: f64,
    /// No ping before (the detector learns its background).
    pub first_s: f64,
    pub carrier_on: bool,
    /// A broadband burst every 20 s from 7 s on.
    pub interference: bool,
    pub seed: u64,
    /// Some: these pings instead of random ones.
    pub fixed: Option<Vec<TruePing>>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: RATE,
            snr_db: Some(40.0),
            carrier_hz: 420.0,
            amp: 0.3,
            mean_gap_s: 3.0,
            first_s: 4.0,
            carrier_on: true,
            interference: false,
            seed: 1,
            fixed: None,
        }
    }
}

struct Echo {
    start: i64,
    end: i64,
    amp: f64,
    lp: f64,
    tau: f64,
    d0: f64,
    drift: f64,
    ph: f64,
}

mod gen_impl;

pub use gen_impl::*;
