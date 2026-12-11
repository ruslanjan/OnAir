// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position (network): several stations time the same sferic; a server collects the time-stamped
//! detections and finds the strike by time difference of arrival. Port of core/src/sferics/ltpos_*.cpp.
//!
//! The receiver is one station: it times the leading edge of every sferic on its sample clock, disciplines that
//! clock against the best source it has (the computer's clock here; GPS / GNSS / common-view marks through
//! [`core::StationCore::add_mark`]), optionally tracks a VLF MSK reference for common view, and reports each sferic
//! with its UTC time and error. The server side (packets with HMAC-SHA256, replay guard, common-view alignment,
//! matching, the TDOA solver with its error ellipse) is here as pure code and tested with simulated stations; the
//! UDP transport between stations is not ported (see the README).

pub mod core;
pub mod net;
pub mod sim;
pub mod solve;
pub mod time;

#[cfg(test)]
mod tests;

use self::core::{StationCfg, StationCore, builtin_refs, ref_by_id};
use crate::util::utc_ns_text;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::time::{SystemTime, UNIX_EPOCH};
use time::{TimeSrc, fine_timing};

pub const ID: ModeId = ModeId("lightning_position_network");
/// The receiver's input rate (10 us timing needs 100 kHz or more).
pub const RATE: f64 = 500_000.0;
const RECENT_MAX: usize = 100;

fn wall_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos().min(i64::MAX as u128) as i64)
        .unwrap_or(0)
}

#[derive(Clone, Debug)]
struct Settings {
    threshold_db: f64,
    sys_kind: i32,
    sys_sigma_us: f64,
    ref_id: i32,
    lat: f64,
    lon: f64,
    pos_set: bool,
}

#[derive(Clone, Debug)]
struct Row {
    time_s: f64,
    utc_ns: i64,
    sigma_us: f64,
    peak_db: f32,
    width_us: f32,
    rise_us: f32,
    src: TimeSrc,
}

pub struct LtposRx {
    rate: f64,
    centre: Hz,
    s: Settings,
    core: StationCore,
    recent: VecDeque<Row>,
    since_out: u64,
    /// The time of each block for the system clock mark; None uses the wall clock.
    pub clock: Option<fn() -> i64>,
}

impl LtposRx {
    pub fn new(rate: f64) -> LtposRx {
        let rate = if rate.is_finite() && rate >= 10_000.0 {
            rate
        } else {
            RATE
        };
        let s = Settings {
            threshold_db: 12.0,
            sys_kind: 1,
            sys_sigma_us: 0.0,
            ref_id: 0,
            lat: 0.0,
            lon: 0.0,
            pos_set: false,
        };
        let mut r = LtposRx {
            rate,
            centre: 0.0,
            core: StationCore::new(rate, StationCfg::default()),
            s,
            recent: VecDeque::new(),
            since_out: 0,
            clock: None,
        };
        r.rebuild();
        r
    }

    fn rebuild(&mut self) {
        let mut c = StationCfg {
            threshold_db: self.s.threshold_db,
            sys_kind: self.s.sys_kind,
            sys_sigma_us: self.s.sys_sigma_us,
            ..Default::default()
        };
        if self.s.ref_id > 0
            && let Some(r) = ref_by_id(self.s.ref_id)
        {
            let off = r.freq_hz - self.centre;
            if off.abs() < self.rate * 0.45 {
                c.ref_on = true;
                c.ref_offset_hz = off;
                c.reference = r;
            }
        }
        self.core = StationCore::new(self.rate, c);
    }

    pub fn core(&self) -> &StationCore {
        &self.core
    }
    pub fn core_mut(&mut self) -> &mut StationCore {
        &mut self.core
    }

    fn report(&self, out: &mut RxOutput) {
        let (src, sg, ppm, pps) = self.core.active_source();
        let mut rows = vec![
            vec!["Sferics timed".into(), self.core.pulse_count().to_string()],
            vec![
                "Noise floor".into(),
                if self.core.pulses().floor_valid() {
                    format!("{:.1} dBFS", self.core.pulses().floor_db())
                } else {
                    "measuring".into()
                },
            ],
            vec!["Threshold".into(), format!("{:.0} dB", self.s.threshold_db)],
            vec!["Clock".into(), src.name().into()],
            vec![
                "Clock error (1 sigma)".into(),
                if sg >= 0.0 {
                    format!("{:.3} us", sg / 1e3)
                } else {
                    "-".into()
                },
            ],
            vec![
                "Radio clock rate".into(),
                format!("{ppm:+.2} +- {pps:.2} ppm"),
            ],
            vec![
                "Good enough for a fix".into(),
                if fine_timing(src, sg) { "yes" } else { "no" }.into(),
            ],
            vec![
                "Station position".into(),
                if self.s.pos_set {
                    format!("{:.5}, {:.5}", self.s.lat, self.s.lon)
                } else {
                    "not set".into()
                },
            ],
        ];
        let c = self.core.cfg();
        if c.ref_on {
            let m = self.core.ref_timer();
            rows.push(vec![
                "Common-view reference".into(),
                format!(
                    "{}: {}, {:.1} dB, {:.2} us, {:+.3} Hz",
                    c.reference.name,
                    if m.locked() { "locked" } else { "searching" },
                    m.last_snr_db(),
                    m.last_sigma_s() * 1e6,
                    m.freq_err_hz()
                ),
            ]);
        } else if self.s.ref_id > 0 {
            rows.push(vec![
                "Common-view reference".into(),
                "outside the capture at this tuning".into(),
            ]);
        }
        out.tables.push(TableOut {
            key: "ltpos_station".into(),
            title: "Lightning position: this station".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "ltpos_sources".into(),
            title: "Timing sources".into(),
            columns: vec!["Source".into(), "Error now".into(), "Fine".into()],
            rows: TimeSrc::RANKED
                .iter()
                .map(|&s| {
                    let v = self.core.source_sigma_ns(s);
                    vec![
                        s.name().into(),
                        v.map(|v| format!("{:.3} us", v / 1e3))
                            .unwrap_or_else(|| "not available".into()),
                        if s.fine_capable() { "can be" } else { "no" }.into(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "ltpos_sferics".into(),
            title: "Sferics timed here (newest first)".into(),
            columns: [
                "Time (UTC)",
                "Signal s",
                "Error us",
                "Peak dB",
                "Width us",
                "Rise us",
                "Clock",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .recent
                .iter()
                .rev()
                .map(|r| {
                    vec![
                        utc_ns_text(r.utc_ns),
                        format!("{:.6}", r.time_s),
                        format!("{:.3}", r.sigma_us),
                        format!("{:.1}", r.peak_db),
                        format!("{:.0}", r.width_us),
                        format!("{:.1}", r.rise_us),
                        r.src.name().into(),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for LtposRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let now = self.clock.map(|f| f()).unwrap_or_else(wall_ns);
        self.core.feed(iq, now);
        let (dets, src, _) = self.core.take_detections_full();
        for (d, t, p) in dets {
            let row = Row {
                time_s: t,
                utc_ns: d.utc_ns,
                sigma_us: d.sigma_ns / 1e3,
                peak_db: d.peak_db,
                width_us: d.width_us,
                rise_us: d.rise_us,
                src,
            };
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "sferic {:.1} dB, {} +- {:.3} us ({})",
                        d.peak_db,
                        utc_ns_text(d.utc_ns),
                        row.sigma_us,
                        src.name()
                    ),
                )
                .field("time_s", format!("{t:.7}"))
                .field("utc_ns", d.utc_ns)
                .field("sigma_us", format!("{:.3}", row.sigma_us))
                .field("peak_db", format!("{:.1}", d.peak_db))
                .field("width_us", format!("{:.0}", d.width_us))
                .field("rise_us", format!("{:.1}", d.rise_us))
                .field("freq_hz", format!("{:.0}", p.freq_hz))
                .field("clock", src.name()),
            );
            self.recent.push_back(row);
            while self.recent.len() > RECENT_MAX {
                self.recent.pop_front();
            }
        }
        // a reference reading goes to the server over the network (not ported); keep only the latest
        let _ = self.core.take_ref();
        self.since_out += iq.len() as u64;
        if self.since_out as f64 >= self.rate {
            self.since_out = 0;
            self.report(out);
        }
    }

    fn status(&self) -> RxStatus {
        let p = self.core.pulses();
        let (src, sg, _, _) = self.core.active_source();
        let text = if p.samples() == 0 {
            "Lightning position: waiting for samples".into()
        } else if !p.floor_valid() {
            "Lightning position: measuring the noise floor".into()
        } else {
            format!(
                "Lightning position: {} sferics timed, clock {}, {:.3} us",
                self.core.pulse_count(),
                src.name(),
                sg.max(0.0) / 1e3
            )
        };
        RxStatus {
            locked: p.floor_valid(),
            level_db: p.floor_db() as f32,
            snr_db: (self.core.pulse_count() > 0).then(|| self.core.last_peak_db()),
            text,
            decodes: self.core.pulse_count(),
        }
    }

    fn reset(&mut self) {
        self.rebuild();
        self.recent.clear();
        self.since_out = 0;
    }

    fn params(&self) -> Vec<Param> {
        let mut refs = vec!["0 none".to_string()];
        refs.extend(
            builtin_refs()
                .iter()
                .map(|r| format!("{} {}", r.id, r.name)),
        );
        let refs_s: Vec<&str> = refs.iter().map(|s| s.as_str()).collect();
        let cur = refs
            .iter()
            .find(|r| r.split(' ').next() == Some(&self.s.ref_id.to_string()))
            .cloned()
            .unwrap_or_else(|| refs[0].clone());
        vec![
            Param::float(
                "threshold_db",
                "Threshold over the noise floor, dB",
                self.s.threshold_db,
                6.0,
                30.0,
            ),
            Param::choice(
                "clock",
                "The computer's clock",
                ["not synchronised", "NTP", "PTP"][self.s.sys_kind.clamp(0, 2) as usize],
                &["not synchronised", "NTP", "PTP"],
            ),
            Param::float(
                "clock_sigma_us",
                "Its error, us (0: typical)",
                self.s.sys_sigma_us,
                0.0,
                1e6,
            ),
            Param::choice("reference", "Common-view reference", &cur, &refs_s),
            Param::float("lat", "Station latitude", self.s.lat, -90.0, 90.0),
            Param::float("lon", "Station longitude", self.s.lon, -180.0, 180.0),
            Param::bool("position_set", "Station position set", self.s.pos_set),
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
                self.s.threshold_db = f().clamp(6.0, 30.0);
                self.rebuild();
            }
            "clock" => {
                self.s.sys_kind = match value {
                    "NTP" => 1,
                    "PTP" => 2,
                    _ => 0,
                };
                self.rebuild();
            }
            "clock_sigma_us" => {
                self.s.sys_sigma_us = f().clamp(0.0, 1e6);
                self.rebuild();
            }
            "reference" => {
                self.s.ref_id = value
                    .split(' ')
                    .next()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(0);
                self.rebuild();
            }
            "lat" => self.s.lat = f().clamp(-90.0, 90.0),
            "lon" => self.s.lon = f().clamp(-180.0, 180.0),
            "position_set" => self.s.pos_set = value == "true",
            _ => {}
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f != self.centre {
            self.centre = f;
            if self.s.ref_id > 0 {
                self.rebuild();
            }
        }
    }
}
