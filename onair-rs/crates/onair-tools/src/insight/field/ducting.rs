// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! AIS ducting detector (port of `dect2/ais/ais_ducting.h`). VHF reaches a
//! little beyond the radio horizon, d = 4.12 (sqrt(h_rx) + sqrt(h_ship)) km.
//! In a tropospheric duct ships are heard two to ten times farther. This
//! learns the normal range of the station (the 90th percentile of the ship
//! distances, one sample per vessel per 10 minutes, outside ducting). An
//! event starts when `min_vessels` ships are heard beyond `factor` x that
//! range in `window_sec` (or two beyond twice it). It ends after `end_sec`
//! with none. Base stations, aids to navigation, SAR aircraft and the
//! long-range channels are left out. Pure logic, no clock.

use crate::insight::{bearing_deg, compass8, distance_km};
use std::collections::{BTreeMap, VecDeque};

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AisDuctEvent {
    /// False: the event ended.
    pub start: bool,
    pub t: f64,
    pub vessels: usize,
    pub farthest_km: f64,
    pub threshold_km: f64,
    pub normal_km: f64,
    pub bearing_deg: f64,
    pub far: (f64, f64),
    pub text: String,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FarVessel {
    pub mmsi: u32,
    pub km: f64,
    pub lat: f64,
    pub lon: f64,
    pub t: f64,
}

pub struct AisDucting {
    /// Receiver antenna height above the sea, m.
    pub antenna_m: f64,
    pub ship_m: f64,
    pub factor: f64,
    pub min_vessels: usize,
    pub window_sec: f64,
    pub end_sec: f64,
    pub max_km: f64,
    /// The learned range is used from this many samples.
    pub min_samples: usize,
    home: Option<(f64, f64)>,
    samples: VecDeque<f64>,
    learned_km: f64,
    cached_at: u64,
    added: u64,
    sampled: BTreeMap<u32, f64>,
    far: BTreeMap<u32, FarVessel>,
    active: bool,
    since: f64,
    last_far: f64,
    record: f64,
}

impl Default for AisDucting {
    fn default() -> Self {
        AisDucting {
            antenna_m: 10.0,
            ship_m: 25.0,
            factor: 1.5,
            min_vessels: 3,
            window_sec: 900.0,
            end_sec: 1800.0,
            max_km: 1500.0,
            min_samples: 200,
            home: None,
            samples: VecDeque::new(),
            learned_km: 0.0,
            cached_at: 0,
            added: 0,
            sampled: BTreeMap::new(),
            far: BTreeMap::new(),
            active: false,
            since: 0.0,
            last_far: 0.0,
            record: 0.0,
        }
    }
}

impl AisDucting {
    pub fn set_home(&mut self, home: Option<(f64, f64)>) {
        self.home = home;
    }
    pub fn has_home(&self) -> bool {
        self.home.is_some()
    }
    pub fn horizon_km(&self) -> f64 {
        4.12 * (self.antenna_m.max(0.0).sqrt() + self.ship_m.max(0.0).sqrt())
    }
    /// The normal range: learned (computed again every 50 new samples), but
    /// never under the radio horizon.
    pub fn normal_km(&mut self) -> f64 {
        if self.samples.len() < self.min_samples {
            return self.horizon_km();
        }
        if self.added != self.cached_at && (self.cached_at == 0 || self.added >= self.cached_at + 50) {
            let mut v: Vec<f64> = self.samples.iter().copied().collect();
            let k = v.len() * 9 / 10;
            let (_, m, _) = v.select_nth_unstable_by(k, f64::total_cmp);
            self.learned_km = *m;
            self.cached_at = self.added;
        }
        self.learned_km.max(self.horizon_km())
    }
    pub fn threshold_km(&mut self) -> f64 {
        self.factor * self.normal_km()
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn active_since(&self) -> f64 {
        self.since
    }
    pub fn record_km(&self) -> f64 {
        self.record
    }
    pub fn learned(&self) -> usize {
        self.samples.len()
    }

    /// Senders that say nothing about ducting: `cls` is "base", "aid" or
    /// "SAR", or the MMSI or the channel shows it.
    pub fn excluded(mmsi: u32, cls: &str, freq_hz: f64) -> bool {
        if matches!(cls, "base" | "aid" | "SAR") {
            return true;
        }
        // SAR aircraft, coast stations, aids, SART / MOB / EPIRB
        if mmsi / 1_000_000 == 111 || matches!(mmsi / 10_000_000, 0 | 99 | 97) {
            return true;
        }
        // channels 75 / 76: message 27 for satellites
        (freq_hz - 156.775e6).abs() < 5e3 || (freq_hz - 156.825e6).abs() < 5e3
    }

    /// A position report. An event start or end is appended to `out`.
    #[allow(clippy::too_many_arguments)]
    pub fn add(&mut self, t: f64, mmsi: u32, lat: f64, lon: f64, cls: &str, freq_hz: f64, out: &mut Vec<AisDuctEvent>) {
        let Some((hla, hlo)) = self.home else { return };
        if Self::excluded(mmsi, cls, freq_hz) || lat.abs() > 90.0 || lon.abs() > 180.0 || (lat == 0.0 && lon == 0.0) {
            return;
        }
        let km = distance_km(hla, hlo, lat, lon);
        if km > self.max_km {
            return;
        }
        let thr = self.threshold_km();
        if !self.active {
            // learning: one sample per vessel per 10 minutes, not while ducting
            let last = self.sampled.entry(mmsi).or_insert(f64::NEG_INFINITY);
            if t - *last >= 600.0 {
                *last = t;
                self.samples.push_back(km);
                self.added += 1;
                if self.samples.len() > 5000 {
                    self.samples.pop_front();
                }
            }
        }
        if km > thr {
            self.far.insert(mmsi, FarVessel { mmsi, km, lat, lon, t });
            self.record = self.record.max(km);
        }
        self.evaluate(t, out);
    }

    /// Call about once a minute, so that an event can end with no reports.
    pub fn tick(&mut self, t: f64, out: &mut Vec<AisDuctEvent>) {
        self.evaluate(t, out);
    }

    /// The far vessels of the window, farthest first.
    pub fn far_vessels(&self, now: f64) -> Vec<FarVessel> {
        let mut v: Vec<FarVessel> = self.far.values().filter(|f| now - f.t <= self.window_sec).copied().collect();
        v.sort_by(|a, b| b.km.total_cmp(&a.km));
        v
    }

    fn evaluate(&mut self, t: f64, out: &mut Vec<AisDuctEvent>) {
        let Some((hla, hlo)) = self.home else { return };
        let w = self.window_sec;
        self.far.retain(|_, f| t - f.t <= w);
        let (thr, nrm) = (self.threshold_km(), self.normal_km());
        let (mut n2, mut sx, mut sy) = (0, 0.0f64, 0.0f64);
        let mut top: Option<FarVessel> = None;
        for f in self.far.values() {
            if f.km > 2.0 * nrm {
                n2 += 1;
            }
            if top.is_none_or(|x| f.km > x.km) {
                top = Some(*f);
            }
            let b = bearing_deg(hla, hlo, f.lat, f.lon).to_radians();
            sx += b.sin();
            sy += b.cos();
        }
        let n = self.far.len();
        if n > 0 {
            self.last_far = t;
        }
        if !self.active && (n >= self.min_vessels || n2 >= 2) {
            self.active = true;
            self.since = t;
            let top = top.unwrap_or(FarVessel { mmsi: 0, km: 0.0, lat: 0.0, lon: 0.0, t });
            let mut b = sx.atan2(sy).to_degrees();
            if b < 0.0 {
                b += 360.0;
            }
            out.push(AisDuctEvent {
                start: true,
                t,
                vessels: n,
                farthest_km: top.km,
                threshold_km: thr,
                normal_km: nrm,
                bearing_deg: b,
                far: (top.lat, top.lon),
                text: format!(
                    "Tropospheric ducting: {n} ships heard beyond {thr:.0} km (normal {nrm:.0} km), farthest {:.0} km, towards {}",
                    top.km,
                    compass8(b)
                ),
            });
        } else if self.active && n == 0 && t - self.last_far >= self.end_sec - self.window_sec {
            self.active = false;
            out.push(AisDuctEvent {
                start: false,
                t,
                threshold_km: thr,
                normal_km: nrm,
                text: format!(
                    "Ducting over after {:.0} min: no ship beyond {thr:.0} km for {:.0} min",
                    (t - self.since) / 60.0,
                    self.end_sec / 60.0
                ),
                ..Default::default()
            });
        }
    }
}
