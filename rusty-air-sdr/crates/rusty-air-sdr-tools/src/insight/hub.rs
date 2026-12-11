// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The insight hub (port of `hub.h`): one place that feeds the analysers
//! from the decodes of this receiver and gives the findings back.
//!
//! The C++ hub reads the automation events ("aprs.packet",
//! "pager.message", "session.call"). Here the hub reads the fields of the
//! decodes: APRS ("from", "path"), pages ("ric" or "capcode",
//! "text"), FT8 / FT4 / JS8 ("message", "snr_db") and end-of-call rows
//! ("duration_s" with a talkgroup).

use super::{
    AntennaPattern, AprsHealth, BustedCalls, Insight, PagerPatterns, ScheduleWatch,
    TalkgroupChanges, TalkgroupHeatmap, TrunkLoad, WhoHearsMe, bearing_deg, distance_km,
    grid_to_lat_lon, talkgroup_of, valid_call, words,
};
use super::field::Field;
use rusty_air_sdr_core::Decode;
use std::collections::{BTreeMap, VecDeque};

/// The most findings kept in [`Hub::recent`].
pub const MAX_RECENT: usize = 500;

/// The amateur band of a dial frequency ("20m"); "" outside them.
pub fn ham_band(hz: f64) -> &'static str {
    const B: [(f64, f64, &str); 14] = [
        (1.8e6, 2.0e6, "160m"),
        (3.5e6, 4.0e6, "80m"),
        (5.3e6, 5.45e6, "60m"),
        (7.0e6, 7.3e6, "40m"),
        (10.1e6, 10.15e6, "30m"),
        (14.0e6, 14.35e6, "20m"),
        (18.068e6, 18.168e6, "17m"),
        (21.0e6, 21.45e6, "15m"),
        (24.89e6, 24.99e6, "12m"),
        (28.0e6, 29.7e6, "10m"),
        (50e6, 54e6, "6m"),
        (70e6, 70.5e6, "4m"),
        (144e6, 148e6, "2m"),
        (430e6, 440e6, "70cm"),
    ];
    B.iter().find(|b| hz >= b.0 && hz < b.1).map_or("", |b| b.2)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(n, _)| n == k)
        .map(|(_, v)| v.as_str())
}

fn yes(v: Option<&str>) -> bool {
    matches!(
        v.map(str::to_ascii_lowercase).as_deref(),
        Some("yes" | "true" | "1" | "on")
    )
}

/// The analysers and their findings.
#[derive(Default)]
pub struct Hub {
    pub hears: WhoHearsMe,
    pub pattern: AntennaPattern,
    pub calls: BustedCalls,
    pub aprs: AprsHealth,
    pub pager: PagerPatterns,
    pub heat: TalkgroupHeatmap,
    pub trunk: BTreeMap<String, TrunkLoad>,
    pub changes: TalkgroupChanges,
    pub sched: ScheduleWatch,
    /// The aviation, marine and IoT analysers.
    pub field: Field,
    pending: Vec<Insight>,
    recent: VecDeque<Insight>,
}

impl Hub {
    pub fn set_station(&mut self, call: &str, grid: &str, home: Option<(f64, f64)>) {
        self.hears.set_station(call, grid);
        self.hears.set_home(home);
        self.field.set_home(home);
    }

    pub fn set_tz_offset(&mut self, sec: i32) {
        self.heat.set_tz_offset(sec);
        self.field.set_tz_offset(sec);
    }

    /// One decode at `t` (Unix seconds), received on `rf_hz`. Decodes that
    /// no analyser knows are ignored.
    pub fn feed(&mut self, d: &Decode, t: f64, rf_hz: f64) {
        let mode = d.mode.0;
        if self.field.feed(d, t, rf_hz, &mut self.pending) {
            return;
        }
        if let (Some(from), Some(path)) = (field(d, "from"), field(d, "path"))
            && mode == "aprs"
        {
            let info = d
                .summary
                .split_once(':')
                .map_or(d.summary.as_str(), |x| x.1);
            self.aprs
                .add(t, from, path, info, d.position, &mut self.pending);
            return;
        }
        if let (Some(msg), Some(snr)) = (field(d, "message"), field(d, "snr_db")) {
            let rf = field(d, "rf_hz")
                .and_then(|x| x.parse().ok())
                .unwrap_or(rf_hz);
            let band = match ham_band(rf) {
                "" => format!("{:.3} MHz", rf / 1e6),
                b => b.to_string(),
            };
            self.on_ftx(t, &band, msg, snr.parse().unwrap_or(0.0));
            return;
        }
        let cap = field(d, "ric").or(field(d, "capcode"));
        if let (Some(cap), Some(text)) = (cap, field(d, "text")) {
            let proto = field(d, "protocol").unwrap_or(mode).to_ascii_uppercase();
            self.pager.add(
                t,
                &format!("{proto} {cap}"),
                &format!("{:.4} MHz", rf_hz / 1e6),
                text,
                &mut self.pending,
            );
            return;
        }
        if let Some(dur) = field(d, "duration_s").and_then(|x| x.parse::<f64>().ok()) {
            self.on_call(d, t, dur, rf_hz);
            return;
        }
        if (1e5..30e6).contains(&rf_hz) {
            // an HF / MF utility decode: its schedule per mode, station and frequency
            let st = field(d, "station").unwrap_or("");
            let name = if st.is_empty() {
                mode.to_string()
            } else {
                format!("{mode} {st}")
            };
            self.sched.decoded(t, &name, rf_hz);
        }
    }

    fn on_call(&mut self, d: &Decode, end: f64, dur: f64, rf_hz: f64) {
        if !(0.0..86400.0).contains(&dur) {
            return;
        }
        let tg = if let Some(tg) = field(d, "talkgroup").or(field(d, "tg")) {
            format!("TG {tg}")
        } else if field(d, "kind") == Some("group") {
            field(d, "destination")
                .map(|x| format!("TG {x}"))
                .unwrap_or_default()
        } else {
            talkgroup_of(field(d, "key").unwrap_or(""))
        };
        let sys = d.mode.0.to_ascii_uppercase();
        let start = end - dur;
        let chan = format!("{:.5}/{}", rf_hz / 1e6, field(d, "slot").unwrap_or(""));
        if self.trunk.len() < 100 || self.trunk.contains_key(&sys) {
            self.trunk
                .entry(sys.clone())
                .or_default()
                .add_call(start, end, &chan);
        }
        self.heat.mark_heard(start, end);
        if !tg.is_empty() {
            let k = format!("{sys} {tg}");
            self.heat.add_call(start, dur, &k, Some(&mut self.pending));
            let enc = yes(field(d, "encrypted"));
            self.changes
                .add_call(end, &k, enc, yes(field(d, "emergency")), &mut self.pending);
        }
    }

    /// An FT8 / FT4 / JS8 decode: who hears me, the antenna pattern, the
    /// call checks.
    pub fn on_ftx(&mut self, t: f64, band: &str, msg: &str, snr: f32) {
        let me = self.hears.add(t, band, msg, snr);
        let w = words(msg);
        let from = if w.len() >= 2 && w[0] == "CQ" {
            if w.len() >= 3 && !valid_call(&w[1]) {
                &w[2]
            } else {
                &w[1]
            }
        } else if w.len() >= 2 {
            &w[1]
        } else {
            ""
        };
        if !from.is_empty() && valid_call(from) {
            self.calls.add(from);
            if let (Some((hl, ho)), Some((la, lo))) = (
                self.hears.home(),
                self.hears.grid_of(from).and_then(grid_to_lat_lon),
            ) {
                self.pattern.add(
                    bearing_deg(hl, ho, la, lo),
                    distance_km(hl, ho, la, lo),
                    snr,
                );
            }
        }
        if me {
            for r in self.hears.list() {
                // the first time that a station is heard hearing you, per band
                if r.last_time != t || r.times != 1 {
                    continue;
                }
                let rep = r
                    .their_report
                    .map_or("no report".to_string(), |x| format!("{x} dB"));
                let mut text = format!("{} hears you on {}: {rep}", r.call, r.band);
                if let Some(km) = r.distance_km {
                    text += &format!(", {km:.0} km {}", super::compass8(r.bearing));
                }
                let mut i = Insight::new(
                    t,
                    "ham",
                    "heard_me",
                    0,
                    &format!("{}|{}", r.call, r.band),
                    text,
                );
                i.position = r.distance_km.and_then(|_| grid_to_lat_lon(&r.grid));
                self.pending.push(i);
            }
        }
    }

    /// About once a minute, with the frequencies the receivers are on.
    pub fn tick(&mut self, now: f64, tuned_hz: &[f64]) {
        self.aprs.tick(now, &mut self.pending);
        self.pager.tick(now, &mut self.pending);
        for (sys, t) in &mut self.trunk {
            t.tick(now, sys, &mut self.pending);
        }
        self.sched.tick(now, tuned_hz, &mut self.pending);
        self.field.tick(now, &mut self.pending);
    }

    /// A finding of another analyser: shown with the others.
    pub fn post(&mut self, i: Insight) {
        if self.pending.len() < 10_000 {
            self.pending.push(i);
        }
    }

    /// The findings since the last call; also kept in [`Hub::recent`].
    pub fn take(&mut self) -> Vec<Insight> {
        let v = std::mem::take(&mut self.pending);
        for i in &v {
            self.recent.push_back(i.clone());
            if self.recent.len() > MAX_RECENT {
                self.recent.pop_front();
            }
        }
        v
    }

    pub fn recent(&self) -> &VecDeque<Insight> {
        &self.recent
    }

    pub fn clear_recent(&mut self) {
        self.recent.clear();
    }
}
