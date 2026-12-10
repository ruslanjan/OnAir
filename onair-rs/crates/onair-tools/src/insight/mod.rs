// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Insights: findings from the decodes of this receiver. Port of
//! `core/include/dect2/insight/*.h` (the ham, APRS, pager, voice and HF
//! utility analysers and the hub that feeds them) and of the field
//! analysers (`field`: aviation, marine and IoT).
//!
//! Everything works on what this receiver decoded. Nothing goes to the
//! internet. Voice findings are per talkgroup or system, never per radio.
//! Nothing is decrypted.

mod aprs;
pub mod field;
mod ham;
mod hub;
mod pager;
mod schedule;
mod trunk;
mod voice;

#[cfg(test)]
mod tests;

pub use aprs::{
    AprsDigiHealth, AprsHealth, AprsHealthLimits, AprsStationHealth, path_problem, used_digis,
};
pub use ham::{
    AntennaPattern, BustVerdict, BustedCalls, HeardMe, PatternSector, WhoHearsMe, parse_report,
    valid_call, words,
};
pub use hub::{Hub, MAX_RECENT, ham_band};
pub use pager::{PagerAutoInfo, PagerLimits, PagerPatterns};
pub use schedule::{Learned, ScheduleLimits, ScheduleWatch};
pub use trunk::{TalkgroupChanges, TrunkHour, TrunkLoad, erlang_b, offered_from_carried};
pub use voice::{TalkgroupHeatmap, talkgroup_of, week_hour, weekday_name};

use serde::{Deserialize, Serialize};

/// One finding: an alert or a change worth a look.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Insight {
    /// Unix seconds (the time of the event).
    pub time: f64,
    /// "ham", "voice", "pager", "hfutil", "aviation", "marine", "iot".
    pub area: String,
    /// "heard_me", "aprs_flood", "pager_auto"...
    pub kind: String,
    /// 0 information, 1 warning, 2 alarm.
    pub severity: u8,
    /// What it is about (a call sign, a talkgroup, a channel).
    pub key: String,
    /// One line for the list.
    pub text: String,
    pub position: Option<(f64, f64)>,
}

impl Insight {
    pub(crate) fn new(
        t: f64,
        area: &str,
        kind: &str,
        severity: u8,
        key: &str,
        text: String,
    ) -> Self {
        Insight {
            time: t,
            area: area.into(),
            kind: kind.into(),
            severity,
            key: key.into(),
            text,
            position: None,
        }
    }
}

const EARTH_KM: f64 = 6371.0;

/// Great-circle distance, km.
pub fn distance_km(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (dl, dn) = ((lat2 - lat1).to_radians(), (lon2 - lon1).to_radians());
    let a = (dl / 2.0).sin().powi(2)
        + lat1.to_radians().cos() * lat2.to_radians().cos() * (dn / 2.0).sin().powi(2);
    2.0 * EARTH_KM * a.sqrt().min(1.0).asin()
}

/// Initial bearing from point 1 to point 2, degrees 0 .. 360.
pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2, dn) = (
        lat1.to_radians(),
        lat2.to_radians(),
        (lon2 - lon1).to_radians(),
    );
    let y = dn.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dn.cos();
    let b = y.atan2(x).to_degrees();
    if b < 0.0 { b + 360.0 } else { b }
}

/// The middle of a 4- or 6-character Maidenhead locator.
pub fn grid_to_lat_lon(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    if (b.len() != 4 && b.len() != 6) || g.eq_ignore_ascii_case("RR73") {
        return None;
    }
    let a0 = i32::from(b[0].to_ascii_uppercase()) - i32::from(b'A');
    let a1 = i32::from(b[1].to_ascii_uppercase()) - i32::from(b'A');
    if !(0..=17).contains(&a0)
        || !(0..=17).contains(&a1)
        || !b[2].is_ascii_digit()
        || !b[3].is_ascii_digit()
    {
        return None;
    }
    let mut lon = -180.0 + f64::from(a0) * 20.0 + f64::from(b[2] - b'0') * 2.0;
    let mut lat = -90.0 + f64::from(a1) * 10.0 + f64::from(b[3] - b'0');
    if b.len() == 6 {
        let c = i32::from(b[4].to_ascii_lowercase()) - i32::from(b'a');
        let d = i32::from(b[5].to_ascii_lowercase()) - i32::from(b'a');
        if !(0..=23).contains(&c) || !(0..=23).contains(&d) {
            return None;
        }
        lon += f64::from(c) * (2.0 / 24.0) + 1.0 / 24.0;
        lat += f64::from(d) * (1.0 / 24.0) + 0.5 / 24.0;
    } else {
        lon += 1.0;
        lat += 0.5;
    }
    Some((lat, lon))
}

/// "NE" for 45 degrees: 8 compass points.
pub fn compass8(brg: f64) -> &'static str {
    const N: [&str; 8] = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    let i = (((brg + 22.5 + 360.0) % 360.0) / 45.0).floor() as usize;
    N[i & 7]
}

/// A duration as "40 s", "15 min" or "2.5 h".
pub fn dur_text(s: f64) -> String {
    if s < 120.0 {
        format!("{s:.0} s")
    } else if s < 7200.0 {
        format!("{:.0} min", s / 60.0)
    } else {
        format!("{:.1} h", s / 3600.0)
    }
}

/// The upper median (as `std::nth_element` at n/2 gives); 0 when empty.
pub(crate) fn median<'a>(it: impl IntoIterator<Item = &'a f64>) -> f64 {
    let mut v: Vec<f64> = it.into_iter().copied().collect();
    if v.is_empty() {
        return 0.0;
    }
    let k = v.len() / 2;
    let (_, m, _) = v.select_nth_unstable_by(k, f64::total_cmp);
    *m
}
