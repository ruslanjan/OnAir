// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tracks: the positions in the decodes, grouped per object (aircraft,
//! ship, station, sonde) with a bounded history, the altitude, the course
//! and the speed (as reported, or derived from two fixes). Replaces the
//! track list of `core/src/track` and the marker lists of
//! `core/src/geo/maplayers.cpp` with one generic store: every mode that puts
//! a position in `Decode::position` shows on the map.

use crate::kin::{self, DerivedKin, KinFix, KinOptions};
use rusty_air_sdr_core::Decode;
use std::collections::{HashMap, VecDeque};
use std::time::{SystemTime, UNIX_EPOCH};

/// The fields that name an object, in order of preference.
pub const ID_FIELDS: &[&str] = &[
    "icao",
    "hex",
    "mmsi",
    "address",
    "serial",
    "callsign",
    "registration",
    "reg",
    "flight",
    "name",
    "id",
    "src",
    "from",
    "source",
];

/// One point of a track.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPoint {
    /// Unix seconds.
    pub t: f64,
    pub lat: f64,
    pub lon: f64,
    /// Altitude, metres, when the decode gave one.
    pub alt_m: Option<f64>,
}

/// The track of one object.
#[derive(Debug, Clone)]
pub struct Track {
    /// "mode:id", unique in the store.
    pub key: String,
    pub mode: String,
    /// The object's name or number (the id field), or the summary.
    pub label: String,
    /// The last decode's one-line summary.
    pub summary: String,
    /// Oldest first, at most [`TrackOptions::max_points`].
    pub points: VecDeque<TrackPoint>,
    /// Course over ground, degrees, as reported by the decode.
    pub course_deg: Option<f64>,
    /// Speed, knots, as reported by the decode.
    pub speed_kt: Option<f64>,
    /// Kinematics derived from the fixes (when nothing was reported).
    pub derived: DerivedKin,
    /// Decodes that updated the track.
    pub count: u64,
}

impl Track {
    /// The newest point.
    pub fn last(&self) -> Option<&TrackPoint> {
        self.points.back()
    }

    /// The course to show: reported first, else derived (when good).
    pub fn course(&self) -> Option<f64> {
        self.course_deg
            .or((self.derived.ok && self.derived.track_ok).then_some(self.derived.track_deg))
    }

    /// The speed to show, knots: reported first, else derived.
    pub fn speed(&self) -> Option<f64> {
        self.speed_kt
            .or(self.derived.ok.then_some(self.derived.gs_kt))
    }
}

/// Limits of the store.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackOptions {
    /// Most objects kept; the one heard longest ago goes first.
    pub max_tracks: usize,
    /// Most points per track; the oldest go first.
    pub max_points: usize,
    /// A point closer than this to the last one only updates the last one,
    /// metres; so does a point up to ten times as far that comes sooner than
    /// `min_gap_sec`.
    pub min_move_m: f64,
    pub min_gap_sec: f64,
}

impl Default for TrackOptions {
    fn default() -> Self {
        TrackOptions {
            max_tracks: 5000,
            max_points: 500,
            min_move_m: 5.0,
            min_gap_sec: 30.0,
        }
    }
}

/// Unix seconds of a time (0 before 1970).
pub fn unix(t: SystemTime) -> f64 {
    t.duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(n, _)| n.eq_ignore_ascii_case(k))
        .map(|(_, v)| v.trim())
        .filter(|v| !v.is_empty())
}

fn num(d: &Decode, k: &str) -> Option<f64> {
    let v = field(d, k)?;
    // "35000 ft", "12.5": the first number
    let end = v
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .unwrap_or(v.len());
    v[..end].parse::<f64>().ok().filter(|x| x.is_finite())
}

/// The object a decode is about ("ais:244123456"), from [`ID_FIELDS`].
/// None when the decode names no object.
pub fn object_key(d: &Decode) -> Option<(String, String)> {
    ID_FIELDS.iter().find_map(|k| {
        field(d, k).map(|v| {
            let v: String = v.chars().take(48).collect();
            (format!("{}:{}", d.mode.0, v.to_uppercase()), v)
        })
    })
}

/// Altitude in metres from the usual field names.
pub fn altitude_m(d: &Decode) -> Option<f64> {
    const M: &[(&str, f64)] = &[
        ("alt_m", 1.0),
        ("altitude_m", 1.0),
        ("altitude_baro_m", 1.0),
        ("altitude_geo_m", 1.0),
        ("alt_ft", kin::FT),
        ("altitude_ft", kin::FT),
        ("geo_altitude_ft", kin::FT),
        ("alt_km", 1000.0),
        ("altitude_km", 1000.0),
        ("altitude", kin::FT),
    ];
    M.iter().find_map(|(k, s)| num(d, k).map(|v| v * s))
}

/// Course over ground, degrees, from the usual field names.
pub fn course_deg(d: &Decode) -> Option<f64> {
    [
        "track_deg",
        "course_deg",
        "cog_deg",
        "cog",
        "course",
        "track",
        "heading_deg",
    ]
    .iter()
    .find_map(|k| num(d, k))
    .filter(|v| (0.0..=360.0).contains(v))
}

/// Speed, knots, from the usual field names.
pub fn speed_kt(d: &Decode) -> Option<f64> {
    const S: &[(&str, f64)] = &[
        ("speed_kt", 1.0),
        ("speed_kn", 1.0),
        ("sog_kn", 1.0),
        ("speed_kmh", 1.0 / 1.852),
        ("speed_ms", 1.0 / kin::KT),
        ("speed_mps", 1.0 / kin::KT),
        ("hspeed_ms", 1.0 / kin::KT),
    ];
    S.iter()
        .find_map(|(k, s)| num(d, k).map(|v| v * s))
        .filter(|v| *v >= 0.0)
}

/// The tracks of all objects, newest decodes first in [`TrackStore::sorted`].
#[derive(Debug, Default)]
pub struct TrackStore {
    pub opt: TrackOptions,
    tracks: HashMap<String, Track>,
    /// Decodes with a position but no object name: the last few, as points.
    pub loose: VecDeque<(String, TrackPoint, String)>,
}

/// Most loose points kept.
pub const MAX_LOOSE: usize = 2000;

impl TrackStore {
    pub fn new(opt: TrackOptions) -> Self {
        TrackStore {
            opt,
            ..TrackStore::default()
        }
    }

    pub fn len(&self) -> usize {
        self.tracks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.tracks.is_empty()
    }

    pub fn get(&self, key: &str) -> Option<&Track> {
        self.tracks.get(key)
    }

    pub fn tracks(&self) -> impl Iterator<Item = &Track> {
        self.tracks.values()
    }

    /// The tracks, last heard first.
    pub fn sorted(&self) -> Vec<&Track> {
        let mut v: Vec<&Track> = self.tracks.values().collect();
        v.sort_by(|a, b| {
            let t = |x: &Track| x.last().map_or(0.0, |p| p.t);
            t(b).total_cmp(&t(a)).then_with(|| a.key.cmp(&b.key))
        });
        v
    }

    pub fn clear(&mut self) {
        self.tracks.clear();
        self.loose.clear();
    }

    /// Take one decode. True when it had a position.
    pub fn feed(&mut self, d: &Decode) -> bool {
        let Some((lat, lon)) = d.position else {
            return false;
        };
        if !(lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0) {
            return false;
        }
        let p = TrackPoint {
            t: unix(d.time),
            lat,
            lon,
            alt_m: altitude_m(d),
        };
        let Some((key, label)) = object_key(d) else {
            if self.loose.len() >= MAX_LOOSE {
                self.loose.pop_front();
            }
            self.loose
                .push_back((d.mode.0.to_owned(), p, d.summary.chars().take(80).collect()));
            return true;
        };
        if !self.tracks.contains_key(&key) && self.tracks.len() >= self.opt.max_tracks.max(1) {
            self.evict_oldest();
        }
        let opt = self.opt;
        let t = self.tracks.entry(key.clone()).or_insert_with(|| Track {
            key,
            mode: d.mode.0.to_owned(),
            label,
            summary: String::new(),
            points: VecDeque::new(),
            course_deg: None,
            speed_kt: None,
            derived: DerivedKin::default(),
            count: 0,
        });
        t.count += 1;
        t.summary = d.summary.chars().take(120).collect();
        t.course_deg = course_deg(d);
        t.speed_kt = speed_kt(d);
        // the same spot again, or a small move soon after: update the last point
        let replace = t.points.back().is_some_and(|q| {
            let m = crate::locator::great_circle(q.lat, q.lon, p.lat, p.lon).0 * 1000.0;
            m < opt.min_move_m || (p.t - q.t < opt.min_gap_sec && m < 10.0 * opt.min_move_m)
        });
        if replace {
            t.points.pop_back();
        }
        t.points.push_back(p);
        while t.points.len() > opt.max_points.max(1) {
            t.points.pop_front();
        }
        let fixes: Vec<KinFix> = t
            .points
            .iter()
            .rev()
            .take(9)
            .rev()
            .map(|q| KinFix {
                alt_ft: q.alt_m.map(|a| a / kin::FT),
                ..KinFix::new(q.lat, q.lon, q.t)
            })
            .collect();
        t.derived = kin::derive_from_track(&fixes, &KinOptions::default());
        true
    }

    fn evict_oldest(&mut self) {
        let old = self
            .tracks
            .values()
            .min_by(|a, b| {
                let t = |x: &Track| x.last().map_or(0.0, |p| p.t);
                t(a).total_cmp(&t(b))
            })
            .map(|t| t.key.clone());
        if let Some(k) = old {
            self.tracks.remove(&k);
        }
    }

    /// Remove the tracks and loose points last heard before `now - max_age`.
    pub fn purge(&mut self, now: f64, max_age_sec: f64) {
        let limit = now - max_age_sec;
        self.tracks
            .retain(|_, t| t.last().is_some_and(|p| p.t >= limit));
        self.loose.retain(|(_, p, _)| p.t >= limit);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::ModeId;
    use std::time::Duration;

    fn dec(mode: &'static str, id: &str, lat: f64, lon: f64, t: f64) -> Decode {
        let mut d = Decode::new(ModeId(mode), format!("{id} here")).at(lat, lon);
        d.time = UNIX_EPOCH + Duration::from_secs_f64(t);
        if !id.is_empty() {
            d = d.field("mmsi", id);
        }
        d
    }

    #[test]
    fn groups_by_object_and_derives_speed() {
        let mut s = TrackStore::default();
        for i in 0..10 {
            // 0.01 degree of latitude a minute: 1112 m/min = 36 kt north
            assert!(s.feed(&dec(
                "ais",
                "244123456",
                50.0 + 0.01 * f64::from(i),
                4.0,
                1e9 + 60.0 * f64::from(i)
            )));
            assert!(s.feed(&dec(
                "ais",
                "244999999",
                51.0,
                4.0,
                1e9 + 60.0 * f64::from(i)
            )));
        }
        assert_eq!(s.len(), 2);
        let t = s.get("ais:244123456").unwrap();
        assert_eq!(t.points.len(), 10);
        assert_eq!(t.count, 10);
        let kt = t.speed().unwrap();
        assert!((kt - 36.0).abs() < 1.0, "{kt}");
        let c = t.course().unwrap();
        assert!(!(0.5..=359.5).contains(&c), "{c}");
        // the still ship: the same spot is one point, updated
        let still = s.get("ais:244999999").unwrap();
        assert!(still.points.len() < 10);
        assert!(still.speed().is_none());
        assert_eq!(s.sorted()[0].last().unwrap().t, 1e9 + 540.0);
    }

    #[test]
    fn fields_and_limits() {
        let d = Decode::new(ModeId("adsb"), "x")
            .at(1.0, 2.0)
            .field("hex", "4ca1fa")
            .field("alt_ft", "35000 ft")
            .field("speed_kt", 450)
            .field("track_deg", "92.5");
        assert_eq!(object_key(&d).unwrap().0, "adsb:4CA1FA");
        assert!((altitude_m(&d).unwrap() - 10668.0).abs() < 1e-6);
        assert_eq!(speed_kt(&d), Some(450.0));
        assert_eq!(course_deg(&d), Some(92.5));
        let mut s = TrackStore::new(TrackOptions {
            max_tracks: 3,
            max_points: 4,
            ..TrackOptions::default()
        });
        for i in 0..10 {
            s.feed(&dec(
                "ais",
                &format!("{i}"),
                10.0,
                f64::from(i),
                1e9 + f64::from(i),
            ));
        }
        assert_eq!(s.len(), 3);
        assert!(s.get("ais:9").is_some() && s.get("ais:0").is_none());
        for i in 0..10 {
            s.feed(&dec(
                "ais",
                "9",
                10.0 + f64::from(i),
                9.0,
                2e9 + 100.0 * f64::from(i),
            ));
        }
        assert_eq!(s.get("ais:9").unwrap().points.len(), 4);
        // no object name: a loose point; no position: nothing
        assert!(s.feed(&dec("ism", "", 1.0, 1.0, 1e9)));
        assert_eq!(s.loose.len(), 1);
        assert!(!s.feed(&Decode::new(ModeId("ais"), "none").field("mmsi", "1")));
        s.purge(2e9 + 1000.0, 100.0);
        assert_eq!(s.len(), 1);
        assert!(s.loose.is_empty());
    }
}
