// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Thermals from glider traffic (port of `dect2/flarm/flarm_thermals.h`),
//! for FLARM, OGN and ADS-L. A glider that circles (its track turns through
//! 360 degrees or more) inside a small circle while it climbs is in a
//! thermal. The circle is taken after the wind drift is removed (a
//! straight-line fit of the positions against time). Thermals within
//! `merge_m` of each other in the last `merge_sec` are one. Only the
//! aircraft's own broadcast is used. Pure logic, no clock.

use std::collections::{BTreeSet, HashMap, VecDeque};
use std::f64::consts::PI;

/// One position of an aircraft.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrafficFix {
    pub id: u32,
    pub t: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub speed_ms: f64,
    pub climb_ms: f64,
    pub reports_ground: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Thermal {
    pub id: u32,
    pub first_t: f64,
    pub last_t: f64,
    /// The centre (where it was last used).
    pub lat: f64,
    pub lon: f64,
    /// Mean climb of the circling, weighted by time.
    pub climb_ms: f64,
    pub base_m: f64,
    pub top_m: f64,
    /// Circling time in it, all aircraft.
    pub seconds: f64,
    pub aircraft: BTreeSet<u32>,
}

impl Thermal {
    pub fn describe(&self) -> String {
        let n = self.aircraft.len();
        format!(
            "thermal {:.1} m/s, {:.0} - {:.0} m, {n} glider{}",
            self.climb_ms,
            self.base_m,
            self.top_m,
            if n == 1 { "" } else { "s" }
        )
    }
}

#[derive(Default)]
struct Ac {
    fixes: VecDeque<TrafficFix>,
    current: Option<u32>,
    last_circle: f64,
}

pub struct ThermalMap {
    pub min_climb_ms: f64,
    /// A full circle takes 20 - 35 s.
    pub window_sec: f64,
    /// After the drift is removed.
    pub max_radius_m: f64,
    pub min_speed_ms: f64,
    pub merge_m: f64,
    pub merge_sec: f64,
    pub keep_sec: f64,
    /// Thermals this strong give a finding.
    pub strong_ms: f64,
    ac: HashMap<u32, Ac>,
    list: Vec<Thermal>,
    next: u32,
}

impl Default for ThermalMap {
    fn default() -> Self {
        ThermalMap {
            min_climb_ms: 0.5,
            window_sec: 40.0,
            max_radius_m: 300.0,
            min_speed_ms: 12.0,
            merge_m: 800.0,
            merge_sec: 2700.0,
            keep_sec: 3.0 * 3600.0,
            strong_ms: 2.0,
            ac: HashMap::new(),
            list: Vec::new(),
            next: 0,
        }
    }
}

const M_PER_DEG: f64 = 111_320.0;
/// The most aircraft and thermals followed at one time.
const MAX_TRACKED: usize = 4000;

fn metres(la1: f64, lo1: f64, la2: f64, lo2: f64) -> f64 {
    let x = (lo2 - lo1) * M_PER_DEG * ((la1 + la2) * 0.5).to_radians().cos();
    let y = (la2 - la1) * M_PER_DEG;
    x.hypot(y)
}

impl ThermalMap {
    /// One position. Returns the thermal when this fix made a new one (not
    /// when it joined one).
    pub fn add(&mut self, f: &TrafficFix) -> Option<Thermal> {
        if !self.ac.contains_key(&f.id) && self.ac.len() >= MAX_TRACKED {
            return None;
        }
        let (window, min_speed) = (self.window_sec, self.min_speed_ms);
        let a = self.ac.entry(f.id).or_default();
        if a.fixes.back().is_some_and(|b| f.t <= b.t) {
            return None;
        }
        a.fixes.push_back(*f);
        while a.fixes.front().is_some_and(|x| f.t - x.t > window) {
            a.fixes.pop_front();
        }
        if f.reports_ground || f.speed_ms < min_speed {
            a.current = None;
            return None;
        }
        let fixes: Vec<TrafficFix> = a.fixes.iter().copied().collect();
        let Some((c_lat, c_lon, climb)) = self.circling(&fixes) else {
            let a = self.ac.get_mut(&f.id)?;
            if a.current.is_some() && f.t - a.last_circle > 20.0 {
                a.current = None; // left the thermal
            }
            return None;
        };
        let a = self.ac.get_mut(&f.id)?;
        let dt = if a.last_circle > 0.0 && f.t - a.last_circle < 10.0 { f.t - a.last_circle } else { 0.0 };
        a.last_circle = f.t;
        let current = a.current;
        let mut idx = current.and_then(|id| self.list.iter().position(|t| t.id == id));
        let mut created = false;
        if idx.is_none() {
            idx = self.nearest(c_lat, c_lon, f.t);
            if idx.is_none() {
                if self.list.len() >= MAX_TRACKED {
                    return None;
                }
                self.next += 1;
                self.list.push(Thermal {
                    id: self.next,
                    first_t: f.t,
                    lat: c_lat,
                    lon: c_lon,
                    base_m: f.alt_m,
                    top_m: f.alt_m,
                    climb_ms: climb,
                    ..Default::default()
                });
                idx = Some(self.list.len() - 1);
                created = true;
            }
        }
        let th = &mut self.list[idx?];
        if let Some(a) = self.ac.get_mut(&f.id) {
            a.current = Some(th.id);
        }
        th.aircraft.insert(f.id);
        th.last_t = f.t;
        let w = dt.max(1.0);
        th.climb_ms = (th.climb_ms * th.seconds + climb * w) / (th.seconds + w);
        th.seconds += w;
        th.lat = c_lat;
        th.lon = c_lon;
        th.base_m = th.base_m.min(f.alt_m);
        th.top_m = th.top_m.max(f.alt_m);
        created.then(|| th.clone())
    }

    /// Forget thermals not used for `keep_sec` and aircraft not heard for
    /// 10 minutes.
    pub fn prune(&mut self, now: f64) {
        let keep = self.keep_sec;
        self.list.retain(|t| now - t.last_t <= keep);
        self.ac.retain(|_, a| a.fixes.back().is_some_and(|f| now - f.t <= 600.0));
    }

    pub fn thermals(&self) -> &[Thermal] {
        &self.list
    }

    /// The thermals used in the last `age_sec`, strongest first.
    pub fn active(&self, now: f64, age_sec: f64) -> Vec<Thermal> {
        let mut v: Vec<Thermal> = self.list.iter().filter(|t| now - t.last_t <= age_sec).cloned().collect();
        v.sort_by(|a, b| b.climb_ms.total_cmp(&a.climb_ms));
        v
    }

    fn nearest(&self, lat: f64, lon: f64, t: f64) -> Option<usize> {
        let (mut best, mut bd) = (None, self.merge_m);
        for (i, x) in self.list.iter().enumerate() {
            if t - x.last_t > self.merge_sec {
                continue;
            }
            let d = metres(lat, lon, x.lat, x.lon);
            if d <= bd {
                bd = d;
                best = Some(i);
            }
        }
        best
    }

    /// Circling: the window spans `window_sec`, the track turned through
    /// 360 degrees one way, the drift-removed positions stay within
    /// `max_radius_m` and the mean climb is `min_climb_ms` or more. Gives
    /// the centre at the newest time and the climb.
    fn circling(&self, v: &[TrafficFix]) -> Option<(f64, f64, f64)> {
        let (first, last) = (v.first()?, v.last()?);
        let span = last.t - first.t;
        if v.len() < 8 || span < self.window_sec * 0.9 {
            return None;
        }
        let (lat0, lon0, cl) = (first.lat, first.lon, first.lat.to_radians().cos());
        let p: Vec<(f64, f64, f64)> =
            v.iter().map(|f| ((f.lon - lon0) * M_PER_DEG * cl, (f.lat - lat0) * M_PER_DEG, f.t - first.t)).collect();
        // turn: the sum of the changes of the track between positions
        let (mut turn, mut prev) = (0.0, None::<f64>);
        for w in p.windows(2) {
            let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
            if dx * dx + dy * dy < 1.0 {
                continue;
            }
            let c = dx.atan2(dy);
            if let Some(pv) = prev {
                let mut d = c - pv;
                while d > PI {
                    d -= 2.0 * PI;
                }
                while d < -PI {
                    d += 2.0 * PI;
                }
                turn += d;
            }
            prev = Some(c);
        }
        if turn.abs() < 2.0 * PI {
            return None;
        }
        // drift: x(t), y(t) straight lines
        let n = p.len() as f64;
        let (mut st, mut sx, mut sy, mut stt, mut stx, mut sty) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for &(x, y, t) in &p {
            st += t;
            sx += x;
            sy += y;
            stt += t * t;
            stx += t * x;
            sty += t * y;
        }
        let den = n * stt - st * st;
        if den <= 0.0 {
            return None;
        }
        let bx = (n * stx - st * sx) / den;
        let ax = (sx - bx * st) / n;
        let by = (n * sty - st * sy) / den;
        let ay = (sy - by * st) / n;
        let max_r = p.iter().map(|&(x, y, t)| (x - (ax + bx * t)).hypot(y - (ay + by * t))).fold(0.0, f64::max);
        if max_r > self.max_radius_m {
            return None;
        }
        // climb: the altitude change over the window, or the mean of the reported climb when the altitude does not move
        let mut climb = (last.alt_m - first.alt_m) / span;
        if climb == 0.0 {
            climb = v.iter().map(|f| f.climb_ms).sum::<f64>() / n;
        }
        if climb < self.min_climb_ms {
            return None;
        }
        let tl = p.last()?.2;
        let (tx, ty) = (ax + bx * tl, ay + by * tl);
        Some((lat0 + ty / M_PER_DEG, lon0 + tx / (M_PER_DEG * cl), climb))
    }
}
