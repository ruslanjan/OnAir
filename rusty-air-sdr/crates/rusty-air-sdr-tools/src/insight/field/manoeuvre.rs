// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-B manoeuvre alerts (port of `dect2/adsb/adsb_manoeuvre.h`), from
//! what each aircraft broadcasts:
//!  - "emergency": squawk 7500, 7600 or 7700, or an emergency state; one
//!    time for each aircraft and code;
//!  - "descent": faster than `descent_fpm` for `sustain_sec`;
//!  - "climb": faster than `climb_fpm` for `sustain_sec`;
//!  - "turn": faster than `turn_deg_per_sec` above `turn_min_kt`;
//!  - "go_around": an approach that turns into a climb of
//!    `go_around_climb_ft` or more in 3 minutes after the lowest point;
//!    "touch_and_go" when the aircraft reported ground between.
//!
//! An alert comes again for the same aircraft and kind only after
//! `cooldown_sec`. Pure logic, no clock.

use std::collections::{BTreeMap, VecDeque};

/// One update of an aircraft.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AdsbManState {
    pub hex: String,
    pub callsign: String,
    pub t: f64,
    pub alt_ft: Option<f64>,
    pub vrate_fpm: Option<f64>,
    pub heading_deg: Option<f64>,
    pub speed_kt: Option<f64>,
    pub position: Option<(f64, f64)>,
    pub ground: bool,
    /// Four octal digits written as decimal (7700).
    pub squawk: Option<u32>,
    /// The emergency state 0 - 7.
    pub emergency: u8,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AdsbManAlert {
    pub kind: &'static str,
    pub hex: String,
    pub callsign: String,
    pub text: String,
    pub t: f64,
    /// 0 information, 1 warning, 2 alarm.
    pub severity: u8,
    /// ft/min, deg/s, ft climbed.
    pub value: f64,
    pub position: Option<(f64, f64)>,
}

#[derive(Debug, Clone, Copy, Default)]
struct Sample {
    t: f64,
    alt: Option<f64>,
    hdg: Option<f64>,
    vr: Option<f64>,
}

#[derive(Default)]
struct Track {
    samples: VecDeque<Sample>,
    callsign: String,
    last_alert: BTreeMap<String, f64>,
    last_em_squawk: Option<u32>,
    last_em_state: u8,
    approach: bool,
    descent_since: Option<f64>,
    min_alt: f64,
    min_t: f64,
    ground_first: f64,
    ground_seen: bool,
}

impl Track {
    fn name(&self, hex: &str) -> String {
        if self.callsign.is_empty() { hex.to_string() } else { format!("{} ({hex})", self.callsign) }
    }
    fn reset_approach(&mut self) {
        self.approach = false;
        self.descent_since = None;
        self.min_alt = f64::INFINITY;
        self.ground_seen = false;
    }
}

pub struct AdsbManoeuvreWatch {
    pub descent_fpm: f64,
    pub alarm_descent_fpm: f64,
    pub climb_fpm: f64,
    pub turn_deg_per_sec: f64,
    pub turn_min_kt: f64,
    pub sustain_sec: f64,
    /// Descent, climb and turn alerts above this.
    pub min_alt_ft: f64,
    pub go_around_max_ft: f64,
    pub go_around_climb_ft: f64,
    pub cooldown_sec: f64,
    tr: BTreeMap<String, Track>,
}

impl Default for AdsbManoeuvreWatch {
    fn default() -> Self {
        AdsbManoeuvreWatch {
            descent_fpm: 5000.0,
            alarm_descent_fpm: 8000.0,
            climb_fpm: 6000.0,
            turn_deg_per_sec: 5.0,
            turn_min_kt: 140.0,
            sustain_sec: 8.0,
            min_alt_ft: 1000.0,
            go_around_max_ft: 3000.0,
            go_around_climb_ft: 400.0,
            cooldown_sec: 600.0,
            tr: BTreeMap::new(),
        }
    }
}

pub fn squawk_meaning(sq: u32) -> &'static str {
    match sq {
        7500 => "unlawful interference",
        7600 => "radio failure",
        7700 => "general emergency",
        _ => "",
    }
}

pub fn emergency_name(e: u8) -> &'static str {
    const N: [&str; 8] = [
        "",
        "general emergency",
        "medical emergency",
        "minimum fuel",
        "no communications",
        "unlawful interference",
        "downed aircraft",
        "reserved",
    ];
    N.get(usize::from(e)).copied().unwrap_or("")
}

fn alt_text(s: &AdsbManState) -> String {
    s.alt_ft.map_or(String::new(), |a| format!(", {a:.0} ft"))
}

/// The most aircraft followed at one time.
const MAX_TRACKS: usize = 5000;

struct Push<'a> {
    kind: &'static str,
    severity: u8,
    value: f64,
    text: String,
    /// Emergencies: one alert per code, with no cooldown between codes.
    per_value: bool,
    cooldown: f64,
    out: &'a mut Vec<AdsbManAlert>,
}

fn push(s: &AdsbManState, k: &mut Track, p: Push<'_>) {
    let key = if p.per_value { format!("{}{}", p.kind, p.value as i64) } else { p.kind.to_string() };
    if k.last_alert.get(&key).is_some_and(|t| s.t - t < p.cooldown) {
        return;
    }
    k.last_alert.insert(key, s.t);
    p.out.push(AdsbManAlert {
        kind: p.kind,
        hex: s.hex.clone(),
        callsign: k.callsign.clone(),
        text: p.text,
        t: s.t,
        severity: p.severity,
        value: p.value,
        position: s.position,
    });
}

impl AdsbManoeuvreWatch {
    /// One update. Alerts are appended to `out`.
    pub fn add(&mut self, s: &AdsbManState, out: &mut Vec<AdsbManAlert>) {
        if s.hex.is_empty() || (!self.tr.contains_key(&s.hex) && self.tr.len() >= MAX_TRACKS) {
            return;
        }
        let cooldown = self.cooldown_sec;
        let mut k = self.tr.remove(&s.hex).unwrap_or_else(|| Track { min_alt: f64::INFINITY, ..Default::default() });
        if k.samples.back().is_none_or(|b| s.t >= b.t) {
            self.update(s, &mut k, cooldown, out);
        }
        self.tr.insert(s.hex.clone(), k);
    }

    fn update(&self, s: &AdsbManState, k: &mut Track, cooldown: f64, out: &mut Vec<AdsbManAlert>) {
        if !s.callsign.is_empty() {
            k.callsign = s.callsign.clone();
        }
        let name = k.name(&s.hex);
        let at = alt_text(s);
        // emergencies
        let sq_em = s.squawk.filter(|q| matches!(q, 7500 | 7600 | 7700));
        if let Some(q) = sq_em {
            if k.last_em_squawk != Some(q) {
                k.last_em_squawk = Some(q);
                let text = format!("{name} squawks {q} ({}){at}", squawk_meaning(q));
                push(s, k, Push { kind: "emergency", severity: 2, value: f64::from(q), text, per_value: true, cooldown, out });
            }
        } else {
            k.last_em_squawk = None;
        }
        if s.emergency > 0 && s.emergency != k.last_em_state && sq_em.is_none() {
            k.last_em_state = s.emergency;
            let text = format!("{name} reports an emergency: {}{at}", emergency_name(s.emergency));
            push(s, k, Push { kind: "emergency", severity: 2, value: f64::from(s.emergency), text, per_value: true, cooldown, out });
        } else if s.emergency == 0 {
            k.last_em_state = 0;
        }

        let mut x = Sample { t: s.t, alt: s.alt_ft, hdg: s.heading_deg, vr: s.vrate_fpm };
        if let (None, Some(alt)) = (x.vr, x.alt) {
            // the rate from the altitude: the newest altitude that is 8 s old or more
            x.vr = k.samples.iter().rev().find_map(|p| match p.alt {
                Some(a) if s.t - p.t >= 8.0 => Some((alt - a) / (s.t - p.t) * 60.0),
                _ => None,
            });
        }
        k.samples.push_back(x);
        while k.samples.front().is_some_and(|f| s.t - f.t > 300.0) {
            k.samples.pop_front();
        }

        if !s.ground && s.alt_ft.is_some_and(|a| a >= self.min_alt_ft) {
            if let Some(worst) = self.sustained(k, s.t, |v| v <= -self.descent_fpm, f64::min) {
                let alarm = worst <= -self.alarm_descent_fpm || k.last_em_squawk == Some(7700) || s.emergency > 0;
                let text = format!("{name} descending at {:.0} ft/min{at}", -worst);
                push(s, k, Push { kind: "descent", severity: if alarm { 2 } else { 1 }, value: worst, text, per_value: false, cooldown, out });
            }
            if let Some(best) = self.sustained(k, s.t, |v| v >= self.climb_fpm, f64::max) {
                let text = format!("{name} climbing at {best:.0} ft/min{at}");
                push(s, k, Push { kind: "climb", severity: 0, value: best, text, per_value: false, cooldown, out });
            }
            if let Some(kt) = s.speed_kt.filter(|v| *v >= self.turn_min_kt)
                && let Some(rate) = self.turn_rate(k, s.t)
                && rate.abs() >= self.turn_deg_per_sec
            {
                let side = if rate > 0.0 { "right" } else { "left" };
                let text = format!("{name} turning {side} at {:.1} deg/s at {kt:.0} kt{at}", rate.abs());
                push(s, k, Push { kind: "turn", severity: 0, value: rate.abs(), text, per_value: false, cooldown, out });
            }
        }
        self.go_around(s, k, x, cooldown, out);
    }

    /// Forget aircraft not heard for `max_age_sec`.
    pub fn prune(&mut self, now: f64, max_age_sec: f64) {
        self.tr.retain(|_, k| k.samples.back().is_some_and(|b| now - b.t <= max_age_sec));
    }

    pub fn tracked(&self) -> usize {
        self.tr.len()
    }

    /// Each rate of the last `sustain_sec` passes the test (two samples or
    /// more that span `sustain_sec`). Gives the extreme rate.
    fn sustained(&self, k: &Track, now: f64, test: impl Fn(f64) -> bool, pick: fn(f64, f64) -> f64) -> Option<f64> {
        let (mut n, mut first, mut ex) = (0, now, None::<f64>);
        for (t, vr) in k.samples.iter().rev().filter_map(|x| x.vr.map(|v| (x.t, v))) {
            if !test(vr) {
                return None;
            }
            n += 1;
            first = t;
            ex = Some(ex.map_or(vr, |e| pick(e, vr)));
            if now - first >= self.sustain_sec {
                break;
            }
        }
        if n < 2 || now - first < self.sustain_sec { None } else { ex }
    }

    /// The turn rate over the last `sustain_sec`, deg/s (+ right). `None`
    /// without sufficient headings or when the turn changes direction.
    fn turn_rate(&self, k: &Track, now: f64) -> Option<f64> {
        let (mut last, mut sum, mut first, mut n, mut sign) = (None::<f64>, 0.0, now, 0, 0);
        for (t, hdg) in k.samples.iter().rev().filter_map(|x| x.hdg.map(|h| (x.t, h))) {
            if let Some(l) = last {
                let mut d = l - hdg;
                while d > 180.0 {
                    d -= 360.0;
                }
                while d < -180.0 {
                    d += 360.0;
                }
                let sg = if d > 0.5 { 1 } else if d < -0.5 { -1 } else { 0 };
                if sg == 0 || (sign != 0 && sg != sign) {
                    return None;
                }
                sign = sg;
                sum += d;
            }
            last = Some(hdg);
            first = t;
            n += 1;
            if now - first >= self.sustain_sec {
                break;
            }
        }
        if n < 3 || now - first < self.sustain_sec { None } else { Some(sum / (now - first)) }
    }

    fn go_around(&self, s: &AdsbManState, k: &mut Track, x: Sample, cooldown: f64, out: &mut Vec<AdsbManAlert>) {
        if s.ground {
            // on the runway: a touch-and-go if it lifts off again in a minute, else a full-stop landing
            if !k.approach {
                return;
            }
            if !k.ground_seen {
                k.ground_first = s.t;
            }
            k.ground_seen = true;
            k.min_t = s.t;
            if let Some(a) = s.alt_ft {
                k.min_alt = k.min_alt.min(a);
            }
            if s.t - k.ground_first > 60.0 {
                k.reset_approach();
            }
            return;
        }
        let Some(alt) = s.alt_ft else { return };
        let descending = x.vr.is_some_and(|v| v <= -300.0);
        if descending && alt < self.go_around_max_ft + 2000.0 {
            let since = *k.descent_since.get_or_insert(s.t);
            if alt < self.go_around_max_ft && s.t - since >= 30.0 {
                k.approach = true;
            }
        }
        if k.approach && alt < k.min_alt {
            k.min_alt = alt;
            k.min_t = s.t;
        }
        if k.approach && s.t - k.min_t <= 180.0 && alt >= k.min_alt + self.go_around_climb_ft && x.vr.is_some_and(|v| v >= 500.0) {
            let name = k.name(&s.hex);
            let (kind, severity, text) = if k.ground_seen {
                ("touch_and_go", 0, format!("{name} touch-and-go: climbing again from the ground, now {alt:.0} ft"))
            } else {
                ("go_around", 1, format!("{name} go-around: approach down to {:.0} ft, now climbing through {alt:.0} ft", k.min_alt))
            };
            let value = alt - k.min_alt;
            push(s, k, Push { kind, severity, value, text, per_value: false, cooldown, out });
            k.reset_approach();
        }
        if k.approach && s.t - k.min_t > 180.0 && alt > k.min_alt + self.go_around_climb_ft {
            k.reset_approach();
        }
        if !descending && !k.approach {
            k.descent_since = None;
        }
    }
}
