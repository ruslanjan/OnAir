// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Field insights (port of `dect2/insight/field.h`): the aviation, marine
//! and IoT analysers that work on the output of one decoder, joined to the
//! insight hub. The decodes of ADS-B, AIS, NAVTEX, FLARM, HFDL, the LoRa
//! meshes, LoRaWAN and wireless M-Bus come in through `feed`. Offline.
//! Positions are only what the transmitters broadcast to everyone, and
//! only the meters that the user marked as their own are followed.

mod ducting;
mod feed;
mod hfdl;
mod leak;
mod lorawan;
mod manoeuvre;
mod mesh;
mod navtex;
mod navtex_parse;
mod thermals;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_more;

pub use ducting::{AisDuctEvent, AisDucting, FarVessel};
pub use hfdl::{HfdlBest, HfdlPropagation, HfdlUp, SQUITTER_SEC};
pub use leak::{LeakFinding, WaterLeakCheck, litres_from};
pub use lorawan::{LorawanHealth, LwDeviceHealth, LwFinding, LwHealthFrame, LwHour};
pub use manoeuvre::{AdsbManAlert, AdsbManState, AdsbManoeuvreWatch, emergency_name, squawk_meaning};
pub use mesh::{MeshCensus, MeshCensusFrame, MeshCensusNode, lora_airtime};
pub use navtex::{NavtexChange, NavtexChangeKind, NavtexInForce, NavtexWarning, is_warning};
pub use thermals::{Thermal, ThermalMap, TrafficFix};

use super::{Insight, bearing_deg, compass8, distance_km};
use std::collections::BTreeMap;

/// A water meter that this receiver heard.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeterSeen {
    pub litres: f64,
    pub last: f64,
    /// The user marked it as their own: it is checked for leaks.
    pub mine: bool,
}

/// The most water meters listed.
const MAX_METERS: usize = 500;

#[derive(Default)]
pub struct Field {
    pub manoeuvres: AdsbManoeuvreWatch,
    pub thermals: ThermalMap,
    pub hfdl: HfdlPropagation,
    pub ducting: AisDucting,
    pub navtex: NavtexInForce,
    pub mesh: MeshCensus,
    pub lorawan: LorawanHealth,
    leaks: BTreeMap<String, WaterLeakCheck>,
    meters: BTreeMap<String, MeterSeen>,
    /// The last state of each aircraft (ADS-B messages carry parts of it).
    aircraft: BTreeMap<String, AdsbManState>,
    /// HFDL ground stations: id -> name and position.
    hfdl_names: BTreeMap<u32, (String, Option<(f64, f64)>)>,
    home: Option<(f64, f64)>,
    tz: i64,
    /// The HFDL frequencies (kHz) that the receiver is on now.
    hfdl_khz: Vec<u32>,
    last_tick: f64,
}

fn insight(t: f64, area: &str, kind: &str, severity: u8, key: &str, text: String, position: Option<(f64, f64)>) -> Insight {
    let mut i = Insight::new(t, area, kind, severity, key, text);
    i.position = position;
    i
}

impl Field {
    pub fn set_home(&mut self, home: Option<(f64, f64)>) {
        self.home = home;
        self.ducting.set_home(home);
    }

    pub fn home(&self) -> Option<(f64, f64)> {
        self.home
    }

    pub fn set_tz_offset(&mut self, sec: i32) {
        self.tz = i64::from(sec);
        for m in self.leaks.values_mut() {
            m.tz_offset_sec = self.tz;
        }
    }

    /// The HFDL frequencies (kHz) that the receiver listens to now (empty
    /// when it is not on HFDL).
    pub fn set_hfdl_listening(&mut self, khz: &[u32]) {
        self.hfdl_khz = khz.to_vec();
    }

    /// About once a minute.
    pub fn tick(&mut self, now: f64, out: &mut Vec<Insight>) {
        if self.last_tick > 0.0 && !self.hfdl_khz.is_empty() {
            self.hfdl.listened(now, &self.hfdl_khz, now - self.last_tick);
        }
        self.last_tick = now;
        self.manoeuvres.prune(now, 900.0);
        self.aircraft.retain(|_, s| now - s.t <= 900.0);
        self.thermals.prune(now);
        let mut v = Vec::new();
        self.ducting.tick(now, &mut v);
        self.ducts(v, out);
        let mut c = Vec::new();
        self.navtex.tick(now as i64, &mut c);
        navtex_changes(c, out);
        for (key, m) in &mut self.leaks {
            let mut f = Vec::new();
            m.tick(now as i64, &mut f);
            leaks(key, now, f, out);
        }
    }

    pub fn adsb(&mut self, s: &AdsbManState, out: &mut Vec<Insight>) {
        let mut v = Vec::new();
        self.manoeuvres.add(s, &mut v);
        for a in v {
            out.push(insight(a.t, "aviation", &format!("adsb_{}", a.kind), a.severity, &a.hex, a.text, a.position));
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn ais(&mut self, t: f64, mmsi: u32, lat: f64, lon: f64, cls: &str, freq_hz: f64, out: &mut Vec<Insight>) {
        let mut v = Vec::new();
        self.ducting.add(t, mmsi, lat, lon, cls, freq_hz, &mut v);
        self.ducts(v, out);
    }

    pub fn flarm_fix(&mut self, f: &TrafficFix, out: &mut Vec<Insight>) {
        if let Some(th) = self.thermals.add(f)
            && th.climb_ms >= self.thermals.strong_ms
        {
            let text = format!("Strong {}", th.describe());
            out.push(insight(f.t, "aviation", "thermal", 0, &format!("thermal {}", th.id), text, Some((th.lat, th.lon))));
        }
    }

    /// An HFDL burst of a ground station. `gs` is its position when known.
    #[allow(clippy::too_many_arguments)]
    pub fn hfdl_heard(&mut self, t: f64, gs_id: u32, khz: u32, snr: f32, squitter: bool, name: &str, gs: Option<(f64, f64)>, out: &mut Vec<Insight>) {
        if !name.is_empty() && (self.hfdl_names.len() < 200 || self.hfdl_names.contains_key(&gs_id)) {
            self.hfdl_names.insert(gs_id, (name.to_string(), gs));
        }
        let Some(u) = self.hfdl.heard(t, gs_id, khz, snr, squitter) else { return };
        let nm = if name.is_empty() { format!("ground station {gs_id}") } else { name.to_string() };
        let hours = u.silent_sec / 3600.0;
        let text = match (self.home, gs) {
            (Some((hla, hlo)), Some((la, lo))) => format!(
                "HFDL {nm} heard again on {} kHz after {hours:.0} h ({:.0} km {})",
                u.khz,
                distance_km(hla, hlo, la, lo),
                compass8(bearing_deg(hla, hlo, la, lo))
            ),
            _ => format!("HFDL {nm} heard again on {} kHz after {hours:.0} h", u.khz),
        };
        out.push(insight(t, "aviation", "hfdl_station_up", 0, &format!("HFDL {gs_id}"), text, gs));
    }

    /// The name of an HFDL ground station, when a decode gave it.
    pub fn hfdl_name(&self, gs_id: u32) -> String {
        self.hfdl_names.get(&gs_id).map_or_else(|| format!("station {gs_id}"), |x| x.0.clone())
    }

    /// The position of an HFDL ground station, when a decode gave it.
    pub fn hfdl_position(&self, gs_id: u32) -> Option<(f64, f64)> {
        self.hfdl_names.get(&gs_id).and_then(|x| x.1)
    }

    pub fn navtex_msg(&mut self, station: char, subject: char, header: &str, text: &str, rx: i64, out: &mut Vec<Insight>) {
        let mut c = Vec::new();
        self.navtex.add(station, subject, header, text, rx, &mut c);
        navtex_changes(c, out);
    }

    pub fn mesh_frame(&mut self, f: &MeshCensusFrame, out: &mut Vec<Insight>) {
        let mut v = Vec::new();
        self.mesh.add(f, &mut v);
        for (k, text) in v {
            let busy = k == "mesh_busy";
            out.push(insight(f.t, "iot", k, u8::from(busy), if busy { "mesh" } else { &f.from }, text, None));
        }
    }

    pub fn lorawan_frame(&mut self, f: &LwHealthFrame, out: &mut Vec<Insight>) {
        let mut v = Vec::new();
        self.lorawan.add(f, &mut v);
        for x in v {
            out.push(insight(f.t, "iot", x.kind, x.severity, &x.key, x.text, None));
        }
    }

    /// A reading (litres) of a water meter. It is checked for leaks only
    /// when the user marked the meter as their own.
    pub fn meter(&mut self, key: &str, utc: f64, litres: f64, out: &mut Vec<Insight>) {
        if !self.meters.contains_key(key) && self.meters.len() >= MAX_METERS {
            return;
        }
        let m = self.meters.entry(key.to_string()).or_default();
        m.litres = litres;
        m.last = utc;
        if !m.mine {
            return;
        }
        let tz = self.tz;
        let w = self.leaks.entry(key.to_string()).or_default();
        w.tz_offset_sec = tz;
        let mut f = Vec::new();
        w.add(utc as i64, litres, &mut f);
        leaks(key, utc, f, out);
    }

    /// Mark a water meter as the user's own (or not). The readings of a
    /// meter that is not the user's own are dropped.
    pub fn set_my_meter(&mut self, key: &str, mine: bool) {
        if mine && !self.meters.contains_key(key) && self.meters.len() >= MAX_METERS {
            return;
        }
        self.meters.entry(key.to_string()).or_default().mine = mine;
        if !mine {
            self.leaks.remove(key);
        }
    }

    pub fn meters(&self) -> &BTreeMap<String, MeterSeen> {
        &self.meters
    }

    pub fn my_meters(&self) -> Vec<String> {
        self.meters.iter().filter(|m| m.1.mine).map(|m| m.0.clone()).collect()
    }

    pub fn leak_checks(&self) -> &BTreeMap<String, WaterLeakCheck> {
        &self.leaks
    }

    /// The state that is kept between runs: the HFDL map, the NAVTEX set
    /// and the readings of the user's own meters, as (file name, text).
    pub fn save(&self) -> Vec<(String, String)> {
        let mut v = vec![("hfdl_prop.txt".to_string(), self.hfdl.save()), ("navtex_force.txt".to_string(), self.navtex.save())];
        let mut meters = String::from("mymeters 1\n");
        for (k, w) in &self.leaks {
            meters += &format!("M {k}\n{}E\n", w.save());
        }
        v.push(("water_meters.txt".to_string(), meters));
        v
    }

    /// Read one file of `save`. Text that is not in the format is ignored.
    pub fn load(&mut self, name: &str, text: &str) {
        match name {
            "hfdl_prop.txt" => {
                self.hfdl.load(text);
            }
            "navtex_force.txt" => {
                self.navtex.load(text);
            }
            "water_meters.txt" if text.starts_with("mymeters 1") => {
                let mut cur: Option<(String, String)> = None;
                for l in text.lines().skip(1) {
                    if let Some(k) = l.strip_prefix("M ") {
                        cur = Some((k.trim().to_string(), String::new()));
                    } else if l == "E" {
                        if let Some((k, body)) = cur.take() {
                            let mut w = WaterLeakCheck::default();
                            w.tz_offset_sec = self.tz;
                            if !k.is_empty() && w.load(&body) && self.leaks.len() < MAX_METERS {
                                self.meters.entry(k.clone()).or_default().mine = true;
                                self.leaks.insert(k, w);
                            }
                        }
                    } else if let Some((_, body)) = &mut cur {
                        body.push_str(l);
                        body.push('\n');
                    }
                }
            }
            _ => {}
        }
    }

    fn ducts(&mut self, v: Vec<AisDuctEvent>, out: &mut Vec<Insight>) {
        for d in v {
            let kind = if d.start { "ais_ducting" } else { "ais_ducting_end" };
            out.push(insight(d.t, "marine", kind, 0, "AIS", d.text, d.start.then_some(d.far)));
        }
    }
}

fn navtex_changes(c: Vec<NavtexChange>, out: &mut Vec<Insight>) {
    for x in c {
        let what = format!("NAVTEX {} ({})", x.w.header, x.w.title);
        let (kind, text, sev) = match x.kind {
            NavtexChangeKind::Replaced => continue,
            NavtexChangeKind::New => ("navtex_in_force", format!("{what} in force"), u8::from(matches!(x.w.subject, 'D' | 'B'))),
            NavtexChangeKind::Cancelled => ("navtex_cancelled", format!("{what} cancelled by {}", x.by), 0),
            NavtexChangeKind::Expired => ("navtex_expired", format!("{what} expired"), 0),
            NavtexChangeKind::Dropped => ("navtex_cancelled", format!("{what} no longer in the station's in-force list"), 0),
            NavtexChangeKind::Aged => ("navtex_expired", format!("{what} dropped after its usual lifetime (assumed)"), 0),
        };
        out.push(insight(x.t as f64, "marine", kind, sev, &x.w.header, text, None));
    }
}

fn leaks(key: &str, t: f64, f: Vec<LeakFinding>, out: &mut Vec<Insight>) {
    for x in f {
        out.push(insight(t, "iot", x.kind, x.severity, key, format!("Meter {key}: {}", x.text), None));
    }
}
