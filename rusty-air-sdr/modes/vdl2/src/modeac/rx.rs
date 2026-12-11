// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode A / C receiver: replies to codes (seen at least `confirm` times), matched to the Mode S aircraft by squawk or altitude.

use super::dsp::{Detector, ModeS, Reply};
use super::proto::{altitude_of, emergency_name, pulses_text, squawk_of, squawk_text};
use rusty_air_sdr_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::{BTreeMap, HashMap, VecDeque};

pub const RATE: f64 = 4_000_000.0;
pub const DEFAULT_FREQ: f64 = 1090e6;
/// At most this many codes and Mode S aircraft are kept.
const MAX_CODES: usize = 1000;
const MAX_PLANES: usize = 1000;
/// Unconfirmed codes are forgotten after this long (or the expiry, if shorter), s.
const PENDING_S: f64 = 20.0;

#[derive(Clone, Debug)]
struct Entry {
    count: u32,
    spi: bool,
    first: f64,
    last: f64,
    level_db: f32,
    snr_db: f32,
}

#[derive(Clone, Debug, Default)]
struct Plane {
    callsign: String,
    squawk: Option<(u32, f64)>,
    alt: Option<(i32, f64)>,
    last: f64,
    msgs: u32,
    level_db: f32,
}

/// What a code is taken for.
#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    /// Not an altitude code: a squawk.
    Squawk,
    /// The squawk of a Mode S aircraft.
    SquawkOf(u32),
    /// The altitude of the only Mode S aircraft at that height.
    AltitudeOf(u32),
    /// Both readings are possible.
    Either,
}

pub struct ModeAcRx {
    det: Detector,
    /// Mode S messages found but not applied yet (the reply search runs behind the Mode S search).
    pending: VecDeque<ModeS>,
    codes: BTreeMap<u16, Entry>,
    planes: HashMap<u32, Plane>,
    recent: VecDeque<f64>,
    confirm: u32,
    expiry: f64,
    threshold_db: f64,
    samples: u64,
    next_table: u64,
    decodes: u64,
    last_reply: f64,
    snr_avg: f32,
    /// Every reply found (time s, bits, spi), for the tests.
    pub log: Option<Vec<(f64, u16, bool)>>,
}

impl Default for ModeAcRx {
    fn default() -> Self {
        Self::new()
    }
}

impl ModeAcRx {
    pub fn new() -> ModeAcRx {
        ModeAcRx {
            det: Detector::new(RATE),
            pending: VecDeque::new(),
            codes: BTreeMap::new(),
            planes: HashMap::new(),
            recent: VecDeque::new(),
            confirm: 2,
            expiry: 60.0,
            threshold_db: 10.0,
            samples: 0,
            next_table: 0,
            decodes: 0,
            last_reply: -1e9,
            snr_avg: 0.0,
            log: None,
        }
    }

    fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    fn apply_mode_s(&mut self, m: &ModeS) {
        let (ok, msg) = rusty_air_sdr_adsb::msg::decode(&m.bytes, m.nbits);
        if !ok {
            return;
        }
        let t = m.pos / RATE;
        if !self.planes.contains_key(&m.icao) && self.planes.len() >= MAX_PLANES {
            // drop the oldest
            if let Some((&k, _)) = self
                .planes
                .iter()
                .min_by(|a, b| a.1.last.total_cmp(&b.1.last))
            {
                self.planes.remove(&k);
            }
        }
        let p = self.planes.entry(m.icao).or_default();
        p.last = t;
        p.msgs += 1;
        p.level_db = m.level_db;
        if msg.has_ident {
            let n = (msg.callsign_len as usize).min(8);
            p.callsign = String::from_utf8_lossy(&msg.callsign[..n])
                .trim()
                .to_string();
        }
        if msg.has_squawk && msg.squawk >= 0 {
            p.squawk = Some((msg.squawk as u32, t));
        }
        if msg.has_alt && !msg.alt_gnss {
            p.alt = Some((msg.alt_ft, t));
        }
    }

    /// Applies the Mode S messages up to time `t` (s).
    fn apply_until(&mut self, t: f64) {
        while self.pending.front().is_some_and(|m| m.pos / RATE <= t) {
            if let Some(m) = self.pending.pop_front() {
                self.apply_mode_s(&m);
            }
        }
    }

    /// What `bits` is taken for at time `t`.
    fn classify(&self, bits: u16, t: f64) -> Kind {
        let sq = squawk_of(bits);
        if let Some((&icao, _)) = self
            .planes
            .iter()
            .filter(|(_, p)| p.squawk.is_some_and(|(s, ts)| s == sq && t - ts < 120.0))
            .min_by_key(|(k, _)| **k)
        {
            return Kind::SquawkOf(icao);
        }
        let Some(ft) = altitude_of(bits) else {
            return Kind::Squawk;
        };
        let hits: Vec<u32> = self
            .planes
            .iter()
            .filter(|(_, p)| {
                p.alt
                    .is_some_and(|(a, ta)| (a - ft).abs() <= 200 && t - ta < 30.0)
            })
            .map(|(k, _)| *k)
            .collect();
        if hits.len() == 1 {
            Kind::AltitudeOf(hits[0])
        } else {
            Kind::Either
        }
    }

    fn on_reply(&mut self, r: &Reply, out: &mut RxOutput) {
        let t = r.pos / RATE;
        self.apply_until(t);
        if let Some(l) = self.log.as_mut()
            && l.len() < 1_000_000
        {
            l.push((t, r.bits, r.spi));
        }
        self.recent.push_back(t);
        while self.recent.front().is_some_and(|&x| x < t - 5.0) {
            self.recent.pop_front();
        }
        self.last_reply = t;
        self.snr_avg += 0.1 * (r.snr_db - self.snr_avg);
        // an entry that has expired by now starts again (the same rule the housekeeping uses, so the result does not depend on when it ran)
        let (confirm, expiry) = (self.confirm, self.expiry);
        if let Some(e) = self.codes.get(&r.bits) {
            let limit = if e.count >= confirm {
                expiry
            } else {
                PENDING_S.min(expiry)
            };
            if t - e.last > limit {
                self.codes.remove(&r.bits);
            }
        }
        if !self.codes.contains_key(&r.bits)
            && self.codes.len() >= MAX_CODES
            && let Some((&k, _)) = self
                .codes
                .iter()
                .min_by(|a, b| a.1.last.total_cmp(&b.1.last))
        {
            self.codes.remove(&k);
        }
        let e = self.codes.entry(r.bits).or_insert(Entry {
            count: 0,
            spi: false,
            first: t,
            last: t,
            level_db: r.level_db,
            snr_db: r.snr_db,
        });
        e.count += 1;
        e.last = t;
        e.spi = r.spi;
        e.level_db = r.level_db;
        e.snr_db = r.snr_db;
        if e.count == confirm {
            let e = e.clone();
            self.announce(r.bits, &e, t, out);
        }
    }

    fn describe(&self, bits: u16, kind: &Kind) -> (String, Vec<(String, String)>) {
        let sq = squawk_of(bits);
        let alt = altitude_of(bits);
        let mut f: Vec<(String, String)> = vec![
            ("pulses".into(), pulses_text(bits)),
            ("squawk".into(), squawk_text(sq)),
        ];
        if let Some(a) = alt {
            f.push(("alt_ft".into(), a.to_string()));
        }
        let who = |icao: u32| {
            let cs = self
                .planes
                .get(&icao)
                .map(|p| p.callsign.clone())
                .unwrap_or_default();
            if cs.is_empty() {
                format!("{icao:06X}")
            } else {
                format!("{cs} {icao:06X}")
            }
        };
        let emerg = emergency_name(sq)
            .map(|s| format!(" ({s})"))
            .unwrap_or_default();
        let s = match kind {
            Kind::Squawk => {
                f.push(("kind".into(), "squawk".into()));
                format!("Mode A squawk {}{emerg}", squawk_text(sq))
            }
            Kind::SquawkOf(i) => {
                f.push(("kind".into(), "squawk".into()));
                f.push(("icao".into(), format!("{i:06X}")));
                format!("Mode A squawk {}{emerg} from {}", squawk_text(sq), who(*i))
            }
            Kind::AltitudeOf(i) => {
                f.push(("kind".into(), "altitude".into()));
                f.push(("icao".into(), format!("{i:06X}")));
                format!("Mode C {} ft from {}", alt.unwrap_or(0), who(*i))
            }
            Kind::Either => {
                f.push(("kind".into(), "squawk or altitude".into()));
                format!("Mode A/C {} or {} ft", squawk_text(sq), alt.unwrap_or(0))
            }
        };
        if matches!(kind, Kind::SquawkOf(_) | Kind::AltitudeOf(_))
            && let Kind::SquawkOf(i) | Kind::AltitudeOf(i) = kind
            && let Some(p) = self.planes.get(i)
            && !p.callsign.is_empty()
        {
            f.push(("callsign".into(), p.callsign.clone()));
        }
        if let Some(e) = emergency_name(sq)
            && alt.is_none()
        {
            f.push(("emergency".into(), e.into()));
        }
        (s, f)
    }

    fn announce(&mut self, bits: u16, e: &Entry, t: f64, out: &mut RxOutput) {
        let kind = self.classify(bits, t);
        let (s, fields) = self.describe(bits, &kind);
        let mut d = Decode::new(super::ID, s);
        for (k, v) in fields {
            d = d.field(&k, v);
        }
        d = d
            .field("spi", if e.spi { "yes" } else { "no" })
            .field("count", e.count.to_string())
            .field("level_db", format!("{:.1}", e.level_db))
            .field("snr_db", format!("{:.1}", e.snr_db))
            .field("time_s", format!("{t:.6}"));
        self.decodes += 1;
        out.decodes.push(d);
    }

    fn housekeeping(&mut self, now: f64) {
        let (ex, conf) = (self.expiry, self.confirm);
        self.codes.retain(|_, e| {
            now - e.last
                <= if e.count >= conf {
                    ex
                } else {
                    PENDING_S.min(ex)
                }
        });
        self.planes.retain(|_, p| now - p.last <= ex.max(60.0));
    }

    fn tables(&self, now: f64, out: &mut RxOutput) {
        let mut shown: Vec<(&u16, &Entry)> = self
            .codes
            .iter()
            .filter(|(_, e)| e.count >= self.confirm)
            .collect();
        shown.sort_by(|a, b| b.1.last.total_cmp(&a.1.last));
        let rows = shown
            .iter()
            .take(300)
            .map(|&(&bits, e)| {
                let kind = self.classify(bits, now);
                let (match_s, what) = match kind {
                    Kind::Squawk => (String::new(), "A"),
                    Kind::SquawkOf(i) => (format!("{i:06X}"), "A"),
                    Kind::AltitudeOf(i) => (format!("{i:06X}"), "C"),
                    Kind::Either => (String::new(), "A or C"),
                };
                let cs = match kind {
                    Kind::SquawkOf(i) | Kind::AltitudeOf(i) => self
                        .planes
                        .get(&i)
                        .map(|p| p.callsign.clone())
                        .unwrap_or_default(),
                    _ => String::new(),
                };
                vec![
                    squawk_text(squawk_of(bits)),
                    altitude_of(bits).map(|a| a.to_string()).unwrap_or_default(),
                    what.to_string(),
                    match_s,
                    cs,
                    if e.spi { "SPI".into() } else { String::new() },
                    e.count.to_string(),
                    format!("{:.1}", e.level_db),
                    format!("{:.1}", e.snr_db),
                    format!("{:.0}", now - e.last),
                    format!("{:.0}", now - e.first),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "modeac_codes".into(),
            title: "Mode A/C codes".into(),
            columns: [
                "Squawk", "Alt ft", "Kind", "ICAO", "Callsign", "SPI", "Replies", "dB", "SNR",
                "Age s", "Seen s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let mut planes: Vec<(&u32, &Plane)> = self.planes.iter().collect();
        planes.sort_by(|a, b| b.1.last.total_cmp(&a.1.last));
        let rows = planes
            .iter()
            .take(300)
            .map(|&(&icao, p)| {
                vec![
                    format!("{icao:06X}"),
                    p.callsign.clone(),
                    p.squawk.map(|s| squawk_text(s.0)).unwrap_or_default(),
                    p.alt.map(|a| a.0.to_string()).unwrap_or_default(),
                    p.msgs.to_string(),
                    format!("{:.1}", p.level_db),
                    format!("{:.0}", now - p.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "modeac_modes".into(),
            title: "Mode S aircraft (for matching)".into(),
            columns: [
                "ICAO", "Callsign", "Squawk", "Alt ft", "Msgs", "dB", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for ModeAcRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut ms = Vec::new();
        let mut ac = Vec::new();
        for chunk in iq.chunks(65536) {
            self.det.feed(chunk, &mut ms, &mut ac);
            self.samples += chunk.len() as u64;
            for m in ms.drain(..) {
                if self.pending.len() < 100_000 {
                    self.pending.push_back(m);
                }
            }
            for r in std::mem::take(&mut ac) {
                self.on_reply(&r, out);
            }
            let scan_t = self.det.ac_pos / RATE;
            self.apply_until(scan_t);
            if self.samples >= self.next_table {
                self.next_table = self.samples + RATE as u64;
                let now = self.now();
                self.housekeeping(scan_t);
                self.tables(now, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let n = self
            .codes
            .values()
            .filter(|e| e.count >= self.confirm)
            .count();
        RxStatus {
            locked: now - self.last_reply < 10.0,
            level_db: self.det.noise_db(),
            snr_db: (self.decodes > 0).then_some(self.snr_avg),
            text: format!(
                "{n} codes, {:.1} replies/s, {} Mode S aircraft, {} Mode S messages",
                self.recent.len() as f64 / 5.0,
                self.planes.len(),
                self.det.mode_s
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let k = self.det.k_pulse;
        self.det = Detector::new(RATE);
        self.det.k_pulse = k;
        self.pending.clear();
        self.recent.clear();
        self.samples = 0;
        self.next_table = 0;
        self.last_reply = -1e9;
        // the clock starts over, so the codes and aircraft go too
        self.codes.clear();
        self.planes.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "confirm",
                "Replies before a code is shown",
                self.confirm as i64,
                1,
                5,
            ),
            Param::float("expiry", "Forget codes after (s)", self.expiry, 10.0, 600.0),
            Param::float(
                "threshold_db",
                "Pulse threshold over noise (dB)",
                self.threshold_db,
                3.0,
                20.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let num = || {
            value
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(|| rusty_air_sdr_core::Error::Format(format!("\"{value}\" is not a number")))
        };
        match key {
            "confirm" => self.confirm = num()?.round().clamp(1.0, 5.0) as u32,
            "expiry" => self.expiry = num()?.clamp(10.0, 600.0),
            "threshold_db" => {
                self.threshold_db = num()?.clamp(3.0, 20.0);
                self.det.k_pulse = 10f64.powf(self.threshold_db / 10.0);
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
