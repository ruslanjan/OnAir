// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The programme guide store (port of `EpgDb`, `core/src/tv/epg.cpp`): events per service (original_network_id,
//! transport_stream_id, service_id), bounded, expired, rescheduling-aware and searchable. Filled from the guide of
//! [`crate::demux::TsDemux`] (DVB EIT and ATSC PSIP alike) or from XMLTV ([`crate::iptv::xmltv`]).

use crate::demux::EpgEvent;
use std::collections::BTreeMap;

/// A service of a network.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ServiceKey {
    pub onid: u16,
    pub tsid: u16,
    pub sid: u16,
}

/// Bounds of the store.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EpgLimits {
    /// Events per service (the farthest in the future go first).
    pub max_per_service: usize,
    pub max_services: usize,
    /// Events that ended longer ago than this are expired.
    pub keep_past_sec: i64,
    /// Starts further ahead are refused.
    pub max_future_sec: i64,
}

impl Default for EpgLimits {
    fn default() -> Self {
        EpgLimits {
            max_per_service: 3000,
            max_services: 400,
            keep_past_sec: 3600,
            max_future_sec: 7 * 86400,
        }
    }
}

/// The guide database.
#[derive(Clone, Debug, Default)]
pub struct EpgDb {
    limits: EpgLimits,
    map: BTreeMap<ServiceKey, Vec<EpgEvent>>,
}

impl EpgDb {
    pub fn new(limits: EpgLimits) -> Self {
        EpgDb {
            limits,
            map: BTreeMap::new(),
        }
    }

    pub fn limits(&self) -> EpgLimits {
        self.limits
    }

    /// Add or replace an event (same event id); events of another id that overlap it are removed (rescheduled).
    /// `now` (Unix seconds, 0 = no check) refuses expired and far-future events. True when the store changed.
    pub fn ingest(&mut self, k: ServiceKey, ev: &EpgEvent, now: i64) -> bool {
        if ev.duration == 0 {
            return false;
        }
        if now > 0
            && (ev.end() < now - self.limits.keep_past_sec
                || ev.start > now + self.limits.max_future_sec)
        {
            return false;
        }
        if !self.map.contains_key(&k) && self.map.len() >= self.limits.max_services {
            return false;
        }
        let v = self.map.entry(k).or_default();
        if let Some(old) = v.iter().find(|e| e.event_id == ev.event_id)
            && old == ev
        {
            return false;
        }
        v.retain(|e| e.event_id != ev.event_id && (e.end() <= ev.start || e.start >= ev.end()));
        let at = v.partition_point(|e| e.start < ev.start);
        v.insert(at, ev.clone());
        if v.len() > self.limits.max_per_service {
            v.truncate(self.limits.max_per_service);
        }
        true
    }

    /// Take the guide of a demultiplexer (service id -> events). Returns the events that changed the store.
    pub fn ingest_demux(
        &mut self,
        onid: u16,
        tsid: u16,
        epg: &BTreeMap<u16, Vec<EpgEvent>>,
        now: i64,
    ) -> usize {
        let mut n = 0;
        for (&sid, evs) in epg {
            let k = ServiceKey { onid, tsid, sid };
            for e in evs {
                n += self.ingest(k, e, now) as usize;
            }
        }
        n
    }

    /// Remove expired events; returns how many.
    pub fn prune(&mut self, now: i64) -> usize {
        let mut n = 0;
        let lim = self.limits;
        for v in self.map.values_mut() {
            let before = v.len();
            v.retain(|e| e.end() >= now - lim.keep_past_sec && e.start <= now + lim.max_future_sec);
            n += before - v.len();
        }
        self.map.retain(|_, v| !v.is_empty());
        n
    }

    pub fn clear(&mut self) {
        self.map.clear();
    }

    pub fn services(&self) -> Vec<ServiceKey> {
        self.map.keys().copied().collect()
    }

    /// Events of a service, sorted by start.
    pub fn events(&self, k: &ServiceKey) -> &[EpgEvent] {
        self.map.get(k).map(|v| v.as_slice()).unwrap_or(&[])
    }

    /// Events overlapping `[from, to)`.
    pub fn events_between(&self, k: &ServiceKey, from: i64, to: i64) -> Vec<EpgEvent> {
        self.events(k)
            .iter()
            .filter(|e| e.start < to && e.end() > from)
            .cloned()
            .collect()
    }

    /// The event on at `now` and the one after it.
    pub fn now_next(&self, k: &ServiceKey, now: i64) -> (Option<&EpgEvent>, Option<&EpgEvent>) {
        let v = self.events(k);
        let i = v.partition_point(|e| e.start <= now);
        let cur = if i > 0 && v[i - 1].end() > now {
            Some(&v[i - 1])
        } else {
            None
        };
        (cur, v.get(i))
    }

    /// Events whose title or text contains `q` (case-insensitive), at most `max`.
    pub fn search(&self, q: &str, max: usize) -> Vec<(ServiceKey, EpgEvent)> {
        let q = q.to_lowercase();
        let mut out = Vec::new();
        for (k, v) in &self.map {
            for e in v {
                if out.len() >= max {
                    return out;
                }
                if e.title.to_lowercase().contains(&q) || e.text.to_lowercase().contains(&q) {
                    out.push((*k, e.clone()));
                }
            }
        }
        out
    }

    /// Number of events held.
    pub fn len(&self) -> usize {
        self.map.values().map(|v| v.len()).sum()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }
}

/// "YYYY-MM-DD hh:mm" of a Unix time (UTC).
pub fn format_utc(t: i64) -> String {
    let days = t.div_euclid(86400);
    let secs = t.rem_euclid(86400);
    // civil from days (H. Hinnant)
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + (m <= 2) as i64;
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}",
        secs / 3600,
        secs / 60 % 60
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(id: u16, start: i64, dur: u32, t: &str) -> EpgEvent {
        EpgEvent {
            event_id: id,
            start,
            duration: dur,
            title: t.into(),
            genre: -1,
            ..Default::default()
        }
    }

    #[test]
    fn store() {
        let mut db = EpgDb::default();
        let k = ServiceKey {
            onid: 1,
            tsid: 2,
            sid: 3,
        };
        let now = 1_800_000_000;
        assert!(db.ingest(k, &ev(1, now - 100, 1800, "A"), now));
        assert!(db.ingest(k, &ev(2, now + 1700, 1800, "B"), now));
        assert!(!db.ingest(k, &ev(2, now + 1700, 1800, "B"), now));
        let (c, n) = db.now_next(&k, now);
        assert_eq!(
            (c.unwrap().title.as_str(), n.unwrap().title.as_str()),
            ("A", "B")
        );
        // rescheduled: C overlaps B
        assert!(db.ingest(k, &ev(3, now + 1750, 600, "C"), now));
        assert_eq!(db.events(&k).len(), 2);
        assert!(!db.ingest(k, &ev(4, now + 30 * 86400, 60, "far"), now));
        assert_eq!(db.search("c", 10).len(), 1);
        assert_eq!(db.prune(now + 86400), 2);
        assert!(db.is_empty());
        assert_eq!(format_utc(0), "1970-01-01 00:00");
        assert_eq!(format_utc(1_700_000_000), "2023-11-14 22:13");
    }
}
