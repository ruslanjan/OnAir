// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tracker book: which tracker advertisements have been heard, for how long and how close, and which of them stay with the
//! receiver. Bookkeeping on signal time only. Port of core/src/bletrk/bletrk_book.cpp.
//!
//! A tracker follows when it has been heard for at least `alert_sec`, in at least `min_presence` of the minutes in that span, and was
//! near in at least `min_near` of the seconds it was heard. Rotating addresses are chained: a new advertiser of the same kind that
//! appears within `link_gap_sec` of another going silent, at a similar level, continues that tracker.

use super::proto::{Detection, KINDS, Kind};

pub const HIST: usize = 24;
pub const MAX: usize = 200;
pub const ALERT_MAX: usize = 50;
pub const FORGET_SEC: f64 = 1800.0;

#[derive(Clone, Debug)]
pub struct Config {
    pub alert_sec: f64,
    pub near_dbfs: f32,
    pub forget_sec: f64,
    pub min_presence: f64,
    pub min_near: f64,
    pub link_gap_sec: f64,
    pub link_db: f32,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            alert_sec: 600.0,
            near_dbfs: -60.0,
            forget_sec: FORGET_SEC,
            min_presence: 0.6,
            min_near: 0.5,
            link_gap_sec: 20.0,
            link_db: 8.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Tracker {
    pub id: u32,
    pub label: String,
    pub kind: Kind,
    pub separated: bool,
    pub status: i32,
    pub rssi: f32,
    pub rssi_avg: f32,
    pub rssi_peak: f32,
    pub trend: i32,
    pub proximity: i32,
    pub near_frac: f32,
    pub presence: f32,
    pub rssi_hist: Vec<f32>,
    pub first: f64,
    pub last: f64,
    pub packets: u64,
    pub addresses: u32,
    pub following: bool,
    pub alerted: bool,
}

#[derive(Clone, Debug)]
pub struct Alert {
    pub sec: f64,
    pub kind: Kind,
    pub minutes: f64,
    pub rssi_avg: f32,
    pub text: String,
}

#[derive(Clone)]
struct Rec {
    t: Tracker,
    addr: String,
    tail: String,
    bucket: f64,
    secs: u32,
    near_secs: u32,
    last_minute: i64,
    minutes: u32,
    hist_t0: f64,
    hist_sum: f64,
    hist_n: u32,
    silent_linked: bool,
}

fn hash32(s: &str) -> u32 {
    let mut h = 2_166_136_261u32;
    for c in s.bytes() {
        h ^= u32::from(c);
        h = h.wrapping_mul(16_777_619);
    }
    if h == 0 { 1 } else { h }
}

fn tail(a: &str) -> String {
    if a.len() >= 5 {
        a[a.len() - 5..].to_string()
    } else {
        a.to_string()
    }
}

#[derive(Default)]
pub struct Book {
    pub cfg: Config,
    recs: Vec<Rec>,
    pub alerts: Vec<Alert>,
}

impl Book {
    pub fn new() -> Self {
        Self::default()
    }

    fn proximity(&self, avg: f32) -> i32 {
        if avg >= self.cfg.near_dbfs {
            2
        } else if avg >= self.cfg.near_dbfs - 6.0 {
            1
        } else {
            0
        }
    }

    /// One tracker advertisement. Returns true when it is a tracker not heard before (not a rotation of a known one).
    pub fn hear(&mut self, addr: &str, d: &Detection, rssi: f32, sec: f64) -> bool {
        let mut fresh = false;
        let at = match self
            .recs
            .iter()
            .position(|r| !r.silent_linked && r.addr == addr)
        {
            Some(i) => i,
            None => {
                let mut link: Option<usize> = None;
                let mut best_gap = 1e9;
                for (i, o) in self.recs.iter().enumerate() {
                    if o.silent_linked || o.t.kind != d.kind {
                        continue;
                    }
                    let gap = sec - o.t.last;
                    if !(0.0..=self.cfg.link_gap_sec).contains(&gap) {
                        continue;
                    }
                    if (o.t.rssi_avg - rssi).abs() > self.cfg.link_db {
                        continue;
                    }
                    if gap < best_gap {
                        best_gap = gap;
                        link = Some(i);
                    }
                }
                match link {
                    Some(l) if best_gap >= 1.0 => {
                        let o = &mut self.recs[l];
                        o.silent_linked = true;
                        let mut n = o.clone();
                        o.t.last = -1e9;
                        n.silent_linked = false;
                        n.addr = addr.to_string();
                        n.tail = tail(addr);
                        n.t.addresses += 1;
                        n.t.id = hash32(&format!("{addr}#{}", n.t.addresses));
                        n.t.rssi = rssi;
                        self.recs.push(n);
                    }
                    _ => {
                        if self.recs.len() >= MAX {
                            let old = (0..self.recs.len())
                                .min_by(|&a, &b| {
                                    self.recs[a].t.last.total_cmp(&self.recs[b].t.last)
                                })
                                .unwrap_or(0);
                            self.recs.remove(old);
                        }
                        fresh = true;
                        self.recs.push(Rec {
                            t: Tracker {
                                id: hash32(addr),
                                kind: d.kind,
                                status: -1,
                                first: sec,
                                rssi_avg: rssi,
                                rssi_peak: rssi,
                                addresses: 1,
                                ..Tracker::default()
                            },
                            addr: addr.to_string(),
                            tail: tail(addr),
                            bucket: -1.0,
                            secs: 0,
                            near_secs: 0,
                            last_minute: -1,
                            minutes: 0,
                            hist_t0: -1.0,
                            hist_sum: 0.0,
                            hist_n: 0,
                            silent_linked: false,
                        });
                    }
                }
                self.recs.len() - 1
            }
        };
        let near = self.cfg.near_dbfs;
        let r = &mut self.recs[at];
        let t = &mut r.t;
        t.kind = d.kind;
        if d.separated {
            t.separated = true;
        }
        if d.status >= 0 {
            t.status = d.status;
        }
        t.rssi = rssi;
        t.rssi_avg = if t.packets == 0 {
            rssi
        } else {
            0.9 * t.rssi_avg + 0.1 * rssi
        };
        t.rssi_peak = t.rssi_peak.max(rssi);
        t.packets += 1;
        t.last = sec;
        let sb = sec.floor();
        if sb != r.bucket {
            r.bucket = sb;
            r.secs += 1;
            if t.rssi_avg >= near {
                r.near_secs += 1;
            }
        }
        let mn = (sec / 60.0) as i64;
        if mn != r.last_minute {
            r.last_minute = mn;
            r.minutes += 1;
        }
        if r.hist_t0 < 0.0 {
            r.hist_t0 = sec;
        }
        r.hist_sum += f64::from(rssi);
        r.hist_n += 1;
        if sec - r.hist_t0 >= 10.0 {
            t.rssi_hist.push((r.hist_sum / f64::from(r.hist_n)) as f32);
            if t.rssi_hist.len() > HIST {
                t.rssi_hist.remove(0);
            }
            r.hist_t0 = sec;
            r.hist_sum = 0.0;
            r.hist_n = 0;
        }
        t.label = format!("{} ..{}", t.kind.short(), r.tail);
        fresh
    }

    /// Housekeeping, about every quarter second: levels, trends, following, forgetting. New alerts are returned (once per tracker).
    pub fn tick(&mut self, sec: f64) -> Vec<Alert> {
        let mut fresh = Vec::new();
        let cfg = self.cfg.clone();
        let mut drop = false;
        for i in 0..self.recs.len() {
            let prox = {
                let r = &self.recs[i];
                if sec - r.t.last > cfg.forget_sec || r.silent_linked {
                    drop = true;
                    continue;
                }
                self.proximity(r.t.rssi_avg)
            };
            let r = &mut self.recs[i];
            let t = &mut r.t;
            t.proximity = prox;
            t.near_frac = if r.secs > 0 {
                r.near_secs as f32 / r.secs as f32
            } else {
                0.0
            };
            let span = ((t.last / 60.0) as i64 - (t.first / 60.0) as i64 + 1) as f64;
            t.presence = if span > 0.0 {
                (f64::from(r.minutes) / span).min(1.0) as f32
            } else {
                0.0
            };
            let h = t.rssi_hist.len();
            if h >= 4 {
                let k = (h / 2).min(3);
                let (mut a, mut b) = (0f32, 0f32);
                for j in 0..k {
                    a += t.rssi_hist[h - 1 - j];
                    b += t.rssi_hist[h - 1 - k - j];
                }
                let dd = (a - b) / k as f32;
                t.trend = if dd >= 3.0 {
                    1
                } else if dd <= -3.0 {
                    -1
                } else {
                    0
                };
            }
            let dwell = t.last - t.first;
            t.following = sec - t.last < 60.0
                && dwell >= cfg.alert_sec
                && f64::from(t.presence) >= cfg.min_presence
                && f64::from(t.near_frac) >= cfg.min_near;
            if t.following && !t.alerted {
                t.alerted = true;
                let minutes = dwell / 60.0;
                let a = Alert {
                    sec,
                    kind: t.kind,
                    minutes,
                    rssi_avg: t.rssi_avg,
                    text: format!(
                        "Unwanted tracking: a {} tracker has stayed near you for {minutes:.0} min ({} address{})",
                        t.kind.name(),
                        t.addresses,
                        if t.addresses == 1 { "" } else { "es" }
                    ),
                };
                self.alerts.insert(0, a.clone());
                self.alerts.truncate(ALERT_MAX);
                fresh.push(a);
            }
        }
        if drop {
            self.recs
                .retain(|r| !r.silent_linked && sec - r.t.last <= cfg.forget_sec);
        }
        fresh
    }

    /// The trackers (following first, then the longest staying), the counts heard in the last minute and in the window, and how many
    /// follow.
    pub fn list(&self, sec: f64) -> (Vec<Tracker>, [u32; KINDS], [u32; KINDS], u32) {
        let mut v: Vec<Tracker> = self
            .recs
            .iter()
            .filter(|r| !r.silent_linked)
            .map(|r| r.t.clone())
            .collect();
        let mut now = [0; KINDS];
        let mut win = [0; KINDS];
        let mut following = 0;
        for t in &v {
            let k = t.kind as usize;
            win[k] += 1;
            if sec - t.last < 60.0 {
                now[k] += 1;
            }
            if t.following {
                following += 1;
            }
        }
        v.sort_by(|a, b| {
            b.following
                .cmp(&a.following)
                .then((b.last - b.first).total_cmp(&(a.last - a.first)))
        });
        (v, now, win, following)
    }

    pub fn clear(&mut self) {
        self.recs.clear();
        self.alerts.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn det(k: Kind) -> Detection {
        Detection {
            kind: k,
            status: -1,
            ..Detection::default()
        }
    }

    #[test]
    fn follows_and_rotates() {
        let mut b = Book::new();
        // a near tag for 12 minutes, rotating its address after 7 (silent 5 s in between)
        let mut alerts = Vec::new();
        let mut t = 0.0;
        while t < 720.0 {
            let addr = if t < 420.0 {
                "AA:BB:CC:DD:EE:01"
            } else {
                "11:22:33:44:55:02"
            };
            if !(420.0 - 5.0..420.0).contains(&t) {
                b.hear(addr, &det(Kind::FindMy), -50.0, t);
            }
            // a far one passing by for a minute
            if (100.0..160.0).contains(&t) {
                b.hear("99:99:99:99:99:99", &det(Kind::Tile), -80.0, t);
            }
            alerts.extend(b.tick(t));
            t += 2.0;
        }
        assert_eq!(alerts.len(), 1, "{alerts:?}");
        assert!(alerts[0].text.contains("Apple Find My") && alerts[0].text.contains("2 addresses"));
        let (v, now, win, f) = b.list(t);
        assert_eq!(f, 1);
        assert_eq!(v.len(), 2);
        assert!(v[0].following && v[0].label.starts_with("Find My .."));
        assert_eq!(now[Kind::FindMy as usize], 1);
        assert_eq!(win[Kind::Tile as usize], 1);
        // forgotten after the window
        b.tick(t + FORGET_SEC + 1.0);
        assert!(b.list(t + FORGET_SEC + 1.0).0.is_empty());
    }
}
