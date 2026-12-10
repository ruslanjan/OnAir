// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN network health (port of `dect2/lorawan/lorawan_health.h`), from
//! the frames that this receiver hears. Nothing is decrypted: only the MAC
//! header, DevAddr, FCnt and the radio settings are used.
//!  - joins: requests and accepts per hour; a device that sends
//!    `join_storm` requests in 30 minutes cannot join; an hour with many
//!    requests and no accept;
//!  - frame counter per device: the share of uplinks lost on the way to
//!    this receiver, repeats and counter restarts;
//!  - spreading-factor mix: a finding when the SF11 + SF12 share doubles.
//!
//! Pure logic, no clock: times are Unix seconds.

use std::collections::{BTreeMap, VecDeque};

/// The MAC message types.
pub const JOIN_REQUEST: u8 = 0;
pub const JOIN_ACCEPT: u8 = 1;
pub const REJOIN: u8 = 6;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LwHealthFrame {
    pub t: f64,
    /// 0 join request, 1 join accept, 2 unconfirmed up, 3 unconfirmed
    /// down, 4 confirmed up, 5 confirmed down, 6 rejoin.
    pub mtype: u8,
    /// Data frames: 8 hex digits.
    pub dev_addr: String,
    /// Join requests.
    pub dev_eui: String,
    /// The 16-bit counter of data frames.
    pub fcnt: Option<u32>,
    /// 0 = FSK.
    pub sf: u8,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LwDeviceHealth {
    pub id: String,
    pub frames: u32,
    pub repeats: u32,
    pub lost: u32,
    pub restarts: u32,
    pub joins: u32,
    pub last_fcnt: Option<u32>,
    pub first: f64,
    pub last: f64,
    loss_alerted: bool,
}

impl LwDeviceHealth {
    pub fn loss_pct(&self) -> f64 {
        let e = f64::from(self.frames) + f64::from(self.lost);
        if e > 0.0 { 100.0 * f64::from(self.lost) / e } else { 0.0 }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LwFinding {
    pub kind: &'static str,
    pub key: String,
    pub text: String,
    pub severity: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LwHour {
    pub hour: i64,
    pub join_req: u32,
    pub join_acc: u32,
    pub up: u32,
    pub down: u32,
    sf: [u32; 13],
}

/// The most devices followed (the one not heard for the longest time is dropped).
const MAX_DEVICES: usize = 5000;

pub struct LorawanHealth {
    pub join_storm: usize,
    pub loss_pct: f64,
    pub loss_min_frames: u32,
    pub no_accept_min: u32,
    pub alert_cooldown_sec: f64,
    hours: BTreeMap<i64, LwHour>,
    dev: BTreeMap<String, LwDeviceHealth>,
    join_times: BTreeMap<String, VecDeque<f64>>,
    last_alert: BTreeMap<String, f64>,
    last_hour: i64,
}

impl Default for LorawanHealth {
    fn default() -> Self {
        LorawanHealth {
            join_storm: 5,
            loss_pct: 30.0,
            loss_min_frames: 30,
            no_accept_min: 10,
            alert_cooldown_sec: 6.0 * 3600.0,
            hours: BTreeMap::new(),
            dev: BTreeMap::new(),
            join_times: BTreeMap::new(),
            last_alert: BTreeMap::new(),
            last_hour: 0,
        }
    }
}

impl LorawanHealth {
    fn device(&mut self, id: &str, t: f64) -> &mut LwDeviceHealth {
        if !self.dev.contains_key(id) && self.dev.len() >= MAX_DEVICES {
            let old = self.dev.values().min_by(|a, b| a.last.total_cmp(&b.last)).map(|d| d.id.clone());
            if let Some(o) = old {
                self.dev.remove(&o);
                self.join_times.remove(&o);
            }
        }
        self.dev.entry(id.to_string()).or_insert_with(|| LwDeviceHealth { id: id.to_string(), first: t, ..Default::default() })
    }

    /// One frame with a good CRC. Findings are appended to `out`.
    pub fn add(&mut self, f: &LwHealthFrame, out: &mut Vec<LwFinding>) {
        let h = (f.t / 3600.0).floor() as i64;
        while self.hours.len() > 48 && self.hours.first_key_value().is_some_and(|(k, _)| *k < h) {
            self.hours.pop_first();
        }
        let hr = self.hours.entry(h).or_insert(LwHour { hour: h, ..Default::default() });
        hr.sf[if (5..=12).contains(&f.sf) { usize::from(f.sf) } else { 0 }] += 1;
        match f.mtype {
            JOIN_REQUEST | REJOIN => {
                hr.join_req += 1;
                let id = if f.dev_eui.is_empty() { "?".to_string() } else { f.dev_eui.clone() };
                let d = self.device(&id, f.t);
                d.joins += 1;
                d.last = f.t;
                d.frames += 1;
                let q = self.join_times.entry(id.clone()).or_default();
                q.push_back(f.t);
                while q.front().is_some_and(|x| f.t - x > 1800.0) {
                    q.pop_front();
                }
                let n = q.len();
                if n >= self.join_storm {
                    let text = format!("LoRaWAN device {id} sent {n} join requests in 30 min: it cannot join");
                    self.alert(out, f.t, "lorawan_join_storm", &id, 1, text);
                }
            }
            JOIN_ACCEPT => hr.join_acc += 1,
            2..=5 if !f.dev_addr.is_empty() => {
                let up = f.mtype == 2 || f.mtype == 4;
                if up {
                    hr.up += 1;
                    if let Some(c) = f.fcnt {
                        self.counter(f, c, out);
                    }
                } else {
                    hr.down += 1;
                }
            }
            _ => {}
        }
        // an hour that ended with requests but no accepts
        if h != self.last_hour {
            if let Some(p) = self.hours.get(&self.last_hour)
                && p.join_req >= self.no_accept_min
                && p.join_acc == 0
            {
                let text = format!("{} LoRaWAN join requests and no join accept heard in the last hour", p.join_req);
                self.alert(out, f.t, "lorawan_no_accepts", "network", 0, text);
            }
            self.last_hour = h;
            self.sf_shift(f.t, out);
        }
    }

    /// The share (0 .. 1) of frames per SF (index 0 = FSK) in the last
    /// `hours` hours before `now`.
    pub fn sf_mix(&self, now: f64, hours: i64) -> [f64; 13] {
        let cur = (now / 3600.0).floor() as i64;
        let mut m = [0.0; 13];
        for x in self.hours.values().filter(|x| x.hour > cur - hours && x.hour <= cur) {
            for (a, b) in m.iter_mut().zip(x.sf) {
                *a += f64::from(b);
            }
        }
        let n: f64 = m.iter().sum();
        if n > 0.0 {
            m.iter_mut().for_each(|v| *v /= n);
        }
        m
    }

    pub fn hours(&self) -> Vec<LwHour> {
        self.hours.values().copied().collect()
    }

    /// The devices, the highest loss first.
    pub fn devices(&self) -> Vec<LwDeviceHealth> {
        let mut v: Vec<LwDeviceHealth> = self.dev.values().cloned().collect();
        v.sort_by(|a, b| b.loss_pct().total_cmp(&a.loss_pct()));
        v
    }

    fn alert(&mut self, out: &mut Vec<LwFinding>, t: f64, kind: &'static str, key: &str, severity: u8, text: String) {
        let k = format!("{kind}|{key}");
        if self.last_alert.get(&k).is_some_and(|x| t - x < self.alert_cooldown_sec) {
            return;
        }
        if self.last_alert.len() > 2 * MAX_DEVICES {
            self.last_alert.clear();
        }
        self.last_alert.insert(k, t);
        out.push(LwFinding { kind, key: key.to_string(), text, severity });
    }

    fn counter(&mut self, f: &LwHealthFrame, fcnt: u32, out: &mut Vec<LwFinding>) {
        let (limit, min_frames) = (self.loss_pct, self.loss_min_frames);
        let d = self.device(&f.dev_addr, f.t);
        d.last = f.t;
        let c = fcnt & 0xFFFF;
        let Some(prev) = d.last_fcnt else {
            d.frames += 1;
            d.last_fcnt = Some(c);
            return;
        };
        let step = (c + 65536 - prev) % 65536;
        if step == 0 {
            d.repeats += 1;
            return;
        }
        d.frames += 1;
        d.last_fcnt = Some(c);
        if step > 1000 {
            d.restarts += 1; // a restart (or a long absence): not counted as loss
            return;
        }
        d.lost += step - 1;
        if d.loss_alerted && d.loss_pct() < limit * 0.5 {
            d.loss_alerted = false; // reported one time until it gets better
        }
        if !d.loss_alerted && d.frames + d.lost >= min_frames && d.loss_pct() >= limit {
            d.loss_alerted = true;
            let text = format!(
                "LoRaWAN device {}: {:.0} % of its uplinks not heard ({} of {})",
                f.dev_addr,
                d.loss_pct(),
                d.lost,
                d.frames + d.lost
            );
            self.alert(out, f.t, "lorawan_loss", &f.dev_addr, 0, text);
        }
    }

    fn sf_shift(&mut self, now: f64, out: &mut Vec<LwFinding>) {
        let cur = (now / 3600.0).floor() as i64;
        let Some(last) = self.hours.get(&(cur - 1)) else { return };
        let slow = |x: &LwHour| f64::from(x.sf[11] + x.sf[12]);
        let all = |x: &LwHour| f64::from(x.sf.iter().sum::<u32>());
        let (n1, s1) = (all(last), slow(last));
        let before = self.hours.values().filter(|x| x.hour < cur - 1 && x.hour >= cur - 25);
        let (nd, sd) = before.fold((0.0, 0.0), |a, x| (a.0 + all(x), a.1 + slow(x)));
        if n1 < 20.0 || nd < 100.0 {
            return;
        }
        let (a, b) = (s1 / n1, sd / nd);
        if a >= 2.0 * b && a - b >= 0.15 {
            let text = format!(
                "LoRaWAN SF11/SF12 share {:.0} % in the last hour, {:.0} % before: devices falling back to slow rates",
                a * 100.0,
                b * 100.0
            );
            self.alert(out, now, "lorawan_sf_shift", "network", 0, text);
        }
    }
}
