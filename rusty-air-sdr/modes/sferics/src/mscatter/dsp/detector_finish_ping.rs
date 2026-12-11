// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Detector {
    pub(super) fn finish_ping(&mut self, kn: usize, hop: usize) {
        let n = (self.last_above - self.start_frame + 1) as usize;
        self.active = false;
        self.pend = 0;
        if n >= 3 && n <= self.lv.len() {
            let hop_s = hop as f64 / self.rate;
            let mut ip = 0;
            for i in 0..n {
                if self.lv[i] > self.lv[ip] {
                    ip = i;
                }
            }
            let (mut sx, mut sy, mut sxx, mut sxy, mut m) = (0.0, 0.0, 0.0, 0.0, 0);
            for i in 0..n {
                if self.lv[i] as f64 >= self.thr - 6.0 {
                    let tx = (self.fr[i] - self.start_frame) as f64 * hop_s;
                    let y = self.dop[i] as f64;
                    sx += tx;
                    sy += y;
                    sxx += tx * tx;
                    sxy += tx * y;
                    m += 1;
                }
            }
            let mf = m as f64;
            let den = mf * sxx - sx * sx;
            let near = (0..n).filter(|&i| self.lv[i] >= self.lv[ip] - 8.0).count();
            let dur_s = n as f64 * hop_s;
            let np = n.min(PROFILE);
            let mut profile = vec![-10.0f32; np];
            for i in 0..n {
                let q = &mut profile[i * np / n];
                *q = q.max(self.lv[i]);
            }
            self.done.push(RawPing {
                start_s: (kn as f64 + self.start_frame as f64 * hop as f64 - kn as f64 / 2.0)
                    / self.rate,
                dur_s,
                peak_snr_db: self.lv[ip] as f64,
                doppler_hz: self.dop[ip] as f64,
                drift_hz_per_s: if m >= 4 && den > 1e-9 {
                    (mf * sxy - sx * sy) / den
                } else {
                    0.0
                },
                kind: i32::from(dur_s >= 1.5 && near * 2 >= n),
                profile,
            });
        }
        self.lv.clear();
        self.dop.clear();
        self.fr.clear();
    }
}

// ---------------------------------------------------------------------------------------------- counts, showers, CSV
/// Pings per UTC hour and per UTC day.
#[derive(Clone, Debug, Default)]
pub struct Counts {
    pub(super) hour: BTreeMap<i64, u32>,
    pub(super) day: BTreeMap<i64, u32>,
}

impl Counts {
    pub fn add(&mut self, utc: i64) {
        *self.hour.entry(utc.div_euclid(3600)).or_default() += 1;
        *self.day.entry(utc.div_euclid(86400)).or_default() += 1;
        while self.hour.len() > 24 * 60 {
            self.hour.pop_first();
        }
        while self.day.len() > 400 {
            self.day.pop_first();
        }
    }
    pub fn clear(&mut self) {
        self.hour.clear();
        self.day.clear();
    }
    /// (counts of the last 24 hours, oldest first; of the last 30 days; first hour start; first day start).
    pub fn fill(&self, now: i64) -> (Vec<u32>, Vec<u32>, i64, i64) {
        let h = now.div_euclid(3600);
        let d = now.div_euclid(86400);
        let mut hourly = vec![0; 24];
        let mut daily = vec![0; 30];
        for (&k, &v) in &self.hour {
            let a = h - k;
            if (0..24).contains(&a) {
                hourly[(23 - a) as usize] = v;
            }
        }
        for (&k, &v) in &self.day {
            let a = d - k;
            if (0..30).contains(&a) {
                daily[(29 - a) as usize] = v;
            }
        }
        (hourly, daily, (h - 23) * 3600, (d - 29) * 86400)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Shower {
    pub name: &'static str,
    /// Days from today to the peak (negative: past).
    pub peak_day_delta: i32,
    pub zhr: i32,
    pub active: bool,
    /// Radiant up in daylight: invisible to the eye, strong for radio.
    pub daytime: bool,
}

pub(super) fn doy_of(m: u32, d: u32) -> i32 {
    const CUM: [i32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    CUM[(m.clamp(1, 12) - 1) as usize] + d as i32
}

/// 1 .. 366
pub fn day_of_year(utc: i64) -> i32 {
    let (y, m, d) = civil(utc);
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    doy_of(m, d) + i32::from(leap && m > 2)
}

/// (name, peak month, day, start month, day, end month, day, ZHR, daytime): approximate dates and rates from the
/// IMO working list of meteor showers.
pub(super) type ShowerRow = (&'static str, u32, u32, u32, u32, u32, u32, i32, bool);
pub(super) const SHOWERS: [ShowerRow; 15] = [
    ("Quadrantids", 1, 4, 12, 28, 1, 12, 110, false),
    ("Lyrids", 4, 22, 4, 14, 4, 30, 18, false),
    ("Eta Aquariids", 5, 6, 4, 19, 5, 28, 50, false),
    ("Arietids", 6, 7, 5, 22, 7, 2, 30, true),
    ("Zeta Perseids", 6, 9, 5, 20, 7, 5, 40, true),
    ("Beta Taurids", 6, 28, 6, 5, 7, 17, 25, true),
    ("Southern Delta Aquariids", 7, 30, 7, 12, 8, 23, 25, false),
    ("Perseids", 8, 12, 7, 17, 8, 24, 100, false),
    ("Daytime Sextantids", 9, 27, 9, 9, 10, 9, 5, true),
    ("Orionids", 10, 21, 10, 2, 11, 7, 20, false),
    ("Southern Taurids", 11, 5, 9, 28, 12, 2, 5, false),
    ("Northern Taurids", 11, 12, 10, 20, 12, 10, 5, false),
    ("Leonids", 11, 17, 11, 6, 11, 30, 15, false),
    ("Geminids", 12, 14, 12, 4, 12, 20, 150, false),
    ("Ursids", 12, 22, 12, 17, 12, 26, 10, false),
];

/// The annual showers active around now or peaking within 45 days, nearest peak first.
pub fn showers(now: i64) -> Vec<Shower> {
    let (_, m, d) = civil(now);
    let today = doy_of(m, d);
    let wrap = |v: i32| {
        let v = v.rem_euclid(365);
        if v > 182 { v - 365 } else { v }
    };
    let mut out: Vec<Shower> = SHOWERS
        .iter()
        .filter_map(|&(name, pm, pd, sm, sd, em, ed, zhr, day)| {
            let delta = wrap(doy_of(pm, pd) - today);
            let s = doy_of(sm, sd);
            let len = (doy_of(em, ed) - s).rem_euclid(365);
            let off = (today - s).rem_euclid(365);
            let active = off <= len;
            (active || delta.abs() <= 45).then_some(Shower {
                name,
                peak_day_delta: delta,
                zhr,
                active,
                daytime: day,
            })
        })
        .collect();
    out.sort_by_key(|s| s.peak_day_delta.abs());
    out
}

pub fn csv_header() -> &'static str {
    "id,utc,duration_s,peak_snr_db,doppler_hz,drift_hz_per_s,type,beacon_hz\n"
}

pub(super) fn iso(utc: i64) -> String {
    let (y, m, d) = civil(utc);
    let s = utc.rem_euclid(86400);
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        s / 3600,
        s / 60 % 60,
        s % 60
    )
}

/// One ping as a CSV line; beacon_hz: the absolute frequency of the beacon line (0 unknown).
pub fn csv_line(id: u32, utc: i64, p: &RawPing, beacon_hz: f64) -> String {
    format!(
        "{id},{},{:.2},{:.1},{:+.1},{:+.1},{},{:.0}\n",
        iso(utc),
        p.dur_s,
        p.peak_snr_db,
        p.doppler_hz,
        p.drift_hz_per_s,
        if p.kind == 1 {
            "overdense"
        } else {
            "underdense"
        },
        beacon_hz
    )
}
