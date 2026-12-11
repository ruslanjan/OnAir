// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for WalkConfig {
    fn default() -> Self {
        WalkConfig {
            range_db: 25.0,
            attack: 0.6,
            decay: 0.2,
            spur: SpurConfig::default(),
        }
    }
}

impl Walk {
    pub fn new(cfg: WalkConfig) -> Walk {
        Walk {
            cfg,
            ..Default::default()
        }
    }

    pub(super) fn ignored(&self, f: f64, bin: f64) -> bool {
        self.ignore
            .iter()
            .any(|g| (f - g.freq_hz).abs() <= g.bw_hz.max(2.0 * bin))
    }

    pub fn add(&mut self, s: &Sweep, pos: Option<(f64, f64)>) -> Reading {
        self.last = s.clone();
        let mut r = Reading {
            time: s.time_sec,
            floor_db: s.floor_overall_db,
            pos,
            ..Default::default()
        };
        let (mut p, mut cnt) = (0.0, 0usize);
        for i in 0..s.bins() {
            if !self.ignored(s.freq_of(i), s.bin_hz) && s.db[i].is_finite() {
                p += 10f64.powf(s.db[i] as f64 / 10.0);
                cnt += 1;
            }
        }
        r.power_db = if cnt > 0 {
            (10.0 * (p / cnt as f64).max(1e-30).log10()) as f32
        } else {
            -150.0
        };
        if !self.have {
            self.smoothed = r.power_db;
            self.min_smoothed = r.power_db;
            self.have = true;
        } else {
            let a = if r.power_db > self.smoothed {
                self.cfg.attack
            } else {
                self.cfg.decay
            };
            self.smoothed += (a * (r.power_db - self.smoothed) as f64) as f32;
            self.min_smoothed = self.min_smoothed.min(self.smoothed);
        }
        r.level_db = r.power_db - self.reference_db();
        self.meter = (((self.smoothed - self.reference_db()) as f64) / self.cfg.range_db.max(1.0))
            .clamp(0.0, 1.0) as f32;
        let use_: Vec<Spur> = find_spurs(s, &self.cfg.spur)
            .into_iter()
            .filter(|x| !self.ignored(x.freq_hz, s.bin_hz))
            .collect();
        for x in &use_ {
            if x.level_db > r.peak_db {
                r.peak_db = x.level_db;
                r.peak_hz = x.freq_hz;
            }
        }
        let mut bc = 0.0;
        for f in classify(&use_, &find_humps(s, &[], 4.0, 400e3), s.bin_hz) {
            if f.confidence > bc {
                bc = f.confidence;
                r.kind = f.kind;
            }
        }
        self.recent.push_back(r.power_db);
        if self.recent.len() > 6 {
            self.recent.pop_front();
        }
        if self.rd.len() >= MAX_READINGS {
            self.rd.remove(0);
        }
        self.rd.push(r);
        r
    }

    /// The quiet level: the smoothed power now is 0 dB.
    pub fn set_reference_now(&mut self) {
        if self.have {
            self.reference = self.smoothed;
            self.manual_ref = true;
        }
    }
    pub fn clear_reference(&mut self) {
        self.manual_ref = false;
    }
    /// The spurs seen now are normal: left out of the power from now on.
    pub fn ignore_now(&mut self) {
        self.ignore = find_spurs(&self.last, &self.cfg.spur);
        self.recent.clear();
        self.have = false;
        self.manual_ref = false;
    }
    pub fn clear_ignore(&mut self) {
        self.ignore.clear();
    }
    pub fn clear(&mut self) {
        self.rd.clear();
        self.recent.clear();
        self.have = false;
        self.manual_ref = false;
        self.meter = 0.0;
        self.smoothed = 0.0;
        self.min_smoothed = 0.0;
    }
    /// 0 (quiet) .. 1 (loud).
    pub fn meter(&self) -> f32 {
        self.meter
    }
    pub fn smoothed_db(&self) -> f32 {
        self.smoothed
    }
    pub fn reference_db(&self) -> f32 {
        if self.manual_ref {
            self.reference
        } else {
            self.min_smoothed
        }
    }
    /// +1 louder, -1 quieter, 0 steady.
    pub fn trend(&self) -> i32 {
        if self.recent.len() < 6 {
            return 0;
        }
        let r = &self.recent;
        let a = (r[3] + r[4] + r[5]) / 3.0;
        let b = (r[0] + r[1] + r[2]) / 3.0;
        if a - b > 1.0 {
            1
        } else if a - b < -1.0 {
            -1
        } else {
            0
        }
    }
    pub fn readings(&self) -> &[Reading] {
        &self.rd
    }
    pub fn loudest(&self) -> Option<usize> {
        (0..self.rd.len()).max_by(|&a, &b| self.rd[a].power_db.total_cmp(&self.rd[b].power_db))
    }

    pub fn csv(&self) -> String {
        let mut s = String::from(
            "time_utc,unix_time,latitude,longitude,power_dbfs,level_db,floor_dbfs,strongest_spur_hz,strongest_spur_db,source\n",
        );
        for r in &self.rd {
            let pos = r
                .pos
                .map(|(la, lo)| format!("{la:.6},{lo:.6}"))
                .unwrap_or_else(|| ",".into());
            s.push_str(&format!(
                "{},{:.0},{},{:.2},{:.2},{:.2},{:.0},{:.1},{}\n",
                iso_time(r.time),
                r.time,
                pos,
                r.power_db,
                r.level_db,
                r.floor_db,
                r.peak_hz,
                r.peak_db,
                r.kind.name()
            ));
        }
        s
    }

    /// One waypoint per reading with a position.
    pub fn gpx(&self) -> String {
        let mut s = String::from(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"RustyAirSDR interference hunter\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n",
        );
        for r in &self.rd {
            if let Some((la, lo)) = r.pos {
                s.push_str(&format!("<wpt lat=\"{la:.6}\" lon=\"{lo:.6}\"><time>{}</time><name>{:+.1} dB</name><desc>{}, strongest spur {:.4} MHz</desc></wpt>\n", iso_time(r.time), r.level_db, r.kind.name(), r.peak_hz / 1e6));
            }
        }
        s.push_str("</gpx>\n");
        s
    }
}

/// UTC time as ISO 8601 (seconds).
pub fn iso_time(t: f64) -> String {
    let secs = if t.is_finite() { t.floor() as i64 } else { 0 };
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    // Civil from days (H. Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem / 60 % 60,
        rem % 60
    )
}

fn nmea_angle(v: &str, hemi: &str, deg_digits: usize) -> Option<f64> {
    if v.len() < deg_digits + 2 || hemi.is_empty() || !v.is_char_boundary(deg_digits) {
        return None;
    }
    let deg: f64 = v[..deg_digits].parse().ok()?;
    let min: f64 = v[deg_digits..].parse().ok()?;
    let r = deg + min / 60.0;
    Some(if hemi.starts_with(['S', 'W']) { -r } else { r })
}

/// GGA or RMC of any talker; the checksum is checked when there is one.
pub fn parse_nmea(line: &str) -> Option<GpsFix> {
    let line = line.trim_end_matches(['\r', '\n', ' ']);
    if line.len() < 8 || !line.starts_with('$') {
        return None;
    }
    let (body, sum) = match line.find('*') {
        Some(st) => (&line[1..st], Some(&line[st + 1..])),
        None => (&line[1..], None),
    };
    if let Some(sum) = sum {
        let x = body.bytes().fold(0u8, |a, b| a ^ b);
        let want = u8::from_str_radix(sum.get(..2)?, 16).ok()?;
        if want != x {
            return None;
        }
    }
    let f: Vec<&str> = body.split(',').collect();
    if f[0].len() < 5 {
        return None;
    }
    let ty = &f[0][f[0].len() - 3..];
    let utc = |t: &str| -> f64 {
        if t.len() >= 6 && t.is_char_boundary(2) && t.is_char_boundary(4) {
            let h: f64 = t[..2].parse().unwrap_or(0.0);
            let m: f64 = t[2..4].parse().unwrap_or(0.0);
            let s: f64 = t[4..].parse().unwrap_or(0.0);
            h * 3600.0 + m * 60.0 + s
        } else {
            -1.0
        }
    };
    let mut fix = GpsFix::default();
    if ty == "GGA" && f.len() >= 8 {
        let la = nmea_angle(f[2], f[3], 2);
        let lo = nmea_angle(f[4], f[5], 3);
        fix.utc_sec = utc(f[1]);
        fix.sats = f[7].parse().unwrap_or(0);
        fix.valid = f[6].parse::<u32>().unwrap_or(0) > 0 && la.is_some() && lo.is_some();
        fix.lat = la.unwrap_or(0.0);
        fix.lon = lo.unwrap_or(0.0);
        return Some(fix);
    }
    if ty == "RMC" && f.len() >= 7 {
        let la = nmea_angle(f[3], f[4], 2);
        let lo = nmea_angle(f[5], f[6], 3);
        fix.utc_sec = utc(f[1]);
        fix.valid = f[2] == "A" && la.is_some() && lo.is_some();
        fix.lat = la.unwrap_or(0.0);
        fix.lon = lo.unwrap_or(0.0);
        return Some(fix);
    }
    None
}
