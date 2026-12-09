// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SpotSrc {
    pub const ALL: [SpotSrc; 6] = [
        SpotSrc::Own,
        SpotSrc::Cluster,
        SpotSrc::Rbn,
        SpotSrc::Pota,
        SpotSrc::Sota,
        SpotSrc::PskReporter,
    ];
    pub fn name(self) -> &'static str {
        match self {
            SpotSrc::Own => "own",
            SpotSrc::Cluster => "cluster",
            SpotSrc::Rbn => "RBN",
            SpotSrc::Pota => "POTA",
            SpotSrc::Sota => "SOTA",
            SpotSrc::PskReporter => "PSK Reporter",
        }
    }
    pub fn bit(self) -> u32 {
        1 << self as u32
    }
}

impl Default for ExtSpot {
    fn default() -> Self {
        ExtSpot {
            src: SpotSrc::Cluster,
            call: String::new(),
            spotter: String::new(),
            freq_hz: 0.0,
            mode: String::new(),
            comment: String::new(),
            utc: 0.0,
            snr: -99,
            wpm: 0,
            reference: String::new(),
            ref_name: String::new(),
            grid: String::new(),
            spotter_grid: String::new(),
        }
    }
}

impl ExtSpot {
    pub fn band(&self) -> &'static str {
        band_name_for(self.freq_hz)
    }
}

pub(crate) fn call_like(c: &str) -> bool {
    if c.len() < 3 || c.len() > 16 {
        return false;
    }
    let (mut dig, mut let_) = (false, false);
    for ch in c.bytes() {
        if ch.is_ascii_digit() {
            dig = true;
        } else if ch.is_ascii_uppercase() {
            let_ = true;
        } else if ch != b'/' {
            return false;
        }
    }
    dig && let_
}

pub(super) fn number(s: &str) -> Option<f64> {
    s.parse::<f64>().ok().filter(|v| v.is_finite())
}

pub(super) fn grid_like(g: &str) -> bool {
    let u = g.to_ascii_uppercase();
    let b = u.as_bytes();
    if b.len() != 4 && b.len() != 6 {
        return false;
    }
    let ok4 = (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit();
    ok4 && (b.len() == 4 || ((b'A'..=b'X').contains(&b[4]) && (b'A'..=b'X').contains(&b[5])))
}

/// "2026-11-12T10:15:30", "...Z", "2026-11-12 10:15:30.123" -> Unix seconds; 0 when it does not read.
pub fn iso_utc(t: &str) -> f64 {
    let b = t.as_bytes();
    if b.len() < 16 || !t.is_char_boundary(16) {
        return 0.0;
    }
    let n = |a: usize, l: usize| -> Option<i64> {
        let s = t.get(a..a + l)?;
        if s.bytes().all(|c| c.is_ascii_digit()) {
            s.parse().ok()
        } else {
            None
        }
    };
    let (Some(y), Some(mo), Some(d), Some(h), Some(mi)) =
        (n(0, 4), n(5, 2), n(8, 2), n(11, 2), n(14, 2))
    else {
        return 0.0;
    };
    if b[4] != b'-' || b[7] != b'-' || (b[10] != b'T' && b[10] != b' ') || b[13] != b':' {
        return 0.0;
    }
    let mut sec = 0.0;
    if b.len() >= 19 && b[16] == b':' {
        sec = crate::util::atof(&t[17..]);
    }
    if y < 1970
        || !(1..=12).contains(&mo)
        || !(1..=31).contains(&d)
        || h > 23
        || mi > 59
        || !(0.0..61.0).contains(&sec)
    {
        return 0.0;
    }
    let date = format!("{y:04}{mo:02}{d:02}");
    crate::adif::adif_utc(&date, "") + (h * 3600 + mi * 60) as f64 + sec.floor()
}

/// The IARU band plans, simplified (Region 1; Region 2 for the Americas).
fn segments(region: u8) -> &'static [(f64, f64, SegUse)] {
    use SegUse::*;
    const R1: &[(f64, f64, SegUse)] = &[
        (1.81e6, 1.838e6, Cw),
        (1.838e6, 1.84e6, Narrow),
        (1.84e6, 2.0e6, All),
        (3.5e6, 3.57e6, Cw),
        (3.57e6, 3.6e6, Narrow),
        (3.6e6, 3.8e6, All),
        (5.3515e6, 5.354e6, Cw),
        (5.354e6, 5.366e6, All),
        (5.366e6, 5.3665e6, Narrow),
        (7.0e6, 7.04e6, Cw),
        (7.04e6, 7.05e6, Narrow),
        (7.05e6, 7.2e6, All),
        (10.1e6, 10.13e6, Cw),
        (10.13e6, 10.15e6, Narrow),
        (14.0e6, 14.07e6, Cw),
        (14.07e6, 14.099e6, Narrow),
        (14.099e6, 14.101e6, Beacon),
        (14.101e6, 14.35e6, All),
        (18.068e6, 18.095e6, Cw),
        (18.095e6, 18.109e6, Narrow),
        (18.109e6, 18.111e6, Beacon),
        (18.111e6, 18.168e6, All),
        (21.0e6, 21.07e6, Cw),
        (21.07e6, 21.149e6, Narrow),
        (21.149e6, 21.151e6, Beacon),
        (21.151e6, 21.45e6, All),
        (24.89e6, 24.915e6, Cw),
        (24.915e6, 24.929e6, Narrow),
        (24.929e6, 24.931e6, Beacon),
        (24.931e6, 24.99e6, All),
        (28.0e6, 28.07e6, Cw),
        (28.07e6, 28.19e6, Narrow),
        (28.19e6, 28.225e6, Beacon),
        (28.225e6, 29.3e6, All),
        (29.3e6, 29.51e6, Satellite),
        (29.51e6, 29.7e6, Fm),
        (50.0e6, 50.1e6, Cw),
        (50.1e6, 50.4e6, All),
        (50.4e6, 50.5e6, Beacon),
        (50.5e6, 52.0e6, All),
        (70.0e6, 70.5e6, All),
        (144.0e6, 144.025e6, Satellite),
        (144.025e6, 144.15e6, Narrow),
        (144.15e6, 144.4e6, All),
        (144.4e6, 144.491e6, Beacon),
        (144.491e6, 144.99e6, All),
        (144.99e6, 145.8e6, Fm),
        (145.8e6, 146.0e6, Satellite),
        (430.0e6, 432.0e6, All),
        (432.0e6, 432.025e6, Narrow),
        (432.4e6, 432.49e6, Beacon),
        (432.025e6, 432.6e6, All),
        (432.6e6, 435.0e6, Fm),
        (435.0e6, 438.0e6, Satellite),
        (438.0e6, 440.0e6, Fm),
    ];
    const R2: &[(f64, f64, SegUse)] = &[
        (1.8e6, 1.84e6, Narrow),
        (1.84e6, 2.0e6, All),
        (3.5e6, 3.58e6, Cw),
        (3.58e6, 3.6e6, Narrow),
        (3.6e6, 4.0e6, All),
        (5.3515e6, 5.3665e6, All),
        (7.0e6, 7.04e6, Cw),
        (7.04e6, 7.05e6, Narrow),
        (7.05e6, 7.3e6, All),
        (10.1e6, 10.13e6, Cw),
        (10.13e6, 10.15e6, Narrow),
        (14.0e6, 14.07e6, Cw),
        (14.07e6, 14.099e6, Narrow),
        (14.099e6, 14.101e6, Beacon),
        (14.101e6, 14.35e6, All),
        (18.068e6, 18.095e6, Cw),
        (18.095e6, 18.109e6, Narrow),
        (18.109e6, 18.111e6, Beacon),
        (18.111e6, 18.168e6, All),
        (21.0e6, 21.07e6, Cw),
        (21.07e6, 21.149e6, Narrow),
        (21.149e6, 21.151e6, Beacon),
        (21.151e6, 21.45e6, All),
        (24.89e6, 24.915e6, Cw),
        (24.915e6, 24.929e6, Narrow),
        (24.929e6, 24.931e6, Beacon),
        (24.931e6, 24.99e6, All),
        (28.0e6, 28.07e6, Cw),
        (28.07e6, 28.19e6, Narrow),
        (28.19e6, 28.225e6, Beacon),
        (28.225e6, 29.3e6, All),
        (29.3e6, 29.51e6, Satellite),
        (29.51e6, 29.7e6, Fm),
        (50.0e6, 50.1e6, Cw),
        (50.1e6, 54.0e6, All),
        (144.0e6, 144.1e6, Narrow),
        (144.1e6, 144.275e6, All),
        (144.275e6, 144.3e6, Beacon),
        (144.3e6, 145.8e6, All),
        (145.8e6, 146.0e6, Satellite),
        (146.0e6, 148.0e6, Fm),
        (420.0e6, 432.0e6, All),
        (432.0e6, 432.07e6, Narrow),
        (432.3e6, 432.4e6, Beacon),
        (432.07e6, 435.0e6, All),
        (435.0e6, 438.0e6, Satellite),
        (438.0e6, 450.0e6, Fm),
    ];
    if region == 2 { R2 } else { R1 }
}

/// The band-plan use at a frequency (region 2: the Americas; else region 1).
pub fn segment_at(region: u8, hz: f64) -> Option<SegUse> {
    segments(region)
        .iter()
        .find(|s| hz >= s.0 && hz < s.1)
        .map(|s| s.2)
}

/// The mode that a spot comment names, else a guess from the dials and the band plan; "" for none.
pub fn spot_mode_guess(comment: &str, hz: f64, region: u8) -> String {
    const NAMES: &[&str] = &[
        "FT8", "FT4", "FT2", "JS8", "WSPR", "Q65", "MSK144", "JT65", "JT9", "FST4", "CW", "RTTY",
        "PSK31", "PSK63", "PSK125", "OLIVIA", "SSTV", "FM", "AM", "MFSK", "THOR", "HELL", "DSTAR",
        "DMR", "C4FM", "M17", "FREEDV",
    ];
    for w0 in comment.to_ascii_uppercase().split_whitespace() {
        let w: String = w0.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
        match w.as_str() {
            "USB" | "LSB" | "SSB" => return "SSB".into(),
            "PSK" => return "PSK31".into(),
            "DV" => return "DSTAR".into(),
            _ => {}
        }
        if let Some(n) = NAMES.iter().find(|n| **n == w) {
            return (*n).into();
        }
    }
    for (_, ft8, ft4) in FT_DIALS {
        for (dial, name) in [(ft8, "FT8"), (ft4, "FT4")] {
            let d = dial * 1e6;
            if d > 0.0 && hz >= d && hz <= d + 3000.0 {
                return name.into();
            }
        }
    }
    match segment_at(region, hz) {
        Some(SegUse::Cw) => "CW".into(),
        Some(SegUse::Fm) => "FM".into(),
        Some(SegUse::All) if hz < 30e6 => "SSB".into(),
        _ => String::new(),
    }
}

/// Read a DX cluster or RBN line:
/// `DX de W3LPL:     14025.0  JA1ABC       CW 599 up 2      1234Z FN20`.
/// The time HHMMZ goes on the UTC day of `now_utc` (more than 10 minutes in
/// the future: yesterday). None when the line is not a spot.
pub fn parse_cluster_line(line: &str, now_utc: f64) -> Option<ExtSpot> {
    let line = line.trim();
    if line.len() < 20 || !line.get(..6)?.eq_ignore_ascii_case("DX de ") {
        return None;
    }
    let colon = line[6..].find(':')? + 6;
    let mut s = ExtSpot {
        spotter: line[6..colon].trim().to_ascii_uppercase(),
        ..ExtSpot::default()
    };
    if s.spotter.is_empty() {
        return None;
    }
    let w: Vec<&str> = line[colon + 1..].split_whitespace().collect();
    if w.len() < 2 {
        return None;
    }
    let khz = number(w[0]).filter(|k| (100.0..=1e7).contains(k))?;
    s.freq_hz = khz * 1e3;
    s.call = w[1].to_ascii_uppercase();
    if !call_like(&s.call) {
        return None;
    }
    let ti = (2..w.len()).rev().find(|&i| {
        let t = w[i].as_bytes();
        t.len() == 5 && (t[4] == b'Z' || t[4] == b'z') && t[..4].iter().all(u8::is_ascii_digit)
    });
    s.comment = w[2..ti.unwrap_or(w.len())].join(" ");
    if let Some(ti) = ti {
        if ti + 1 < w.len() && grid_like(w[ti + 1]) {
            s.spotter_grid = w[ti + 1].to_ascii_uppercase();
        }
        let hh: f64 = w[ti][..2].parse().ok()?;
        let mm: f64 = w[ti][2..4].parse().ok()?;
        if hh > 23.0 || mm > 59.0 {
            return None;
        }
        let mut t = (now_utc / 86_400.0).floor() * 86_400.0 + hh * 3600.0 + mm * 60.0;
        if t > now_utc + 600.0 {
            t -= 86_400.0;
        }
        s.utc = t;
    } else {
        s.utc = now_utc;
    }
    if s.spotter.len() > 2 && s.spotter.ends_with("-#") {
        s.src = SpotSrc::Rbn;
        let cw: Vec<String> = s
            .comment
            .to_ascii_uppercase()
            .split_whitespace()
            .map(String::from)
            .collect();
        if let Some(m) = cw.first() {
            s.mode = if m == "PSK" {
                "PSK31".into()
            } else {
                m.clone()
            };
        }
        for i in 1..cw.len() {
            if let Some(v) = number(&cw[i - 1]) {
                if cw[i] == "DB" {
                    s.snr = v.round() as i32;
                }
                if cw[i] == "WPM" {
                    s.wpm = v.round() as i32;
                }
            }
        }
        s.spotter.truncate(s.spotter.len() - 2);
    } else {
        s.src = SpotSrc::Cluster;
        s.mode = spot_mode_guess(&s.comment, s.freq_hz, 0);
    }
    Some(s)
}
