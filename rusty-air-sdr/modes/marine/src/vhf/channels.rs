// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Marine VHF channel plan, 156.000 to 162.025 MHz: channel numbers 1 to 88 with the ship and coast transmit
//! frequencies, the A / B designators, what each channel is for, and the regional plans (international, Europe,
//! Baltic Sea, USA, Canada). The table is data/marine_vhf_channels.csv (the same file as data/bandplans of the C++
//! app), compiled in. Port of core/src/marinevhf/marinevhf_channels.cpp.

use std::sync::LazyLock;

pub const CSV: &str = include_str!("../../data/marine_vhf_channels.csv");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Region {
    International = 0,
    Europe,
    Baltic,
    Usa,
    Canada,
}

pub const REGIONS: [Region; 5] = [
    Region::International,
    Region::Europe,
    Region::Baltic,
    Region::Usa,
    Region::Canada,
];
pub const REGION_CODES: [&str; 5] = ["INT", "EUR", "BAL", "USA", "CAN"];

impl Region {
    pub fn code(self) -> &'static str {
        REGION_CODES[self as usize]
    }
    pub fn name(self) -> &'static str {
        [
            "International (ITU)",
            "Europe",
            "Baltic Sea",
            "USA",
            "Canada",
        ][self as usize]
    }
    pub fn parse(code: &str) -> Option<Region> {
        REGION_CODES
            .iter()
            .position(|c| c.eq_ignore_ascii_case(code.trim()))
            .map(|i| REGIONS[i])
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Use {
    Voice,
    Dsc,
    Ais,
    LongRangeAis,
}

pub const DISTRESS: u32 = 1;
pub const CALLING: u32 = 1 << 1;
pub const SAR: u32 = 1 << 2;
pub const BRIDGE: u32 = 1 << 3;
pub const PORT: u32 = 1 << 4;
pub const INTERSHIP: u32 = 1 << 5;
pub const PUBLIC: u32 = 1 << 6;
pub const SAFETY_BROADCAST: u32 = 1 << 7;
pub const GOVERNMENT: u32 = 1 << 8;
pub const LOW_POWER: u32 = 1 << 9;

#[derive(Debug, Clone, PartialEq)]
pub struct Channel {
    pub number: u32,
    /// None, 'A' or 'B'.
    pub suffix: Option<char>,
    pub ship_mhz: f64,
    pub coast_mhz: f64,
    pub usage: Use,
    pub flags: u32,
    pub power_w: f64,
    pub name: String,
    pub purpose: String,
}

impl Channel {
    pub fn duplex(&self) -> bool {
        self.coast_mhz != self.ship_mhz
    }
    pub fn voice(&self) -> bool {
        self.usage == Use::Voice
    }
    pub fn has(&self, f: u32) -> bool {
        self.flags & f != 0
    }
    /// "16", "22A", "87B".
    pub fn label(&self) -> String {
        format!(
            "{}{}",
            self.number,
            self.suffix.map(String::from).unwrap_or_default()
        )
    }
    /// "16 Distress, safety, calling".
    pub fn title(&self) -> String {
        format!("{} {}", self.label(), self.name)
    }
    /// Both halves of a duplex pair, the one frequency of a simplex channel.
    pub fn listen_mhz(&self) -> Vec<f64> {
        if self.duplex() {
            vec![self.ship_mhz, self.coast_mhz]
        } else {
            vec![self.ship_mhz]
        }
    }
}

fn flags_from(s: &str) -> u32 {
    s.chars()
        .map(|c| match c {
            'd' => DISTRESS,
            'c' => CALLING,
            's' => SAR,
            'b' => BRIDGE,
            'p' => PORT,
            'i' => INTERSHIP,
            'e' => PUBLIC,
            'm' => SAFETY_BROADCAST,
            'g' => GOVERNMENT,
            'l' => LOW_POWER,
            _ => 0,
        })
        .fold(0, |a, b| a | b)
}

/// The rows of the data file, (region, channel); the errors as "line n: why".
pub fn parse_csv(text: &str) -> (Vec<(Region, Channel)>, Vec<String>) {
    let mut out = Vec::new();
    let mut errors = Vec::new();
    let mut header = true;
    for (ln, line) in text.lines().enumerate() {
        let line = line.trim_end_matches('\r');
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if header {
            header = false;
            continue;
        }
        let mut err = |m: &str| errors.push(format!("line {}: {m}", ln + 1));
        let f: Vec<&str> = line.split(';').collect();
        if f.len() != 10 {
            err("expected 10 fields");
            continue;
        }
        let Some(region) = Region::parse(f[0]) else {
            err("unknown region");
            continue;
        };
        let number: u32 = f[1].trim().parse().unwrap_or(0);
        if !(1..=88).contains(&number) {
            err("channel number out of range");
            continue;
        }
        let suffix = match f[2] {
            "" => None,
            "A" => Some('A'),
            "B" => Some('B'),
            _ => {
                err("bad suffix");
                continue;
            }
        };
        let ship_mhz: f64 = f[3].trim().parse().unwrap_or(0.0);
        let coast_mhz: f64 = f[4].trim().parse().unwrap_or(0.0);
        if !(156.0..=162.1).contains(&ship_mhz) || !(156.0..=162.1).contains(&coast_mhz) {
            err("frequency out of range");
            continue;
        }
        let usage = match f[5] {
            "V" => Use::Voice,
            "D" => Use::Dsc,
            "A" => Use::Ais,
            "L" => Use::LongRangeAis,
            _ => {
                err("unknown use");
                continue;
            }
        };
        out.push((
            region,
            Channel {
                number,
                suffix,
                ship_mhz,
                coast_mhz,
                usage,
                flags: flags_from(f[6]),
                power_w: f[7].trim().parse().unwrap_or(25.0),
                name: f[8].to_owned(),
                purpose: f[9].to_owned(),
            },
        ));
    }
    (out, errors)
}

static PLANS: LazyLock<[Vec<Channel>; 5]> = LazyLock::new(|| {
    let mut p: [Vec<Channel>; 5] = Default::default();
    for (r, c) in parse_csv(CSV).0 {
        p[r as usize].push(c);
    }
    for v in p.iter_mut() {
        v.sort_by(|a, b| a.number.cmp(&b.number).then(a.suffix.cmp(&b.suffix)));
    }
    p
});

/// All channels of a region, by number then suffix.
pub fn channels(r: Region) -> &'static [Channel] {
    &PLANS[r as usize]
}

pub fn find_channel(r: Region, number: u32, suffix: Option<char>) -> Option<&'static Channel> {
    channels(r)
        .iter()
        .find(|c| c.number == number && c.suffix == suffix)
}

/// "16", "ch 16", "Ch.16", "22a", "VHF 87B"; with no suffix and only lettered variants ("22" in the USA) the first.
pub fn find_label(r: Region, text: &str) -> Option<&'static Channel> {
    let t = text.to_ascii_lowercase();
    let t = t
        .replace("channel", "")
        .replace("vhf", "")
        .replace("ch", "");
    let s: String = t.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
    let digits: String = s.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() || digits.len() > 4 {
        return None;
    }
    let n: u32 = digits.parse().ok()?;
    let rest = &s[digits.len()..];
    let suf = match rest {
        "" => None,
        "a" => Some('A'),
        "b" => Some('B'),
        _ => return None,
    };
    find_channel(r, n, suf).or_else(|| {
        if suf.is_none() {
            channels(r).iter().find(|c| c.number == n)
        } else {
            None
        }
    })
}

/// The channel that transmits on this frequency (ship or coast side) within `tol_mhz`; the bool is true when it is
/// the coast side of a duplex pair.
pub fn find_frequency(r: Region, mhz: f64, tol_mhz: f64) -> Option<(&'static Channel, bool)> {
    let near = |a: f64| (a - mhz).abs() <= tol_mhz;
    let mut best: Option<(&Channel, bool)> = None;
    for c in channels(r) {
        if near(c.ship_mhz) {
            if best.is_none_or(|(b, _)| b.suffix > c.suffix) {
                best = Some((c, false));
            }
        } else if c.duplex() && near(c.coast_mhz) && best.is_none() {
            best = Some((c, true));
        }
    }
    if best.is_some()
        && let Some(c) = channels(r)
            .iter()
            .find(|c| !c.duplex() && c.suffix == Some('B') && near(c.ship_mhz))
    {
        best = Some((c, false));
    }
    best
}

/// Every distinct frequency of the region's voice channels, ascending.
pub fn voice_frequencies(r: Region) -> Vec<f64> {
    let mut f: Vec<f64> = channels(r)
        .iter()
        .filter(|c| c.voice())
        .flat_map(|c| c.listen_mhz())
        .collect();
    f.sort_by(f64::total_cmp);
    f.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    f
}

/// The next / previous voice channel in number order, wrapping round.
pub fn step_channel(r: Region, cur: Option<&Channel>, dir: i32) -> Option<&'static Channel> {
    let v: Vec<&Channel> = channels(r).iter().filter(|c| c.voice()).collect();
    if v.is_empty() {
        return None;
    }
    let Some(cur) = cur else {
        return Some(if dir >= 0 { v[0] } else { v[v.len() - 1] });
    };
    let n = v.len();
    if let Some(i) = v
        .iter()
        .position(|c| c.number == cur.number && c.suffix == cur.suffix)
    {
        return Some(if dir >= 0 {
            v[(i + 1) % n]
        } else {
            v[(i + n - 1) % n]
        });
    }
    let i = v.iter().position(|c| c.number > cur.number).unwrap_or(n);
    Some(if dir >= 0 {
        v[i % n]
    } else {
        v[(i + n - 1) % n]
    })
}

/// A channel number from the text of a DSC call ("VHF ch 16", "VHF ch 1016 (ship simplex)", "16"); 0 when none.
pub fn channel_from_dsc_text(text: &str) -> u32 {
    let t = text.to_ascii_lowercase();
    if t.contains("mf/hf") || t.contains("khz") || t.contains("mhz") {
        return 0;
    }
    let from = t.find("ch").unwrap_or(0);
    let digits: String = t[from..]
        .chars()
        .skip_while(|c| !c.is_ascii_digit())
        .take_while(|c| c.is_ascii_digit())
        .collect();
    if digits.is_empty() || digits.len() > 5 {
        return 0;
    }
    let n = digits.parse::<u32>().unwrap_or(0) % 100;
    if (1..=88).contains(&n) { n } else { 0 }
}

/// The ITU rule: ship transmit frequency of channel n (1 .. 28, 60 .. 88), MHz; 0 outside the plan.
pub fn itu_ship_mhz(n: u32) -> f64 {
    let v = match n {
        1..=28 => 156.050 + 0.05 * f64::from(n - 1),
        60..=88 => 156.025 + 0.05 * f64::from(n - 60),
        _ => return 0.0,
    };
    (v * 1000.0).round() / 1000.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plan() {
        assert!(parse_csv(CSV).1.is_empty(), "{:?}", parse_csv(CSV).1);
        for r in REGIONS {
            assert!(channels(r).len() > 50);
        }
        let c16 = find_label(Region::International, "Ch 16").unwrap();
        assert!((c16.ship_mhz - 156.8).abs() < 1e-9 && c16.has(DISTRESS));
        assert_eq!(
            find_frequency(Region::International, 156.8, 0.0005)
                .unwrap()
                .0
                .number,
            16
        );
        assert_eq!(find_label(Region::Usa, "22").unwrap().label(), "22A");
        let (c, coast) = find_frequency(Region::International, 160.65, 0.0005).unwrap();
        assert!(coast && c.number == 1);
        assert_eq!(
            find_frequency(Region::International, 161.975, 0.0005)
                .unwrap()
                .0
                .label(),
            "87B"
        );
        assert_eq!(itu_ship_mhz(16), 156.8);
        assert_eq!(itu_ship_mhz(60), 156.025);
        assert_eq!(channel_from_dsc_text("VHF ch 1016 (ship simplex)"), 16);
        assert_eq!(channel_from_dsc_text("2182 kHz"), 0);
        let s = step_channel(Region::International, Some(c16), 1).unwrap();
        assert!(s.number > 16);
        assert!(!voice_frequencies(Region::Europe).is_empty());
    }
}
