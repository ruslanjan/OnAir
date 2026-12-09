// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! "What is this station" on shortwave (port of core/src/general/sw_ident.cpp and swbc.cpp): an estimate from a
//! schedule file the user gives (EiBi style; none ships), the interval signals the user has taught (a melody that
//! repeats between programmes, found from the self-similarity of its 12-note chroma) and, in the C++, the language
//! from a speech model. Every answer is labelled estimated.

use crate::common::FftPlan;
use onair_core::Complex32;
use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct SchedEntry {
    pub khz: f64,
    /// UTC minutes of the day.
    pub start_min: i32,
    pub end_min: i32,
    /// Bit 0 Monday .. bit 6 Sunday.
    pub days: u8,
    pub station: String,
    pub lang: String,
    pub itu: String,
    pub target: String,
}

impl Default for SchedEntry {
    fn default() -> Self {
        SchedEntry {
            khz: 0.0,
            start_min: 0,
            end_min: 1440,
            days: 0x7F,
            station: String::new(),
            lang: String::new(),
            itu: String::new(),
            target: String::new(),
        }
    }
}

/// EiBi's language letters that the speech model's ISO codes correspond to (the common ones).
pub fn eibi_lang(l: &str) -> String {
    const M: [(&str, &str); 17] = [
        ("A", "ar"),
        ("E", "en"),
        ("F", "fr"),
        ("G", "de"),
        ("I", "it"),
        ("J", "ja"),
        ("K", "ko"),
        ("M", "zh"),
        ("P", "pt"),
        ("R", "ru"),
        ("S", "es"),
        ("T", "th"),
        ("TU", "tr"),
        ("RO", "ro"),
        ("PL", "pl"),
        ("CZ", "cs"),
        ("HN", "hi"),
    ];
    M.iter()
        .find(|m| m.0 == l)
        .map(|m| m.1.to_string())
        .unwrap_or_else(|| l.to_string())
}

/// EiBi days: "" every day, "1245" day numbers (1 Monday), "Mo-Fr" a range, "MoWeFr" names.
pub fn eibi_days(s: &str) -> u8 {
    if s.is_empty() {
        return 0x7F;
    }
    const NAMES: [&str; 7] = ["Mo", "Tu", "We", "Th", "Fr", "Sa", "Su"];
    let b = s.as_bytes();
    if b[0].is_ascii_digit() {
        let mut m = 0u8;
        for &c in b {
            if (b'1'..=b'7').contains(&c) {
                m |= 1 << (c - b'1');
            }
        }
        return if m != 0 { m } else { 0x7F };
    }
    if s.find('-') == Some(2) && s.len() >= 5 {
        let a = NAMES.iter().position(|n| s.get(0..2) == Some(*n));
        let z = NAMES.iter().position(|n| s.get(3..5) == Some(*n));
        if let (Some(a), Some(z)) = (a, z) {
            let mut m = 0u8;
            let mut i = a;
            loop {
                m |= 1 << i;
                if i == z {
                    break;
                }
                i = (i + 1) % 7;
            }
            return m;
        }
    }
    let mut m = 0u8;
    for (i, n) in NAMES.iter().enumerate() {
        if s.contains(n) {
            m |= 1 << i;
        }
    }
    if m != 0 { m } else { 0x7F }
}

/// The leading number of a string as C's strtod would read it (None when there is none).
fn lead_f64(s: &str) -> Option<f64> {
    let t = s.trim_start();
    let end = t
        .char_indices()
        .take_while(|&(i, c)| c.is_ascii_digit() || c == '.' || (i == 0 && (c == '-' || c == '+')))
        .last()
        .map(|(i, c)| i + c.len_utf8())?;
    (1..=end).rev().find_map(|k| t[..k].parse::<f64>().ok())
}

fn lead_i32(s: &str) -> Option<(i32, &str)> {
    let t = s.trim_start();
    let n = t.bytes().take_while(|c| c.is_ascii_digit()).count();
    if n == 0 || n > 6 {
        return None;
    }
    Some((t[..n].parse().ok()?, &t[n..]))
}

/// EiBi's semicolon CSV ("kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;...") to entries; lines
/// that are not entries (the header, blank lines) are skipped.
pub fn parse_eibi(text: &str) -> Vec<SchedEntry> {
    let mut out = Vec::new();
    for line in text.lines() {
        let f: Vec<&str> = line.trim_end_matches('\r').split(';').collect();
        if f.len() < 7 {
            continue;
        }
        let Some(khz) = lead_f64(f[0]) else { continue };
        if khz <= 0.0 || !khz.is_finite() {
            continue;
        }
        let mut e = SchedEntry {
            khz,
            ..Default::default()
        };
        if let Some((a, rest)) = lead_i32(f[1])
            && let Some(rest) = rest.strip_prefix('-')
            && let Some((b, _)) = lead_i32(rest)
        {
            e.start_min = a / 100 * 60 + a % 100;
            e.end_min = b / 100 * 60 + b % 100;
        }
        e.days = eibi_days(f[2]);
        e.itu = f[3].to_string();
        e.station = f[4].to_string();
        e.lang = eibi_lang(f[5]);
        e.target = f[6].to_string();
        out.push(e);
    }
    out
}

/// On the air at `minute` of the UTC day on `day` (0 Monday); a schedule may run past midnight.
pub fn on_air(e: &SchedEntry, minute: i32, day: u32) -> bool {
    if (e.days >> (day & 7)) & 1 == 0 {
        return false;
    }
    if e.end_min > e.start_min {
        minute >= e.start_min && minute < e.end_min
    } else {
        minute >= e.start_min || minute < e.end_min
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Guess {
    pub station: String,
    pub why: String,
    pub score: f32,
}

#[derive(Debug, Clone, Default)]
pub struct IdentInput {
    pub khz: f64,
    pub utc_minute: i32,
    pub weekday_mon0: u32,
    /// ISO 639-1 from a speech model; "" when none (the Rust port has none).
    pub language: String,
    pub language_prob: f32,
    pub interval_signal: bool,
    pub interval_print: Vec<f32>,
}

/// The schedule and the taught interval signals.
#[derive(Debug, Clone, Default)]
pub struct SwIdent {
    sched: Vec<SchedEntry>,
    taught: Vec<(String, Vec<f32>)>,
}

/// At most this many schedule entries are kept (an EiBi file has about 10 000).
pub const MAX_ENTRIES: usize = 200_000;

impl SwIdent {
    pub fn add_schedule(&mut self, e: Vec<SchedEntry>) {
        let room = MAX_ENTRIES.saturating_sub(self.sched.len());
        self.sched.extend(e.into_iter().take(room));
    }
    pub fn clear_schedule(&mut self) {
        self.sched.clear();
    }
    pub fn schedule_size(&self) -> usize {
        self.sched.len()
    }
    pub fn teach_interval(&mut self, name: &str, print: Vec<f32>) {
        if self.taught.len() < 1000 && !print.is_empty() {
            self.taught.push((name.to_string(), print));
        }
    }
    pub fn taught(&self) -> usize {
        self.taught.len()
    }
    /// The schedule entries within 2.5 kHz that are on the air now.
    pub fn on_now<'a>(
        &'a self,
        khz: f64,
        minute: i32,
        day: u32,
    ) -> impl Iterator<Item = &'a SchedEntry> + 'a {
        self.sched
            .iter()
            .filter(move |e| (e.khz - khz).abs() <= 2.5 && on_air(e, minute, day))
    }
    /// Best first; empty when nothing fits.
    pub fn guess(&self, inp: &IdentInput) -> Vec<Guess> {
        let mut out = Vec::new();
        for e in self.on_now(inp.khz, inp.utc_minute, inp.weekday_mon0) {
            let mut g = Guess {
                station: e.station.clone(),
                why: "schedule".into(),
                score: 0.6,
            };
            if !inp.language.is_empty() && !e.lang.is_empty() {
                if e.lang == inp.language {
                    g.score += 0.3 * (inp.language_prob + 0.2).min(1.0);
                    g.why += &format!(", language {}", inp.language);
                } else {
                    g.score -= 0.3;
                }
            }
            out.push(g);
        }
        if inp.interval_signal && !inp.interval_print.is_empty() {
            for (name, print) in &self.taught {
                let m = IntervalDetector::matches(print, &inp.interval_print);
                if m >= 0.75 {
                    out.push(Guess {
                        station: name.clone(),
                        why: "interval signal".into(),
                        score: 0.4 + 0.5 * m,
                    });
                }
            }
        }
        if out.is_empty() && !inp.language.is_empty() {
            out.push(Guess {
                station: format!("broadcast in {}", inp.language),
                why: "language".into(),
                score: 0.2,
            });
        }
        out.sort_by(|a, b| b.score.total_cmp(&a.score));
        out
    }
}

/// A signal that repeats over and over (an interval signal): found from the self-similarity of its 12-note chroma.
pub struct IntervalDetector {
    rate: usize,
    hop: usize,
    n: usize,
    buf: Vec<f32>,
    fill: usize,
    chroma: VecDeque<[f32; 12]>,
    period: f32,
    strength: f32,
    period_frames: usize,
    since: u64,
    fft: FftPlan,
    z: Vec<Complex32>,
}

impl IntervalDetector {
    pub fn new(rate: usize) -> IntervalDetector {
        let n = 1 << 13;
        IntervalDetector {
            rate: rate.clamp(8000, 192_000),
            hop: n / 2,
            n,
            buf: vec![0.0; n],
            fill: 0,
            chroma: VecDeque::new(),
            period: 0.0,
            strength: 0.0,
            period_frames: 0,
            since: 0,
            fft: FftPlan::new(n),
            z: vec![Complex32::default(); n],
        }
    }
    pub fn reset(&mut self) {
        self.fill = 0;
        self.chroma.clear();
        self.period = 0.0;
        self.strength = 0.0;
        self.period_frames = 0;
        self.since = 0;
    }
    pub fn repeating(&self) -> bool {
        self.strength >= 0.6
    }
    pub fn period_sec(&self) -> f32 {
        self.period
    }
    pub fn strength(&self) -> f32 {
        self.strength
    }

    pub fn push(&mut self, mut x: &[f32]) {
        while !x.is_empty() {
            let t = x.len().min(self.n - self.fill);
            for (d, &s) in self.buf[self.fill..self.fill + t].iter_mut().zip(&x[..t]) {
                *d = if s.is_finite() { s } else { 0.0 };
            }
            self.fill += t;
            x = &x[t..];
            if self.fill < self.n {
                continue;
            }
            let n = self.n;
            for i in 0..n {
                let w = 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos();
                self.z[i] = Complex32::new(self.buf[i] * w as f32, 0.0);
            }
            self.fft.run(&mut self.z);
            let mut c = [0f32; 12];
            let bin = self.rate as f64 / n as f64;
            let lo = (100.0 / bin) as usize;
            let hi = ((2500.0 / bin) as usize).min(n / 2);
            for k in lo.max(1)..hi {
                let midi = 69.0 + 12.0 * (k as f64 * bin / 440.0).log2();
                let nn = (midi.round() as i64).rem_euclid(12) as usize;
                c[nn] += self.z[k].norm_sqr();
            }
            let s: f64 = c.iter().map(|&v| (v as f64) * (v as f64)).sum();
            let nrm = s.max(1e-30).sqrt() as f32;
            c.iter_mut().for_each(|v| *v /= nrm);
            self.chroma.push_back(c);
            let cap = (60.0 * self.rate as f64 / self.hop as f64) as usize;
            while self.chroma.len() > cap {
                self.chroma.pop_front();
            }
            self.buf.copy_within(self.hop.., 0);
            self.fill = n - self.hop;
            self.since += 1;
            let every = ((self.rate / self.hop) * 2).max(1) as u64;
            if self.since.is_multiple_of(every) {
                self.analyse();
            }
        }
    }

    fn dot(a: &[f32; 12], b: &[f32; 12]) -> f64 {
        a.iter().zip(b).map(|(&x, &y)| x as f64 * y as f64).sum()
    }

    fn analyse(&mut self) {
        let n = self.chroma.len();
        let fr = self.rate as f64 / self.hop as f64;
        if n < (8.0 * fr) as usize {
            return;
        }
        let lo = (1.0 * fr) as usize;
        let hi = (n / 2).min((30.0 * fr) as usize);
        if hi < lo {
            return;
        }
        let mut sim = vec![0f32; hi + 1];
        let mut best = 0f32;
        for k in lo..=hi {
            let (mut sum, mut cnt) = (0.0, 0usize);
            let mut i = k;
            while i < n {
                sum += Self::dot(&self.chroma[i], &self.chroma[i - k]);
                cnt += 1;
                i += 2;
            }
            sim[k] = if cnt > 0 {
                (sum / cnt as f64) as f32
            } else {
                0.0
            };
            best = best.max(sim[k]);
        }
        // a melody repeats at every multiple of its loop: the shortest lag nearly as good as the best, at a local top
        let mut bk = 0;
        for k in lo..=hi {
            let top = (k == lo || sim[k] >= sim[k - 1]) && (k == hi || sim[k] >= sim[k + 1]);
            if top && sim[k] >= best - 0.04 {
                bk = k;
                break;
            }
        }
        if bk > 0 {
            best = sim[bk];
        }
        let (mut base, mut cnt) = (0.0, 0usize);
        let mut i = n / 2;
        while i < n {
            let mut j = 0;
            while j < n / 2 {
                base += Self::dot(&self.chroma[i], &self.chroma[j]);
                cnt += 1;
                j += 7;
            }
            i += 3;
        }
        let base = if cnt > 0 { base / cnt as f64 } else { 0.0 };
        self.strength = if bk > 0 {
            ((best as f64 - base) / (1.0 - base).max(1e-3)).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        if bk > 0 {
            self.period = (bk as f64 / fr) as f32;
            self.period_frames = bk;
        } else {
            self.period = 0.0;
            self.period_frames = 0;
        }
    }

    /// The melody as a chroma loop (for "teach this signal"), empty until repeating().
    pub fn fingerprint(&self) -> Vec<f32> {
        let p = self.period_frames;
        let n = self.chroma.len();
        if !self.repeating() || p == 0 || n < 2 * p {
            return Vec::new();
        }
        let mut fp = vec![0f32; p * 12];
        let mut reps = 0;
        let mut e = n;
        while e >= p {
            for i in 0..p {
                for m in 0..12 {
                    fp[i * 12 + m] += self.chroma[e - p + i][m];
                }
            }
            reps += 1;
            e -= p;
        }
        fp.iter_mut().for_each(|v| *v /= reps as f32);
        fp
    }

    /// 0..1, invariant to where the loop starts.
    pub fn matches(a: &[f32], b: &[f32]) -> f32 {
        if a.is_empty() || b.is_empty() || !a.len().is_multiple_of(12) || !b.len().is_multiple_of(12) {
            return 0.0;
        }
        let (na, nb) = (a.len() / 12, b.len() / 12);
        if na.abs_diff(nb) * 4 > na.max(nb) {
            return 0.0;
        }
        let mut best = 0.0f64;
        let n = na.min(nb);
        let mut sh = 0;
        while sh < nb {
            let (mut ab, mut aa, mut bb) = (0.0f64, 0.0f64, 0.0f64);
            for i in 0..n {
                for m in 0..12 {
                    let x = a[i * 12 + m] as f64;
                    let y = b[((i + sh) % nb) * 12 + m] as f64;
                    ab += x * y;
                    aa += x * x;
                    bb += y * y;
                }
            }
            best = best.max(ab / (aa * bb).max(1e-30).sqrt());
            sh += (nb / 256).max(1);
        }
        best as f32
    }
}

/// A shortwave broadcast band (ITU RR Art. 5, as the HFCC uses), kHz: the widest edges over the three regions.
pub struct SwBand {
    pub name: &'static str,
    pub start_khz: f64,
    pub end_khz: f64,
    pub tropical: bool,
}

pub const BANDS: [SwBand; 14] = [
    SwBand {
        name: "120 m",
        start_khz: 2300.0,
        end_khz: 2498.0,
        tropical: true,
    },
    SwBand {
        name: "90 m",
        start_khz: 3200.0,
        end_khz: 3400.0,
        tropical: true,
    },
    SwBand {
        name: "75 m",
        start_khz: 3900.0,
        end_khz: 4000.0,
        tropical: false,
    },
    SwBand {
        name: "60 m",
        start_khz: 4750.0,
        end_khz: 5060.0,
        tropical: true,
    },
    SwBand {
        name: "49 m",
        start_khz: 5900.0,
        end_khz: 6200.0,
        tropical: false,
    },
    SwBand {
        name: "41 m",
        start_khz: 7200.0,
        end_khz: 7450.0,
        tropical: false,
    },
    SwBand {
        name: "31 m",
        start_khz: 9400.0,
        end_khz: 9900.0,
        tropical: false,
    },
    SwBand {
        name: "25 m",
        start_khz: 11600.0,
        end_khz: 12100.0,
        tropical: false,
    },
    SwBand {
        name: "22 m",
        start_khz: 13570.0,
        end_khz: 13870.0,
        tropical: false,
    },
    SwBand {
        name: "19 m",
        start_khz: 15100.0,
        end_khz: 15800.0,
        tropical: false,
    },
    SwBand {
        name: "16 m",
        start_khz: 17480.0,
        end_khz: 17900.0,
        tropical: false,
    },
    SwBand {
        name: "15 m",
        start_khz: 18900.0,
        end_khz: 19020.0,
        tropical: false,
    },
    SwBand {
        name: "13 m",
        start_khz: 21450.0,
        end_khz: 21850.0,
        tropical: false,
    },
    SwBand {
        name: "11 m",
        start_khz: 25670.0,
        end_khz: 26100.0,
        tropical: false,
    },
];

pub fn band_at(khz: f64) -> Option<&'static SwBand> {
    BANDS
        .iter()
        .find(|b| khz >= b.start_khz && khz <= b.end_khz)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EIBI: &str = "kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;Remarks:135;P:35;Start:60;Stop:60;\r\n\
5955;0000-2400;;HOL;Radio Nederland test;D;Eu;;1;;\n\
9420;2200-0200;Mo-Fr;GRC;Voice of Greece;GR;Eu;;1;;\n\
9420.5;1200-1300;1357;CHN;China Radio International;E;Eu;;1;;\n\
6070;0800-1000;SaSu;D;Channel 292;E;WEu;;1;;\n\
nonsense line\n\
;1000-1100;;X;bad;E;Eu\n";

    #[test]
    fn parses_eibi() {
        let e = parse_eibi(EIBI);
        assert_eq!(e.len(), 4, "{e:?}");
        assert_eq!(e[0].khz, 5955.0);
        assert_eq!((e[0].start_min, e[0].end_min, e[0].days), (0, 1440, 0x7F));
        assert_eq!(e[0].lang, "D");
        assert_eq!(
            (e[1].start_min, e[1].end_min, e[1].days),
            (22 * 60, 120, 0b0011111)
        );
        assert_eq!(e[1].station, "Voice of Greece");
        assert_eq!(e[2].days, 0b1010101);
        assert_eq!(e[2].lang, "en");
        assert_eq!(e[3].days, 0b1100000);
        assert_eq!(eibi_days("Sa-Mo"), 0b1100001);
        assert_eq!(eibi_days("x"), 0x7F);
        assert_eq!(eibi_lang("TU"), "tr");
        assert!(parse_eibi("").is_empty());
        assert!(parse_eibi(";;;;;;;\n\u{0}\u{ffff};;;;;;\nx9420;;;;;;;\n-5;;;;;;\n").is_empty());
    }

    #[test]
    fn guesses_from_schedule_and_language() {
        let mut id = SwIdent::default();
        id.add_schedule(parse_eibi(EIBI));
        assert_eq!(id.schedule_size(), 4);
        // 9420 kHz on a Tuesday at 23:30 and at 01:00 (past midnight): Voice of Greece; Saturday: not on the air
        let mut inp = IdentInput {
            khz: 9421.0,
            utc_minute: 23 * 60 + 30,
            weekday_mon0: 1,
            ..Default::default()
        };
        let g = id.guess(&inp);
        assert_eq!(g.len(), 1, "{g:?}");
        assert_eq!(g[0].station, "Voice of Greece");
        assert!((g[0].score - 0.6).abs() < 1e-6 && g[0].why == "schedule");
        inp.utc_minute = 60;
        assert_eq!(id.guess(&inp).len(), 1);
        inp.weekday_mon0 = 5;
        assert!(id.guess(&inp).is_empty());
        // 12:30 on a Monday: CRI (9420.5) on the air too; English raises it, the other is lowered
        inp.weekday_mon0 = 0;
        inp.utc_minute = 12 * 60 + 30;
        inp.language = "en".into();
        inp.language_prob = 0.9;
        let g = id.guess(&inp);
        assert_eq!(g[0].station, "China Radio International");
        assert!((g[0].score - 0.9).abs() < 1e-6, "{g:?}");
        // 3 kHz away: nothing from the schedule, the language alone
        inp.khz = 9417.0;
        let g = id.guess(&inp);
        assert_eq!(g.len(), 1);
        assert_eq!(g[0].station, "broadcast in en");
        assert_eq!(band_at(9420.0).map(|b| b.name), Some("31 m"));
        assert!(band_at(10_000.0).is_none());
    }

    fn melody(rate: usize, secs: f64, notes: &[f64], note_len: f64, seed: u64) -> Vec<f32> {
        let mut rng = crate::common::Rng::new(seed);
        let mut ph = 0.0f64;
        (0..(secs * rate as f64) as usize)
            .map(|i| {
                let t = i as f64 / rate as f64;
                let f = notes[((t / note_len) as usize) % notes.len()];
                ph += std::f64::consts::TAU * f / rate as f64;
                (0.3 * ph.sin() + 0.05 * rng.gauss()) as f32
            })
            .collect()
    }

    #[test]
    fn interval_signal_found_and_matched() {
        let rate = 12_000;
        let tune = [523.25, 659.25, 783.99, 659.25, 587.33, 698.46, 880.0, 440.0];
        let mut d = IntervalDetector::new(rate);
        // a loop of 4.096 s: a whole number of analysis hops (the C++ detector measures in hops)
        let x = melody(rate, 40.0, &tune, 0.512, 1);
        for c in x.chunks(1000) {
            d.push(c);
        }
        assert!(d.repeating(), "strength {}", d.strength());
        assert!(
            (d.period_sec() - 4.096).abs() < 0.4,
            "period {}",
            d.period_sec()
        );
        let p1 = d.fingerprint();
        assert!(!p1.is_empty());
        // the same melody heard another time (started elsewhere in the loop): matches; another melody does not
        let mut d2 = IntervalDetector::new(rate);
        d2.push(&melody(rate, 41.3, &tune, 0.512, 2)[15_600..]);
        let p2 = d2.fingerprint();
        assert!(
            IntervalDetector::matches(&p1, &p2) >= 0.75,
            "{}",
            IntervalDetector::matches(&p1, &p2)
        );
        let mut id = SwIdent::default();
        id.teach_interval("Test melody", p1.clone());
        let g = id.guess(&IdentInput {
            khz: 1.0,
            interval_signal: true,
            interval_print: p2,
            ..Default::default()
        });
        assert_eq!(g.first().map(|g| g.station.as_str()), Some("Test melody"));
        // noise does not repeat
        let mut n = IntervalDetector::new(rate);
        let mut rng = crate::common::Rng::new(9);
        let x: Vec<f32> = (0..rate * 40).map(|_| rng.gauss() as f32).collect();
        n.push(&x);
        assert!(!n.repeating(), "noise strength {}", n.strength());
        assert!(n.fingerprint().is_empty());
        assert_eq!(IntervalDetector::matches(&[], &p1), 0.0);
        n.push(&[f32::NAN; 20_000]);
    }
}
