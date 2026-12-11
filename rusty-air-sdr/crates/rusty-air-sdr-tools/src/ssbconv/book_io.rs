// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The export, the timeline, the call signs in transcribed text, the
//! auto-listen choice, the sweep plan for narrow radios and the WAV clip
//! bytes (port of the rest of `book.cpp`).

use super::{Conversation, ConversationBook, Filter, Side, SortBy, s_text};
use serde_json::json;

/// "2026-10-31 14:03:07" (UTC).
pub fn fmt_time(t: f64) -> String {
    if !t.is_finite() {
        return String::new();
    }
    let s = t.floor() as i64;
    let (days, sec) = (s.div_euclid(86400), s.rem_euclid(86400));
    // civil from days (H. Hinnant)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        sec / 3600,
        sec / 60 % 60,
        sec % 60
    )
}

fn is_call(s: &str) -> bool {
    let b = s.as_bytes();
    if !(3..=7).contains(&b.len()) {
        return false;
    }
    let Some(d) = b.iter().rposition(u8::is_ascii_digit) else {
        return false;
    };
    if d == 0 || d + 1 >= b.len() || d > 2 {
        return false;
    }
    if !b[..d].iter().all(u8::is_ascii_alphanumeric) || !b[..d].iter().any(u8::is_ascii_alphabetic)
    {
        return false;
    }
    let suf = b.len() - d - 1;
    (1..=3).contains(&suf) && b[d + 1..].iter().all(u8::is_ascii_alphabetic)
}

fn phonetic(w: &str) -> Option<char> {
    const NATO: [&str; 26] = [
        "alpha", "bravo", "charlie", "delta", "echo", "foxtrot", "golf", "hotel", "india",
        "juliett", "kilo", "lima", "mike", "november", "oscar", "papa", "quebec", "romeo",
        "sierra", "tango", "uniform", "victor", "whiskey", "xray", "yankee", "zulu",
    ];
    const DIG: [&str; 10] = [
        "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
    ];
    if let Some(i) = NATO.iter().position(|&n| n == w) {
        return Some((b'A' + i as u8) as char);
    }
    match w {
        "alfa" => return Some('A'),
        "juliet" => return Some('J'),
        "x-ray" => return Some('X'),
        "niner" => return Some('9'),
        _ => {}
    }
    DIG.iter()
        .position(|&n| n == w)
        .map(|i| (b'0' + i as u8) as char)
}

/// Call signs in transcribed text ("W1ABC", "whiskey one alpha bravo
/// charlie"), upper case, in order, without duplicates.
pub fn find_amateur_callsigns(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut add = |c: String| {
        if !out.contains(&c) {
            out.push(c);
        }
    };
    let tok: Vec<String> = text
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '-'))
        .filter(|t| !t.is_empty())
        .map(str::to_ascii_lowercase)
        .collect();
    let mut i = 0;
    while i < tok.len() {
        let mut run = String::new();
        let mut j = i;
        while j < tok.len() {
            if let Some(p) = phonetic(&tok[j]) {
                run.push(p);
            } else if tok[j].len() == 1 && tok[j].as_bytes()[0].is_ascii_alphanumeric() {
                run.push(tok[j].as_bytes()[0].to_ascii_uppercase() as char);
            } else {
                break;
            }
            j += 1;
        }
        if j - i >= 4 && is_call(&run) {
            add(run);
            i = j;
            continue;
        }
        let up = tok[i].to_ascii_uppercase();
        if is_call(&up) {
            add(up);
        }
        i = if j > i { j } else { i + 1 };
    }
    out
}

/// One bar of the timeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bar {
    pub t0: f64,
    pub t1: f64,
    pub id: u32,
    pub side: Side,
    pub favorite: bool,
}

/// One row of the timeline (one frequency).
#[derive(Debug, Clone, PartialEq)]
pub struct TimelineRow {
    pub dial_hz: f64,
    pub label: String,
    pub bars: Vec<Bar>,
}

fn all_filter() -> Filter {
    Filter {
        show_muted: true,
        ..Filter::default()
    }
}

impl ConversationBook {
    /// The list as CSV.
    pub fn to_csv(&self) -> String {
        let mut o = String::from(
            "id,frequency_mhz,sideband,band,service,start_utc,last_voice_utc,duration_s,talk_s,overs,speakers,kind,snr_db,snr_max_db,s_meter,trend_db_per_min,active,favorite,clues\n",
        );
        for c in self.list(&all_filter(), SortBy::Start) {
            o += &format!(
                "{},{:.4},{},{},\"{}\",{},{},{:.0},{:.0},{},{},{},{:.1},{:.1},{},{:.1},{},{},\"{}\"\n",
                c.id,
                c.dial_hz / 1e6,
                c.side.name(),
                c.band,
                c.service,
                fmt_time(c.start_t),
                fmt_time(c.last_voice_t),
                c.last_voice_t - c.start_t,
                c.talk_sec,
                c.overs,
                c.speakers,
                c.kind.name(),
                c.snr_db,
                c.snr_max_db,
                s_text(c.snr_db),
                c.snr_trend_db_per_min,
                u8::from(c.active && !c.ended),
                u8::from(c.favorite),
                c.clues.join(" ")
            );
        }
        o
    }

    /// The list as JSON.
    pub fn to_json(&self) -> String {
        let list: Vec<serde_json::Value> = self
            .list(&all_filter(), SortBy::Start)
            .iter()
            .map(conv_json)
            .collect();
        json!({ "source": rusty_air_sdr_core::FORK_NAME, "kind": "ssb-conversations", "conversations": list }).to_string() + "\n"
    }

    /// Rows per frequency, bars for the last `hours`.
    pub fn timeline(&self, now: f64, hours: f64) -> Vec<TimelineRow> {
        let t0 = now - hours * 3600.0;
        let mut rows: Vec<TimelineRow> = Vec::new();
        for c in self
            .conv
            .iter()
            .filter(|c| !c.muted && c.last_voice_t >= t0)
        {
            let ri = match rows
                .iter()
                .position(|r| (r.dial_hz - c.dial_hz).abs() <= self.o.freq_tol_hz)
            {
                Some(i) => i,
                None => {
                    rows.push(TimelineRow {
                        dial_hz: c.dial_hz,
                        label: c.label(),
                        bars: Vec::new(),
                    });
                    rows.len() - 1
                }
            };
            for &(a, b) in c.segments.iter().filter(|s| s.1 >= t0) {
                rows[ri].bars.push(Bar {
                    t0: a.max(t0),
                    t1: b,
                    id: c.id,
                    side: c.side,
                    favorite: c.favorite,
                });
            }
        }
        rows.sort_by(|a, b| a.dial_hz.total_cmp(&b.dial_hz));
        rows
    }
}

/// One conversation as JSON (the export and the metadata of a clip).
pub fn conv_json(c: &Conversation) -> serde_json::Value {
    json!({
        "id": c.id, "freq_hz": c.dial_hz.round(), "sideband": c.side.name(), "band": c.band, "service": c.service,
        "start": c.start_t.round(), "last_voice": c.last_voice_t.round(), "talk_s": (c.talk_sec * 10.0).round() / 10.0,
        "overs": c.overs, "speakers": c.speakers, "kind": c.kind.name(), "snr_db": (c.snr_db * 10.0).round() / 10.0,
        "snr_max_db": (c.snr_max_db * 10.0).round() / 10.0, "s_meter": s_text(c.snr_db),
        "trend_db_per_min": (c.snr_trend_db_per_min * 10.0).round() / 10.0, "active": c.active && !c.ended, "ended": c.ended,
        "favorite": c.favorite, "clues": c.clues,
        "overs_list": c.over_list.iter().map(|o| json!({"t0": o.t0, "t1": o.t1, "speaker": o.speaker})).collect::<Vec<_>>(),
    })
}

/// Auto-listen: the best active conversation, with hold, skip and a fade.
#[derive(Debug, Clone)]
pub struct AutoListen {
    pub enabled: bool,
    /// Keep the current conversation while it lasts.
    pub hold: bool,
    pub switch_delay_sec: f64,
    pub fade_sec: f64,
    cur: Option<u32>,
    skipped: Vec<u32>,
    quiet_since: Option<f64>,
    switch_t: f64,
}

impl Default for AutoListen {
    fn default() -> Self {
        AutoListen {
            enabled: false,
            hold: false,
            switch_delay_sec: 2.5,
            fade_sec: 0.6,
            cur: None,
            skipped: Vec::new(),
            quiet_since: None,
            switch_t: -1e9,
        }
    }
}

impl AutoListen {
    /// The conversation to listen to now. Call about every 0.25 s.
    pub fn update(&mut self, b: &ConversationBook, now: f64) -> Option<u32> {
        self.skipped
            .retain(|&id| b.find(id).is_some_and(|c| !c.ended));
        let c = self.cur.and_then(|id| b.find(id)).filter(|c| !c.ended);
        if self.cur.is_some() && c.is_none() {
            self.cur = None;
            self.quiet_since = None;
        }
        if let Some(c) = c {
            if self.hold || !self.enabled && !c.active {
                return self.cur;
            }
            if c.active {
                self.quiet_since = None;
                return self.cur;
            }
            let qs = *self.quiet_since.get_or_insert(now);
            if now - qs >= self.switch_delay_sec
                && let Some(best) = b.best_active(&self.skipped)
                && Some(best) != self.cur
            {
                self.cur = Some(best);
                self.switch_t = now;
                self.quiet_since = None;
            }
            return self.cur;
        }
        if self.enabled
            && let Some(best) = b.best_active(&self.skipped)
        {
            self.cur = Some(best);
            self.switch_t = now;
            self.quiet_since = None;
        }
        self.cur
    }

    /// The user pressed Skip: not this one again until it ends.
    pub fn skip(&mut self, current: u32) {
        if self.skipped.len() < 256 {
            self.skipped.push(current);
        }
        if self.cur == Some(current) {
            self.cur = None;
            self.quiet_since = None;
        }
    }

    /// The user pressed Listen: that one.
    pub fn select(&mut self, id: u32, now: f64) {
        self.cur = Some(id);
        self.switch_t = now;
        self.quiet_since = None;
    }

    /// 0 .. 1: the fade of the volume while switching.
    pub fn gain(&self, now: f64) -> f64 {
        let mut g = if self.fade_sec > 0.0 {
            ((now - self.switch_t) / self.fade_sec).clamp(0.0, 1.0)
        } else {
            1.0
        };
        if let Some(qs) = self.quiet_since
            && self.enabled
            && !self.hold
        {
            let x = (now - (qs + self.switch_delay_sec - self.fade_sec)) / self.fade_sec.max(0.05);
            g *= (1.0 - x).clamp(0.0, 1.0);
        }
        g
    }

    pub fn current(&self) -> Option<u32> {
        self.cur
    }
}

/// A range for the band scanner.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepRange {
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub name: &'static str,
}

/// The HF amateur bands and the maritime and aviation blocks.
pub fn default_sweep_ranges() -> Vec<SweepRange> {
    [
        (1.8e6, 2.0e6, "160 m"),
        (3.5e6, 4.0e6, "80 m"),
        (5.3e6, 5.41e6, "60 m"),
        (7.0e6, 7.2e6, "40 m"),
        (14.0e6, 14.35e6, "20 m"),
        (18.068e6, 18.168e6, "17 m"),
        (21.0e6, 21.45e6, "15 m"),
        (24.89e6, 24.99e6, "12 m"),
        (26.965e6, 27.405e6, "CB"),
        (28.0e6, 29.7e6, "10 m"),
        (4.0e6, 4.438e6, "Maritime 4 MHz"),
        (6.2e6, 6.525e6, "Maritime 6 MHz"),
        (8.1e6, 8.815e6, "Maritime 8 MHz"),
        (5.45e6, 5.73e6, "Aviation 5 MHz"),
        (8.815e6, 9.04e6, "Aviation 9 MHz"),
    ]
    .into_iter()
    .map(|(lo_hz, hi_hz, name)| SweepRange { lo_hz, hi_hz, name })
    .collect()
}

/// The steps and the dwell of a scan for a radio narrower than the band.
#[derive(Debug, Clone)]
pub struct SweepPlanner {
    centres: Vec<(f64, usize)>,
    ranges: Vec<SweepRange>,
    dwell: f64,
    max_dwell: f64,
    step_start: Option<f64>,
    idx: usize,
}

impl SweepPlanner {
    pub fn new(ranges: Vec<SweepRange>, span_hz: f64, dwell_sec: f64, max_dwell_sec: f64) -> Self {
        let span = if span_hz.is_finite() {
            span_hz.max(1000.0)
        } else {
            1000.0
        };
        let step = (span * 0.8).max(1000.0);
        let mut centres = Vec::new();
        for (r, x) in ranges.iter().enumerate() {
            if x.hi_hz - x.lo_hz <= span {
                centres.push((0.5 * (x.lo_hz + x.hi_hz), r));
                continue;
            }
            let mut c = x.lo_hz + span / 2.0;
            while c - span / 2.0 < x.hi_hz && centres.len() < 100_000 {
                centres.push((c.min(x.hi_hz - span / 2.0), r));
                if c >= x.hi_hz - span / 2.0 {
                    break;
                }
                c += step;
            }
        }
        SweepPlanner {
            centres,
            ranges,
            dwell: dwell_sec,
            max_dwell: max_dwell_sec,
            step_start: None,
            idx: 0,
        }
    }

    /// Where the radio should be now.
    pub fn centre_hz(&self) -> f64 {
        self.centres.get(self.idx).map_or(0.0, |c| c.0)
    }

    pub fn range_name(&self) -> &str {
        self.centres
            .get(self.idx)
            .map_or("", |c| self.ranges[c.1].name)
    }

    pub fn steps(&self) -> usize {
        self.centres.len()
    }

    pub fn index(&self) -> usize {
        self.idx
    }

    /// About once a second. True when the radio must retune.
    pub fn update(&mut self, now: f64, active_signals: usize) -> bool {
        if self.centres.is_empty() {
            return false;
        }
        let Some(s) = self.step_start else {
            self.step_start = Some(now);
            return true;
        };
        let lim = if active_signals > 0 {
            self.max_dwell
        } else {
            self.dwell
        };
        if now - s >= lim {
            self.idx = (self.idx + 1) % self.centres.len();
            self.step_start = Some(now);
            return true;
        }
        false
    }
}

/// A 16-bit mono WAV of audio (the clip of a conversation).
pub fn wav_bytes(pcm: &[f32], rate: u32) -> Vec<u8> {
    let n = pcm.len().min(u32::MAX as usize / 2 - 64) as u32;
    let mut b = Vec::with_capacity(44 + n as usize * 2);
    b.extend_from_slice(b"RIFF");
    b.extend_from_slice(&(36 + n * 2).to_le_bytes());
    b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&rate.to_le_bytes());
    b.extend_from_slice(&(rate * 2).to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data");
    b.extend_from_slice(&(n * 2).to_le_bytes());
    for &v in &pcm[..n as usize] {
        let v = if v.is_finite() {
            (v * 0.25).clamp(-1.0, 1.0)
        } else {
            0.0
        };
        b.extend_from_slice(&((v * 32767.0).round() as i16).to_le_bytes());
    }
    b
}
