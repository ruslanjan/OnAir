// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Auto subtitles (port of the C++ `transcribe/captions`): speech-to-text
//! made into timed caption cues for the sound of a receiver (FM, DAB, TV
//! audio, SSB...). Data and rules only: the sentence split, the cue list
//! with times on the audio clock (samples played, not the wall clock, so
//! the cues agree with a recording), the SRT and WebVTT exports, the choice
//! between the station's subtitles and the generated ones, the caption look
//! and the list of the modes that can have captions.

#[cfg(test)]
mod tests;
mod track;

pub use track::{CaptionCue, CaptionTrack};

/// Which subtitles to show on TV.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CaptionSource {
    /// The station's own (DVB, teletext).
    Broadcast,
    /// Generated from the speech.
    Generated,
    Both,
    /// Generated only where the station sends none.
    #[default]
    Auto,
}

impl CaptionSource {
    pub const ALL: [CaptionSource; 4] = [
        CaptionSource::Broadcast,
        CaptionSource::Generated,
        CaptionSource::Both,
        CaptionSource::Auto,
    ];

    pub fn name(self) -> &'static str {
        match self {
            CaptionSource::Broadcast => "Station's own subtitles",
            CaptionSource::Generated => "Generated from speech",
            CaptionSource::Both => "Both",
            CaptionSource::Auto => "Generated where the station has none",
        }
    }

    pub fn show_broadcast(self) -> bool {
        self != CaptionSource::Generated
    }

    pub fn show_generated(self, broadcast_present: bool) -> bool {
        match self {
            CaptionSource::Broadcast => false,
            CaptionSource::Generated | CaptionSource::Both => true,
            CaptionSource::Auto => !broadcast_present,
        }
    }
}

/// Which text a caption shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CaptionText {
    #[default]
    AsSpoken,
    /// The English translation when there is one.
    Translation,
    Both,
}

impl CaptionText {
    pub const ALL: [CaptionText; 3] = [
        CaptionText::AsSpoken,
        CaptionText::Translation,
        CaptionText::Both,
    ];

    pub fn name(self) -> &'static str {
        match self {
            CaptionText::AsSpoken => "As spoken",
            CaptionText::Translation => "English translation",
            CaptionText::Both => "Both",
        }
    }

    /// The text of a cue for the screen and the exports.
    pub fn line(self, c: &CaptionCue) -> String {
        match self {
            CaptionText::Translation if !c.translation.is_empty() => c.translation.clone(),
            CaptionText::Both if !c.translation.is_empty() => {
                format!("{}\n{}", c.text, c.translation)
            }
            _ => c.text.clone(),
        }
    }
}

/// The look of the captions, kept in the range that a person can read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CaptionStyle {
    /// 60..250, percent of the normal text size.
    pub size_pct: u32,
    /// 0..100, percent opacity of the box behind the text.
    pub bg_alpha: u32,
    /// At the top of the picture instead of the bottom.
    pub top: bool,
    /// 1..4 cue lines on the screen.
    pub lines: u32,
}

impl Default for CaptionStyle {
    fn default() -> Self {
        CaptionStyle {
            size_pct: 100,
            bg_alpha: 75,
            top: false,
            lines: 2,
        }
    }
}

impl CaptionStyle {
    pub fn clamped(self) -> CaptionStyle {
        CaptionStyle {
            size_pct: self.size_pct.clamp(60, 250),
            bg_alpha: self.bg_alpha.min(100),
            lines: self.lines.clamp(1, 4),
            top: self.top,
        }
    }
}

/// A group of modes whose sound has speech that captions are useful for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptionStandard {
    /// Stable key for the settings ("fm").
    pub key: &'static str,
    /// The label of the settings list ("FM broadcast").
    pub name: &'static str,
    /// The mode ids of this port that the entry covers.
    pub modes: &'static [&'static str],
    /// The sound belongs to a picture.
    pub tv: bool,
}

const fn std(
    key: &'static str,
    name: &'static str,
    modes: &'static [&'static str],
    tv: bool,
) -> CaptionStandard {
    CaptionStandard {
        key,
        name,
        modes,
        tv,
    }
}

/// The 23 caption sources of the C++ program, in its list order. Airband
/// and marine VHF have their own transcripts and are not in the list.
pub const CAPTION_STANDARDS: [CaptionStandard; 23] = [
    std("fm", "FM broadcast", &["fm"], false),
    std("am", "AM broadcast", &["am", "shortwave", "cquam"], false),
    std("dab", "DAB / DAB+", &["dab"], false),
    std("drm", "DRM", &["drm"], false),
    std("hd_radio", "HD Radio", &["hd_radio"], false),
    std("cdr", "CDR", &["cdr"], false),
    std("dvb", "DVB-T/T2 TV", &["dvb"], true),
    std("dvbs", "DVB-S/S2 TV", &["dvbs"], true),
    std("dvb_c", "DVB-C TV", &["dvb_c", "dvb_c2"], true),
    std("atsc", "ATSC TV", &["atsc"], true),
    std("atsc_3_0", "ATSC 3.0 TV", &["atsc_3_0"], true),
    std("isdb_t", "ISDB-T TV", &["isdb_t"], true),
    std("dtmb", "DTMB TV", &["dtmb"], true),
    std("analog_tv", "Analog TV", &["analog_tv"], true),
    std("mac", "MAC TV", &["mac"], true),
    std(
        "amateur",
        "Amateur voice (SSB, FM)",
        &["usb", "lsb", "nfm", "simplex_fm"],
        false,
    ),
    std("qo100", "QO-100", &["qo_100"], false),
    std("dmr", "DMR", &["dmr"], false),
    std("nxdn", "NXDN", &["nxdn"], false),
    std("p25", "P25", &["p25", "p25_phase_2"], false),
    std("dpmr", "dPMR / PMR446", &["dpmr_pmr446"], false),
    std("m17", "M17", &["m17"], false),
    std("d_star", "D-STAR", &["d_star"], false),
];

/// The caption source that covers a mode id, if one does.
pub fn caption_standard_of(mode: &str) -> Option<&'static CaptionStandard> {
    CAPTION_STANDARDS.iter().find(|s| s.modes.contains(&mode))
}

fn stop_len(s: &str, i: usize) -> Option<usize> {
    let b = s.as_bytes();
    match b[i] {
        // "3.5" and "e.g." have dots that are not stops: a stop has a space
        // or the end after it
        b'.' | b'!' | b'?' => {
            let end = match b.get(i + 1) {
                None => true,
                Some(n) => matches!(n, b' ' | b'\n' | b'"' | b'!' | b'?' | b'.'),
            };
            end.then_some(1)
        }
        // the CJK full stop, the full-width ! and ?, and the ellipsis
        _ => ["\u{3002}", "\u{FF01}", "\u{FF1F}", "\u{2026}"]
            .iter()
            .find(|p| s[i..].starts_with(**p))
            .map(|p| p.len()),
    }
}

fn floor_char(s: &str, mut pos: usize) -> usize {
    while pos > 0 && !s.is_char_boundary(pos) {
        pos -= 1;
    }
    pos
}

fn cut_long(s: &str, max: usize, out: &mut Vec<String>) {
    let mut rest = s.trim();
    while rest.len() > max {
        let b = rest.as_bytes();
        let find = |set: &[u8]| (max / 2 + 1..=max).rev().find(|i| set.contains(&b[*i]));
        let cut = find(b",;:")
            .map(|i| i + 1)
            .or_else(|| find(b" "))
            .unwrap_or_else(|| floor_char(rest, max).max(1));
        let cut = floor_char(rest, cut).max(1);
        out.push(rest[..cut].trim().to_owned());
        rest = rest[cut..].trim();
    }
    if !rest.is_empty() {
        out.push(rest.to_owned());
    }
}

/// Splits text into sentences (. ! ? and the CJK stops); a sentence longer
/// than `max_chars` bytes is cut at a comma or a space.
pub fn split_sentences(text: &str, max_chars: usize) -> Vec<String> {
    let max = max_chars.max(20);
    let mut out = Vec::new();
    let (mut start, mut i) = (0, 0);
    while i < text.len() {
        match stop_len(text, i) {
            Some(len) => {
                i += len;
                // "?!" and the like
                while i < text.len() && text.as_bytes()[i] != b'.' {
                    match stop_len(text, i) {
                        Some(l) => i += l,
                        None => break,
                    }
                }
                cut_long(&text[start..i], max, &mut out);
                start = i;
            }
            None => i += text[i..].chars().next().map_or(1, char::len_utf8),
        }
    }
    cut_long(&text[start..], max, &mut out);
    out
}

/// "00:01:02,345" (SRT) or "00:01:02.345" (WebVTT).
pub fn cue_timestamp(sec: f64, vtt: bool) -> String {
    let ms = (sec.max(0.0) * 1000.0).round() as i64;
    format!(
        "{:02}:{:02}:{:02}{}{:03}",
        ms / 3_600_000,
        ms / 60_000 % 60,
        ms / 1000 % 60,
        if vtt { '.' } else { ',' },
        ms % 1000
    )
}
