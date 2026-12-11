// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shortwave decoder routing (port of core/src/shortwave/shortwave_route.cpp; pure logic). The table of one-click
//! decoders and the set that is switched on. Each decoder takes the capture and a dial offset: where its dial sits
//! relative to 0 Hz of the input; it listens to the upper sideband above that dial. The listened channel is the
//! signal, so the decoder's dial goes `pitch` below it; a lower sideband decoder gets the mirrored (conjugate)
//! capture. With `ch` the channel's offset from the input's 0 Hz:
//!
//! ```text
//!     USB:  dial offset =  ch - pitch
//!     LSB:  dial offset = -ch - pitch      (the input is mirrored: the channel is at -ch)
//! ```

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dec {
    Rtty = 0,
    Cw,
    Psk,
    Ft8,
    Ft4,
    Wspr,
    Js8,
    Sstv,
    Olivia,
    Contestia,
    Mfsk,
    Thor,
    DominoEx,
    Hell,
    HamDrm,
    FreeDv,
    Ale,
    Ardop,
    Pactor,
    Mt63,
    Fsq,
    Ifkp,
    Navtex,
    Wefax,
    TimeSig,
    HfId,
}

pub const DEC_COUNT: usize = 26;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Out {
    Text,
    Lines,
    Picture,
    Status,
}

#[derive(Debug, Clone, Copy)]
pub struct DecoderInfo {
    pub id: Dec,
    pub key: &'static str,
    pub name: &'static str,
    pub group: &'static str,
    pub blurb: &'static str,
    pub out: Out,
    /// +1 upper, -1 lower.
    pub sideband: i32,
    /// Where the clicked signal sits in the decoder's audio.
    pub pitch_hz: f64,
    pub needs: Option<&'static str>,
    /// The identifier's mode id / sub-mode id this decoder answers to ("" none).
    pub sig_id: &'static str,
    pub def_mhz: f64,
    /// The Rust receiver that runs it (a mode id of this workspace), None when it is not wired here.
    pub rust_id: Option<&'static str>,
}

#[allow(clippy::too_many_arguments)]
const fn row(
    id: Dec,
    key: &'static str,
    name: &'static str,
    group: &'static str,
    blurb: &'static str,
    out: Out,
    pitch_hz: f64,
    needs: Option<&'static str>,
    def_mhz: f64,
    rust_id: Option<&'static str>,
) -> DecoderInfo {
    DecoderInfo {
        id,
        key,
        name,
        group,
        blurb,
        out,
        sideband: 1,
        pitch_hz,
        needs,
        sig_id: key,
        def_mhz,
        rust_id,
    }
}

pub const TABLE: [DecoderInfo; DEC_COUNT] = [
    row(
        Dec::Rtty,
        "rtty",
        "RTTY",
        "Text",
        "Radioteletype, ITA2 Baudot: 45.45 / 50 / 75 / 100 baud, shifts 170 to 850 Hz found by itself. Press it on a signal and the text appears below.",
        Out::Text,
        1500.0,
        None,
        10.100,
        Some("rtty"),
    ),
    row(
        Dec::Cw,
        "cw",
        "CW",
        "Text",
        "Morse code, speed found by itself (a skimmer: every carrier within 7 kHz of the channel). Decodes the signal the marker is on.",
        Out::Text,
        0.0,
        None,
        7.030,
        Some("cw"),
    ),
    row(
        Dec::Psk,
        "psk",
        "PSK31",
        "Text",
        "PSK31 / PSK63 / QPSK keyboard chat. Every signal within 200 to 3800 Hz is decoded, text per signal.",
        Out::Text,
        1500.0,
        None,
        14.070,
        Some("psk31"),
    ),
    row(
        Dec::Ft8,
        "ft8",
        "FT8",
        "Weak signal",
        "FT8 (15 s slots) on the channel; needs a clock within about a second.",
        Out::Lines,
        1500.0,
        None,
        14.074,
        Some("ft8"),
    ),
    row(
        Dec::Ft4,
        "ft4",
        "FT4",
        "Weak signal",
        "FT4 (7.5 s slots).",
        Out::Lines,
        1500.0,
        None,
        14.080,
        Some("ft4"),
    ),
    row(
        Dec::Wspr,
        "wspr",
        "WSPR",
        "Weak signal",
        "WSPR beacons (2 minute slots).",
        Out::Lines,
        1500.0,
        None,
        14.0956,
        Some("wspr"),
    ),
    row(
        Dec::Js8,
        "js8",
        "JS8",
        "Weak signal",
        "JS8Call messages and heartbeats.",
        Out::Lines,
        1500.0,
        None,
        14.078,
        Some("js8call"),
    ),
    row(
        Dec::Sstv,
        "sstv",
        "SSTV",
        "Images",
        "Slow-scan TV (Robot, Martin, Scottie, PD): the picture builds line by line, the mode is read from the start tone.",
        Out::Picture,
        1500.0,
        None,
        14.230,
        Some("sstv"),
    ),
    row(
        Dec::Olivia,
        "olivia",
        "Olivia",
        "Text",
        "Olivia MFSK keyboard mode (8 to 64 tones, 125 to 2000 Hz); finds the signal in the audio.",
        Out::Text,
        1500.0,
        None,
        14.1065,
        Some("olivia"),
    ),
    row(
        Dec::Contestia,
        "contestia",
        "Contestia",
        "Text",
        "Contestia, the contest version of Olivia.",
        Out::Text,
        1500.0,
        None,
        14.1095,
        Some("contestia"),
    ),
    row(
        Dec::Mfsk,
        "mfsk",
        "MFSK",
        "Text",
        "MFSK16 / MFSK32 keyboard chat.",
        Out::Text,
        1500.0,
        None,
        14.0785,
        Some("mfsk"),
    ),
    row(
        Dec::Thor,
        "thor",
        "THOR",
        "Text",
        "THOR incremental frequency keying.",
        Out::Text,
        1500.0,
        None,
        14.077,
        Some("thor"),
    ),
    row(
        Dec::DominoEx,
        "dominoex",
        "DominoEX",
        "Text",
        "DominoEX incremental frequency keying.",
        Out::Text,
        1500.0,
        None,
        14.0715,
        Some("dominoex"),
    ),
    row(
        Dec::Hell,
        "hell",
        "Hell",
        "Images",
        "Hellschreiber: the text is drawn as a picture of the received pixels.",
        Out::Picture,
        1500.0,
        None,
        14.063,
        Some("hellschreiber"),
    ),
    row(
        Dec::HamDrm,
        "hamdrm",
        "HamDRM",
        "Images",
        "HamDRM / EasyPal pictures and files (a DRM-style OFDM signal in 2.5 kHz).",
        Out::Picture,
        1500.0,
        None,
        14.233,
        Some("hamdrm"),
    ),
    row(
        Dec::FreeDv,
        "freedv",
        "FreeDV",
        "Other",
        "FreeDV digital voice (the speech is played). Needs the Codec2 library, which RustyAirSDR does not ship.",
        Out::Status,
        1500.0,
        Some("the Codec2 library (libcodec2)"),
        14.236,
        None,
    ),
    row(
        Dec::Ale,
        "ale",
        "ALE",
        "Data links",
        "Automatic Link Establishment (MIL-STD-188-141): calls, soundings, addresses.",
        Out::Lines,
        1500.0,
        None,
        10.0,
        None,
    ),
    row(
        Dec::Ardop,
        "ardop",
        "ARDOP",
        "Data links",
        "ARDOP frames heard (leader, connect requests, ID frames, data).",
        Out::Status,
        1500.0,
        None,
        7.103,
        Some("ardop"),
    ),
    row(
        Dec::Pactor,
        "pactor",
        "PACTOR",
        "Data links",
        "PACTOR-I (FSK 100 baud) monitor.",
        Out::Status,
        1500.0,
        None,
        14.1,
        None,
    ),
    row(
        Dec::Mt63,
        "mt63",
        "MT63",
        "Text",
        "MT63 (500 / 1000 / 2000 Hz) keyboard chat.",
        Out::Text,
        1500.0,
        None,
        7.0,
        Some("mt63"),
    ),
    row(
        Dec::Fsq,
        "fsq",
        "FSQ",
        "Text",
        "FSQCall directed chat (incremental frequency keying).",
        Out::Text,
        1500.0,
        None,
        7.105,
        Some("fsq"),
    ),
    row(
        Dec::Ifkp,
        "ifkp",
        "IFKP",
        "Text",
        "IFKP incremental frequency keying (33 tones).",
        Out::Text,
        1500.0,
        None,
        7.0,
        None,
    ),
    row(
        Dec::Navtex,
        "navtex",
        "NAVTEX",
        "Other",
        "NAVTEX / SITOR-B maritime safety broadcasts (518, 490, 4209.5 kHz).",
        Out::Lines,
        1700.0,
        None,
        4.2095,
        None,
    ),
    row(
        Dec::Wefax,
        "wefax",
        "Weather fax",
        "Images",
        "HF weather fax (60 / 90 / 120 / 240 lines per minute): the chart builds as it arrives. Tune the carrier 1.9 kHz below the dial.",
        Out::Picture,
        1900.0,
        None,
        7.8781,
        None,
    ),
    row(
        Dec::TimeSig,
        "time",
        "Time",
        "Other",
        "Time signals (WWV, WWVH, BPM, CHU): the minute code.",
        Out::Status,
        0.0,
        None,
        10.0,
        None,
    ),
    DecoderInfo {
        sig_id: "milhf",
        ..row(
            Dec::HfId,
            "hfid",
            "Identify",
            "Other",
            "Waveform identifier for military / government HF (identification only; nothing is decoded).",
            Out::Status,
            1500.0,
            None,
            0.0,
            Some("hf_waveform_id"),
        )
    },
];

pub fn info(d: Dec) -> &'static DecoderInfo {
    &TABLE[d as usize]
}

pub fn all() -> impl Iterator<Item = Dec> {
    TABLE.iter().map(|r| r.id)
}

pub fn from_key(key: &str) -> Option<Dec> {
    TABLE.iter().find(|r| r.key == key).map(|r| r.id)
}

/// The General / Auto hook: the identifier names a signal by mode id and sub-mode id.
pub fn for_signal_id(mode_id: &str, sub_id: &str) -> Option<Dec> {
    for r in &TABLE {
        if !r.sig_id.is_empty()
            && (sub_id == r.sig_id || (sub_id.is_empty() && mode_id == r.sig_id))
        {
            return Some(r.id);
        }
    }
    None
}

/// Per-decoder options, all automatic by default.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Opts {
    /// 0 the decoder's default, +1 upper, -1 lower.
    pub sideband: i32,
    /// < 0: the decoder's default.
    pub pitch_hz: f64,
}

impl Default for Opts {
    fn default() -> Self {
        Opts {
            sideband: 0,
            pitch_hz: -1.0,
        }
    }
}

mod router;

pub use router::*;

#[cfg(test)]
mod tests;
