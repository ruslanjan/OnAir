// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSB conversations: find single-sideband voice (USB and LSB) on the
//! captured span and put it into conversations that the user can listen
//! to. Port of `core/src/ssbconv` and `core/include/dect2/ssbconv`.
//!
//! IQ (the wide capture) goes to the [`Scanner`]: a Welch spectrum, narrow
//! occupied bands (1.5 - 3.8 kHz), a sideband decision (spectral tilt and
//! the band convention), a baseband channel per candidate at about 8 kHz
//! and the [`VoiceAnalyzer`]. Each [`Detection`] goes to the
//! [`ConversationBook`]: the same frequency and alternating overs with
//! short gaps make one conversation or net.
//!
//! Nothing here touches the radio, the screen or the network. The strength
//! is an ESTIMATE in S-units from the signal over the noise floor of the
//! capture (S9 = 48 dB over it), not calibrated to microvolts.

mod book;
mod book_io;
mod book_list;
mod dsp;
mod scanner;
mod scanner_spec;
pub mod synth;
mod voice;

#[cfg(test)]
mod tests;

pub use book::{BookEvent, BookOptions, Conversation, ConversationBook, EventType, Kind, Over};
pub use book_io::{
    AutoListen, Bar, SweepPlanner, SweepRange, TimelineRow, conv_json, default_sweep_ranges,
    find_amateur_callsigns, fmt_time, wav_bytes,
};
pub use book_list::{Filter, SortBy};
pub use scanner::{Band, Scanner, ScannerOptions};
pub use voice::{VoiceAnalyzer, VoiceFeatures, WindowVoice};

use num_complex::Complex32;

pub type Cf = Complex32;

/// The sideband.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Side {
    #[default]
    Unknown,
    Usb,
    Lsb,
}

impl Side {
    pub fn name(self) -> &'static str {
        match self {
            Side::Usb => "USB",
            Side::Lsb => "LSB",
            Side::Unknown => "?",
        }
    }
}

/// The band plan label of a frequency.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BandInfo {
    /// "40 m", "HF", "".
    pub band: &'static str,
    /// "Amateur", "Maritime SSB", "Aviation HF", "CB (27 MHz)", "".
    pub service: &'static str,
    /// The sideband in use there by convention.
    pub expected: Side,
}

const BANDS: [(f64, f64, &str, &str, Side); 37] = {
    use Side::{Lsb, Usb};
    const AM: &str = "Amateur";
    const MA: &str = "Maritime SSB";
    const AV: &str = "Aviation HF";
    [
        (1.810e6, 2.000e6, "160 m", AM, Lsb),
        (3.500e6, 3.800e6, "80 m", AM, Lsb),
        (3.800e6, 4.000e6, "80 m", AM, Lsb),
        (5.3305e6, 5.4035e6, "60 m", AM, Usb),
        (7.000e6, 7.300e6, "40 m", AM, Lsb),
        (10.100e6, 10.150e6, "30 m", AM, Usb),
        (14.000e6, 14.350e6, "20 m", AM, Usb),
        (18.068e6, 18.168e6, "17 m", AM, Usb),
        (21.000e6, 21.450e6, "15 m", AM, Usb),
        (24.890e6, 24.990e6, "12 m", AM, Usb),
        (28.000e6, 29.700e6, "10 m", AM, Usb),
        (50.000e6, 54.000e6, "6 m", AM, Usb),
        (144.000e6, 146.000e6, "2 m", AM, Usb),
        (430.000e6, 440.000e6, "70 cm", AM, Usb),
        (26.965e6, 27.405e6, "CB", "CB (27 MHz)", Usb),
        (2.000e6, 2.850e6, "2 MHz", MA, Usb),
        (4.000e6, 4.438e6, "4 MHz", MA, Usb),
        (6.200e6, 6.525e6, "6 MHz", MA, Usb),
        (8.100e6, 8.815e6, "8 MHz", MA, Usb),
        (12.230e6, 13.200e6, "12 MHz", MA, Usb),
        (16.360e6, 17.410e6, "16 MHz", MA, Usb),
        (18.780e6, 18.900e6, "18 MHz", MA, Usb),
        (22.000e6, 22.855e6, "22 MHz", MA, Usb),
        (25.070e6, 25.210e6, "25 MHz", MA, Usb),
        (2.850e6, 3.155e6, "3 MHz", AV, Usb),
        (3.400e6, 3.500e6, "3 MHz", AV, Usb),
        (4.650e6, 4.750e6, "4 MHz", AV, Usb),
        (5.450e6, 5.730e6, "5 MHz", AV, Usb),
        (6.525e6, 6.765e6, "6 MHz", AV, Usb),
        (8.815e6, 9.040e6, "8 MHz", AV, Usb),
        (10.005e6, 10.100e6, "10 MHz", AV, Usb),
        (11.175e6, 11.400e6, "11 MHz", AV, Usb),
        (13.200e6, 13.360e6, "13 MHz", AV, Usb),
        (15.010e6, 15.100e6, "15 MHz", AV, Usb),
        (17.900e6, 18.030e6, "17 MHz", AV, Usb),
        (21.870e6, 22.000e6, "21 MHz", AV, Usb),
        (0.0, 0.0, "", "", Usb),
    ]
};

/// The band and the service of a frequency (amateur first: they win where
/// blocks overlap).
pub fn band_info(hz: f64) -> BandInfo {
    if let Some(r) = BANDS.iter().find(|r| r.1 > 0.0 && hz >= r.0 && hz <= r.1) {
        return BandInfo {
            band: r.2,
            service: r.3,
            expected: r.4,
        };
    }
    if (1.6e6..=30e6).contains(&hz) {
        BandInfo {
            band: "HF",
            service: "Utility / other",
            expected: Side::Usb,
        }
    } else if hz > 30e6 {
        BandInfo {
            band: "VHF/UHF",
            service: "",
            expected: Side::Usb,
        }
    } else {
        BandInfo::default()
    }
}

/// LSB below 10 MHz, USB above; 60 m, maritime, aviation and utility USB.
pub fn convention_side(hz: f64) -> Side {
    match band_info(hz).expected {
        Side::Unknown if hz < 10e6 => Side::Lsb,
        Side::Unknown => Side::Usb,
        s => s,
    }
}

/// S-units 0 .. 9 from the SNR (above S9 it stays 9).
pub fn estimate_s(snr_db: f64) -> f64 {
    (1.0 + snr_db / 6.0).clamp(0.0, 9.0)
}

/// "S5", "S9+12".
pub fn s_text(snr_db: f64) -> String {
    if snr_db > 49.0 {
        format!("S9+{}", (snr_db - 48.0).round() as i64)
    } else {
        format!("S{}", estimate_s(snr_db).round() as i64)
    }
}

/// One window of one confirmed SSB voice track.
#[derive(Debug, Clone, Default)]
pub struct Detection {
    pub track_id: u32,
    /// The end of the window, seconds (the clock that the caller gives).
    pub time: f64,
    /// The suppressed carrier (the dial frequency for this station).
    pub dial_hz: f64,
    pub low_hz: f64,
    pub high_hz: f64,
    pub bw_hz: f64,
    pub side: Side,
    pub side_conf: f32,
    pub confirmed: bool,
    /// Voice activity in this window (with hang time).
    pub voice_now: bool,
    pub speech: f32,
    pub snr_db: f32,
    pub level_db: f32,
    pub pitch_hz: f32,
    pub tilt_db: f32,
    /// When this activity began.
    pub since_t: f64,
    /// The demodulated audio of the window (mono, `audio_rate`).
    pub audio: Vec<f32>,
    pub audio_rate: f64,
}
