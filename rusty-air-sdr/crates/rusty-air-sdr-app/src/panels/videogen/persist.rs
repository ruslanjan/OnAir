// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The settings of the window as "key=value" text: the encoding settings
//! with the keys of the C++ program's `videogen.txt`, and the input and
//! output of this port after them (a reader skips the keys it does not know).
use rusty_air_sdr_videogen::generator::{AudioSource, GenConfig, Source};
use rusty_air_sdr_videogen::output::Output;
use rusty_air_sdr_videogen::params::{load_settings, save_settings};
use rusty_air_sdr_videogen::picture::{Fit, Pattern};

pub const SETTINGS_FILE: &str = "videogen.txt";
pub const OVERLAY_FILE: &str = "videogen_overlay.txt";
pub const MODES_FILE: &str = "videogen_modes.txt";

pub const PATTERNS: [(Pattern, &str); 3] = [
    (Pattern::TestCard, "Test card"),
    (Pattern::ColourBars, "Colour bars"),
    (Pattern::GreyRamp, "Grey ramp"),
];
pub const FITS: [(Fit, &str); 3] = [
    (Fit::Stretch, "Stretch"),
    (Fit::Letterbox, "Letterbox"),
    (Fit::Crop, "Crop"),
];
pub const OUTPUTS: [(Output, &str); 3] = [
    (Output::File, "MPEG-TS file (.ts)"),
    (Output::Udp, "UDP stream"),
    (Output::Rtp, "RTP stream"),
];

fn index<T: PartialEq + Copy>(list: &[(T, &str)], v: T) -> usize {
    list.iter().position(|x| x.0 == v).unwrap_or(0)
}

fn pick<T: Copy>(list: &[(T, &str)], i: i64) -> T {
    list[i.clamp(0, list.len() as i64 - 1) as usize].0
}

/// All settings of the window except the overlay.
pub fn config_text(c: &GenConfig, advanced: bool) -> String {
    let mut o = save_settings(&c.enc);
    o += &format!(
        "rs.source={}\nrs.path={}\nrs.repeat={}\nrs.slide={}\nrs.pattern={}\nrs.audio={}\nrs.tone={}\nrs.output={}\n\
         rs.ts={}\nrs.host={}\nrs.port={}\nrs.ttl={}\nrs.seconds={}\nrs.fit={}\nrs.advanced={}\n",
        (c.source == Source::Picture) as i32,
        c.path,
        c.repeat as i32,
        c.slide_seconds,
        index(&PATTERNS, c.pattern),
        (c.audio == AudioSource::Tone) as i32,
        c.tone_hz,
        index(&OUTPUTS, c.output),
        c.ts_path,
        c.host,
        c.port,
        c.ttl,
        c.seconds,
        index(&FITS, c.fit),
        advanced as i32
    );
    o
}

/// The opposite of [`config_text`]; bad or missing values keep what is there.
pub fn config_from_text(text: &str, c: &mut GenConfig, advanced: &mut bool) {
    load_settings(text, &mut c.enc);
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let Some(k) = k.strip_prefix("rs.") else {
            continue;
        };
        let d: f64 = v.trim().parse().unwrap_or(0.0);
        let i = d as i64;
        match k {
            "source" => {
                c.source = if i == 1 {
                    Source::Picture
                } else {
                    Source::Generator
                }
            }
            "path" => c.path = v.to_string(),
            "repeat" => c.repeat = i != 0,
            "slide" => c.slide_seconds = d.clamp(0.5, 3600.0),
            "pattern" => c.pattern = pick(&PATTERNS, i),
            "audio" => {
                c.audio = if i == 1 {
                    AudioSource::Tone
                } else {
                    AudioSource::Silence
                }
            }
            "tone" => c.tone_hz = d.clamp(20.0, rusty_air_sdr_videogen::mp2tone::MAX_TONE_HZ),
            "output" => c.output = pick(&OUTPUTS, i),
            "ts" => c.ts_path = v.to_string(),
            "host" if !v.trim().is_empty() => c.host = v.trim().to_string(),
            "port" => c.port = i.clamp(1, 65535) as u16,
            "ttl" => c.ttl = i.clamp(1, 255) as u32,
            "seconds" => c.seconds = d.clamp(1.0, 86400.0),
            "fit" => c.fit = pick(&FITS, i),
            "advanced" => *advanced = i != 0,
            _ => {}
        }
    }
}
