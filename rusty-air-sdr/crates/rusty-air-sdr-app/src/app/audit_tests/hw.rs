// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! `AUDIT_DEVICE=<driver[:args]>`: the audit on a real radio ("hackrf",
//! "rtlusb"). Receive only: nothing that can transmit, power the antenna
//! port or switch the RF amplifier is clicked, and whole pages that can
//! transmit are skipped.

/// The radio of a hardware run.
pub(super) fn device() -> Option<String> {
    std::env::var("AUDIT_DEVICE").ok().filter(|d| !d.is_empty())
}

/// After each probe of a hardware run: the amp and the bias-tee are off,
/// or the run stops.
pub(super) fn assert_safe(s: &crate::settings::Settings) {
    if device().is_some() && (s.rf_amp || s.bias_tee) {
        crate::hw_guard::refuse("a probe that left the amp or the bias-tee on");
    }
}

/// Pages a hardware run never opens (they can transmit or drive a rig).
const PAGES: &[&str] = &[
    "ws:TX",
    "ham:",
    "panel:tx_",
    "panel:ham_",
    "panel:videogen",
    "panel:sdr_rig",
    "panel:toolbox_esp32",
];

/// Words of a control that a hardware run never clicks.
const WORDS: &[&str] = &[
    "amp",
    "amplifier",
    "preamp",
    "tx",
    "transmit",
    "ptt",
    "arm",
    "armed",
    "disarm",
    "radio output",
    "bias",
    "play to",
    "send",
    "key",
    "beacon",
    "cq",
    "tune the rig",
    "dummy load",
    "on air",
    // sources that reach out over the network from ruslan's PC
    "kiwisdr",
    "openwebrx",
    "spyserver",
    "tcp",
    "sdrpp",
    "tci",
    "hpsdr",
    "hermes",
    "iqstream",
];

/// The page is off limits on a real radio.
pub(super) fn page_skipped(surface: &str) -> bool {
    device().is_some() && unsafe_page(surface)
}

fn unsafe_page(surface: &str) -> bool {
    PAGES.iter().any(|p| surface.starts_with(p))
}

/// The control is off limits on a real radio (whole words, any case).
pub(super) fn control_skipped(label: &str) -> bool {
    device().is_some() && unsafe_control(label) && !is_mode_name(label)
}

/// A row of the mode list. Picking a mode only receives (TX pages are skipped
/// whole, and the interlock in `hw_guard` stops any transmit or amp command
/// below the UI), so a mode whose name holds "beacon", "PTT" or "key" is
/// still clicked.
fn is_mode_name(label: &str) -> bool {
    rusty_air_sdr_modes::registry::by_group()
        .into_iter()
        .flat_map(|(_, v)| v)
        .any(|d| d.info.name == label)
}

fn unsafe_control(label: &str) -> bool {
    let l = label.to_lowercase();
    let words: Vec<&str> = l
        .split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .collect();
    WORDS.iter().any(|w| {
        let parts: Vec<&str> = w.split(' ').collect();
        words
            .windows(parts.len())
            .any(|win| win == parts.as_slice())
    })
}

#[test]
fn the_word_list_catches_the_dangerous_controls() {
    for l in [
        "RF amplifier (amp / preamp)",
        "Antenna power (bias-tee)",
        "RF amp (+14 dB)",
        "Arm TX",
        "ARMED: click to disarm",
        "Radio output on (until the app closes; never saved)",
        "Bias-tee (antenna power)",
        "Play to the dummy load",
        "PTT",
        "kiwisdr",
        "rtl_tcp",
    ] {
        assert!(unsafe_control(l), "{l}");
    }
    for l in ["Start", "Record audio", "Example", "Clamp", "Keyboard"] {
        assert!(!unsafe_control(l), "{l}");
    }
    assert!(unsafe_page("panel:tx_studio") && !unsafe_page("panel:audio_output"));
    // receive-only modes whose names hold a listed word stay clickable
    let beacons = rusty_air_sdr_modes::registry::by_group()
        .into_iter()
        .flat_map(|(_, v)| v)
        .filter(|d| unsafe_control(d.info.name))
        .count();
    assert!(beacons > 0, "the mode names no longer hold a listed word; drop this check");
    assert!(!is_mode_name("RF amplifier (amp / preamp)") && !is_mode_name("Arm TX"));
}
