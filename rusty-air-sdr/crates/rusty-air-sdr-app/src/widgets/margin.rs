// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decode margin readout: how many dB the signal has to spare over the
//! point where the mode stops decoding (`Snapshot::margin` of the engine).
//! The status bar shows the number; the Receiver tab says it in a sentence.

use egui::{Color32, RichText, Ui};
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_engine::margin::{Margin, SnrSource};
use rusty_air_sdr_modes::margin::{Basis, threshold};
use rusty_air_sdr_modes::registry;

const GOOD: Color32 = Color32::from_rgb(110, 200, 120);

/// How safe a margin is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grade {
    /// 6 dB or more to spare.
    Safe,
    /// 3 to 6 dB: decodes, a fade can take it.
    Thin,
    /// 0 to 3 dB: may drop at any moment.
    Edge,
    /// Under the threshold.
    TooWeak,
}

pub fn grade(margin_db: f32) -> Grade {
    if margin_db >= 6.0 {
        Grade::Safe
    } else if margin_db >= 3.0 {
        Grade::Thin
    } else if margin_db >= 0.0 {
        Grade::Edge
    } else {
        Grade::TooWeak
    }
}

impl Grade {
    pub fn words(self) -> &'static str {
        match self {
            Grade::Safe => "safe",
            Grade::Thin => "thin: a fade can take it",
            Grade::Edge => "at the edge: it may drop at any moment",
            Grade::TooWeak => "too weak to decode",
        }
    }

    fn color(self, ui: &Ui) -> Color32 {
        match self {
            Grade::Safe => GOOD,
            Grade::Thin => ui.visuals().text_color(),
            Grade::Edge => ui.visuals().warn_fg_color,
            Grade::TooWeak => ui.visuals().error_fg_color,
        }
    }
}

/// "margin +14.5 dB" for the status bar.
pub fn short_text(m: Option<&Margin>) -> String {
    match m {
        None => "margin --".to_owned(),
        Some(m) if m.below_noise => "margin: no signal".to_owned(),
        Some(m) => format!("margin {:+.1} dB", m.margin_db),
    }
}

fn width_text(hz: f64) -> String {
    if hz >= 1e6 {
        format!("{:.3} MHz", hz / 1e6)
    } else if hz >= 1e3 {
        let t = format!("{:.3}", hz / 1e3);
        format!("{} kHz", t.trim_end_matches('0').trim_end_matches('.'))
    } else {
        format!("{hz:.0} Hz")
    }
}

/// What the number means, for the hover text and the Receiver tab.
pub fn explain(m: Option<&Margin>, mode: ModeId) -> String {
    let name = registry::name(mode);
    let Some(m) = m else {
        return match threshold(mode) {
            None => format!(
                "Decode margin: not known for {name}. This mode has no decode that could be counted with its test signal (it only makes sound, or it is a meter or an analyser), so the SNR it needs was not measured."
            ),
            Some(_) => format!(
                "Decode margin: no SNR to compare now. Either the channel of {name} fills the capture (or lies partly outside it), so the noise beside it cannot be measured and the receiver has no SNR of its own that can stand in, or this mode decodes signals that are under the noise and the receiver has no decode yet."
            ),
        };
    };
    let width = registry::info(mode).map_or(String::new(), |i| format!(" in {}", width_text(i.bandwidth)));
    let signal = match (m.source, m.below_noise) {
        (SnrSource::Channel, true) => format!("No signal above the noise in the channel (SNR under {:.0} dB{width}).", m.snr_db),
        (SnrSource::Channel, false) => format!("Signal: {:.1} dB SNR{width}, measured in the spectrum (the channel over the noise beside it).", m.snr_db),
        (SnrSource::Receiver, _) => format!(
            "Signal: {:.1} dB SNR, the receiver's own estimate (the channel fills the capture, so the noise beside it cannot be measured). The estimate of a receiver stops rising for a strong signal: the margin can be more than shown.",
            m.snr_db
        ),
    };
    let needs = match m.basis {
        Basis::Decodes => format!("{name} needs {:.0} dB: there RustyAirSDR's receiver still gives half of the decodes of a clean test signal in white noise.", m.required_db),
        Basis::Text => format!("{name} needs {:.0} dB: there RustyAirSDR's receiver still gives half of the text of a clean test signal in white noise.", m.required_db),
        Basis::Lock => format!("{name} needs {:.0} dB: there RustyAirSDR's receiver still holds its lock on a clean test signal in white noise.", m.required_db),
        Basis::Published => format!("{name} needs {:.0} dB in 2500 Hz: the published threshold of the mode.", m.required_db),
    };
    let verdict = if m.below_noise {
        "Nothing to decode now.".to_owned()
    } else {
        format!("Margin {:+.1} dB ({}).", m.margin_db, grade(m.margin_db).words())
    };
    format!("{verdict}\n{signal}\n{needs}\nUnder 3 dB the decode may drop at any moment. A signal with fading, echoes or interference needs more than the number above.")
}

/// The number, in the colour of its grade, with the explanation on hover.
pub fn label(ui: &mut Ui, m: Option<&Margin>, mode: ModeId) {
    let text = RichText::new(short_text(m)).monospace();
    let text = match m {
        Some(m) if !m.below_noise => text.color(grade(m.margin_db).color(ui)),
        _ => text.weak(),
    };
    ui.label(text).on_hover_text(explain(m, mode));
}

/// The Receiver tab: the number and the explanation in full.
pub fn section(ui: &mut Ui, m: Option<&Margin>, mode: ModeId) {
    ui.horizontal(|ui| {
        ui.label("Decode margin:");
        label(ui, m, mode);
    });
    let text = explain(m, mode);
    // the first line repeats the number
    let rest = if m.is_some() { text.split_once('\n').map_or(text.as_str(), |(_, r)| r) } else { text.as_str() };
    ui.add(egui::Label::new(RichText::new(rest).weak().small()).wrap());
    ui.add_space(6.0);
    ui.separator();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m(margin_db: f32, source: SnrSource, below_noise: bool) -> Margin {
        Margin { snr_db: 5.0 + margin_db, required_db: 5.0, margin_db, source, basis: Basis::Decodes, below_noise }
    }

    #[test]
    fn grades_and_texts() {
        assert_eq!(grade(14.5), Grade::Safe);
        assert_eq!(grade(6.0), Grade::Safe);
        assert_eq!(grade(4.0), Grade::Thin);
        assert_eq!(grade(0.0), Grade::Edge);
        assert_eq!(grade(-0.1), Grade::TooWeak);
        assert_eq!(short_text(None), "margin --");
        assert_eq!(short_text(Some(&m(14.5, SnrSource::Channel, false))), "margin +14.5 dB");
        assert_eq!(short_text(Some(&m(-2.0, SnrSource::Channel, false))), "margin -2.0 dB");
        assert_eq!(short_text(Some(&m(-17.0, SnrSource::Channel, true))), "margin: no signal");
        assert_eq!(width_text(25e3), "25 kHz");
        assert_eq!(width_text(12.5e3), "12.5 kHz");
        assert_eq!(width_text(7.61e6), "7.610 MHz");
        assert_eq!(width_text(500.0), "500 Hz");
    }

    #[test]
    fn explains_each_case() {
        let mode = ModeId("fm");
        let t = explain(Some(&m(1.5, SnrSource::Channel, false)), mode);
        assert!(t.starts_with("Margin +1.5 dB (at the edge") && t.contains("6.5 dB SNR") && t.contains("needs 5 dB"), "{t}");
        let t = explain(Some(&m(8.0, SnrSource::Receiver, false)), mode);
        assert!(t.contains("receiver's own estimate"), "{t}");
        let t = explain(Some(&m(-17.0, SnrSource::Channel, true)), mode);
        assert!(t.starts_with("Nothing to decode now") && t.contains("No signal above the noise"), "{t}");
        assert!(explain(None, ModeId("no such mode")).contains("not known"));
    }
}
