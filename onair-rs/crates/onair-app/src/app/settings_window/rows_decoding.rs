// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Decoding page of Settings: decoder options that are kept for each
//! mode (the same values as the Settings tab of the mode panel).

use super::{Category, Row};
use crate::settings::Settings;

const FM: &str = "fm";

/// The saved value of a mode setting ("" when the mode default applies).
fn saved<'a>(s: &'a Settings, mode: &str, key: &str) -> &'a str {
    s.params.get(mode).and_then(|p| p.get(key)).map_or("", String::as_str)
}

/// Keeps a value for a mode; "" goes back to the mode default.
fn keep(s: &mut Settings, mode: &str, key: &str, value: &str) {
    if value.is_empty() {
        if let Some(p) = s.params.get_mut(mode) {
            p.remove(key);
        }
    } else {
        s.params.entry(mode.to_owned()).or_default().insert(key.to_owned(), value.to_owned());
    }
}

pub fn rows() -> Vec<Row> {
    vec![
        Row {
            cat: Category::Decoding,
            label: "FM broadcast: de-emphasis",
            keys: "fm broadcast deemphasis de-emphasis 50 75 treble region",
            differs: |s, _| !saved(s, FM, "deemphasis").is_empty(),
            ui: |ui, s| {
                let now = saved(s, FM, "deemphasis").to_owned();
                let text = |v: &str| match v {
                    "" => "Default of the mode",
                    "50 us" => "50 µs (Europe, Asia)",
                    "75 us" => "75 µs (Americas, South Korea)",
                    _ => "Off",
                };
                egui::ComboBox::from_id_salt("set-fm-deemph").selected_text(text(&now)).show_ui(ui, |ui| {
                    for v in ["", "50 us", "75 us", "off"] {
                        if ui.selectable_label(now == v, text(v)).clicked() {
                            keep(s, FM, "deemphasis", v);
                        }
                    }
                });
            },
        },
        Row {
            cat: Category::Decoding,
            label: "FM broadcast: fine tuning (AFC)",
            keys: "fm broadcast afc fine tuning automatic frequency",
            differs: |s, _| saved(s, FM, "afc") == "false",
            ui: |ui, s| {
                let mut on = saved(s, FM, "afc") != "false";
                if ui.checkbox(&mut on, "follow the carrier of the station").changed() {
                    keep(s, FM, "afc", if on { "" } else { "false" });
                }
            },
        },
        Row {
            cat: Category::Decoding,
            label: "Other modes",
            keys: "mode settings decoder options",
            differs: |_, _| false,
            ui: |ui, _| {
                ui.weak("Each mode has its settings in the Settings tab of the right panel. They are kept for each mode.");
            },
        },
    ]
}

/// The Decoding page goes back to the mode defaults.
pub fn reset(s: &mut Settings) {
    keep(s, FM, "deemphasis", "");
    keep(s, FM, "afc", "");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decoding_rows_keep_and_reset_mode_settings() {
        let mut s = Settings::default();
        assert_eq!(saved(&s, FM, "deemphasis"), "");
        keep(&mut s, FM, "deemphasis", "75 us");
        keep(&mut s, FM, "afc", "false");
        let d = Settings::default();
        assert!(rows().iter().take(2).all(|r| (r.differs)(&s, &d)));
        reset(&mut s);
        assert!(rows().iter().all(|r| !(r.differs)(&s, &d)));
    }
}
