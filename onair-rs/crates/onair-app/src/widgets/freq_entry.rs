// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Typed entry in the frequency readout, as in the C++ app: type "99.65"
//! and push Enter. The entry opens with a double click on the readout or
//! with a digit key while the pointer is on it. Escape, or a click at
//! another place, closes it without a change. The number is in MHz; "k",
//! "M" and "G" suffixes work ("7100k").

use crate::format::parse_freq_mhz;
use egui::{FontId, Id, Rect, Ui};
use onair_core::Hz;

fn key(id: Id) -> Id {
    id.with("typed-entry")
}

/// True while the entry is open.
pub fn typing(ui: &Ui, id: Id) -> bool {
    ui.data(|d| d.get_temp::<String>(key(id)).is_some())
}

/// Opens the entry with `seed` as its first text.
pub fn open(ui: &Ui, id: Id, seed: &str) {
    ui.data_mut(|d| d.insert_temp(key(id), seed.to_owned()));
}

/// The digit (or the decimal point) typed in this frame, if any. The key is
/// taken from the input, so it does not go to another widget.
pub fn typed_digit(ui: &Ui) -> Option<String> {
    ui.input_mut(|inp| {
        let at = inp.events.iter().position(|e| matches!(e, egui::Event::Text(t) if t.len() == 1 && t.chars().all(|c| c.is_ascii_digit() || c == '.')))?;
        match inp.events.remove(at) {
            egui::Event::Text(t) => Some(t),
            _ => None,
        }
    })
}

/// Draws the open entry in `rect`. Returns the frequency when the user
/// pushed Enter on a valid number.
pub fn show(ui: &mut Ui, id: Id, rect: Rect) -> Option<Hz> {
    let mut text = ui
        .data(|d| d.get_temp::<String>(key(id)))
        .unwrap_or_default();
    let edit = egui::TextEdit::singleline(&mut text)
        .font(FontId::monospace(24.0))
        .hint_text("MHz")
        .desired_width(rect.width())
        .margin(egui::Margin::symmetric(6, 4));
    let resp = ui.put(rect, edit);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::TextInput, true, "Frequency in MHz"));
    let first = ui.data(|d| d.get_temp::<bool>(key(id).with("focus")).unwrap_or(false));
    if !first {
        // the first frame: the caret goes after the digit that opened the entry
        resp.request_focus();
        if let Some(mut st) = egui::TextEdit::load_state(ui.ctx(), resp.id) {
            let end = egui::text::CCursor::new(text.chars().count());
            st.cursor
                .set_char_range(Some(egui::text::CCursorRange::one(end)));
            st.store(ui.ctx(), resp.id);
        }
        ui.data_mut(|d| d.insert_temp(key(id).with("focus"), true));
    }
    let enter = resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    let done =
        enter || (first && resp.lost_focus()) || ui.input(|i| i.key_pressed(egui::Key::Escape));
    let valid = parse_freq_mhz(&text).filter(|v| *v > 0.0);
    if !text.trim().is_empty() && valid.is_none() {
        ui.painter().rect_stroke(
            rect,
            3.0,
            egui::Stroke::new(1.5, egui::Color32::from_rgb(220, 90, 80)),
            egui::StrokeKind::Inside,
        );
    }
    if done {
        ui.data_mut(|d| {
            d.remove::<String>(key(id));
            d.remove::<bool>(key(id).with("focus"));
        });
        return valid.filter(|_| enter);
    }
    ui.data_mut(|d| d.insert_temp(key(id), text));
    None
}

#[cfg(test)]
mod tests {
    use crate::widgets::toolbar::freq_display;
    use egui_kittest::Harness;
    use egui_kittest::kittest::Queryable;

    #[test]
    fn a_typed_frequency_tunes() {
        let mut h = Harness::builder()
            .with_size(egui::vec2(600.0, 120.0))
            .build_ui_state(
                |ui: &mut egui::Ui, hz: &mut f64| {
                    let id = ui.make_persistent_id("digits");
                    if ui.button("type").clicked() {
                        super::open(ui, id, "");
                    }
                    freq_display(ui, hz, id);
                },
                98e6,
            );
        h.run();
        h.get_by_label("type").click();
        h.run();
        let entry = h.get_by_role(egui::accesskit::Role::TextInput);
        entry.focus();
        entry.type_text("433.920");
        h.run();
        h.key_press(egui::Key::Enter);
        h.run();
        assert_eq!(*h.state(), 433.92e6);
        // the entry is closed again: the digits are back
        assert!(h.query_by_role(egui::accesskit::Role::TextInput).is_none());
        // a text that is not a frequency changes nothing
        h.get_by_label("type").click();
        h.run();
        let entry = h.get_by_role(egui::accesskit::Role::TextInput);
        entry.focus();
        entry.type_text("abc");
        h.run();
        h.key_press(egui::Key::Enter);
        h.run();
        assert_eq!(*h.state(), 433.92e6);
    }
}
