// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The message form of a mode (the Simple rows of `tx_params.cpp`) with its Radio ID row, and the microphone
//! with push to talk (`audioSourceRow` and the PTT of `tx_payload_ui.cpp`).

use super::*;
use onair_tx::msg::{self, Field, FieldKind, MsgForm, Values};

/// One field of a form. True when it changed.
fn field_ui(ui: &mut Ui, f: &Field, v: &mut Values) -> bool {
    let cur = v.entry(f.key.to_owned()).or_insert_with(|| f.default.to_owned());
    let before = cur.clone();
    ui.label(f.label).on_hover_text(f.help);
    match f.kind {
        FieldKind::Text(max) => {
            let w = if max > 40 { 320.0 } else { 140.0 };
            ui.add(egui::TextEdit::singleline(cur).char_limit(max).desired_width(w)).on_hover_text(f.help);
        }
        FieldKind::Int(lo, hi) => {
            let mut n: i64 = cur.trim().parse().unwrap_or(lo);
            if ui.add(egui::DragValue::new(&mut n).range(lo..=hi)).on_hover_text(f.help).changed() {
                *cur = n.to_string();
            }
        }
        FieldKind::Choice(list) => {
            egui::ComboBox::from_id_salt(("tx_msg_field", f.key)).selected_text(cur.as_str()).show_ui(ui, |ui| {
                for c in list {
                    if ui.selectable_label(cur == c, *c).clicked() {
                        *cur = (*c).to_owned();
                    }
                }
            });
        }
    }
    *cur != before
}

/// The rows of a form: the Radio ID first, then the other fields.
pub(super) fn form_ui(ui: &mut Ui, form: &MsgForm, v: &mut Values, salt: &str) {
    egui::Grid::new((salt, form.mode)).num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
        if let Some(k) = form.radio_id
            && let Some(f) = form.field(k)
        {
            let id = Field { label: "Radio ID", ..*f };
            field_ui(ui, &id, v);
            ui.end_row();
        }
        for f in form.fields.iter().filter(|f| Some(f.key) != form.radio_id) {
            field_ui(ui, f, v);
            ui.end_row();
        }
    });
    for e in form.check(v) {
        ui.colored_label(Color32::YELLOW, e);
    }
}

impl TxPanel {
    /// The message of the mode, or its test signal.
    pub(super) fn mode_form_ui(&mut self, ui: &mut Ui, id: ModeId) {
        let Some(form) = msg::form(id.0) else {
            ui.small("This mode sends its test signal (the demonstration content its receiver decodes).");
            return;
        };
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.message, true, "Message");
            ui.radio_value(&mut self.s.message, false, "Test signal");
        });
        if !self.s.message {
            return;
        }
        if let Some(v) = self.s.values(id.0) {
            form_ui(ui, form, v, "tx_form");
            if ui.small_button("Defaults").clicked() {
                *v = form.defaults();
            }
        }
    }

    /// The microphone: the device, the gain, the level and push to talk.
    pub(super) fn mic_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("Microphone");
            let shown = if self.s.mic_device.is_empty() { "the default".to_owned() } else { self.s.mic_device.clone() };
            egui::ComboBox::from_id_salt("tx_mic").selected_text(shown).show_ui(ui, |ui| {
                if ui.selectable_label(self.s.mic_device.is_empty(), "the default").clicked() {
                    self.s.mic_device.clear();
                    self.mic = None;
                }
                for d in onair_tx::mic::input_devices() {
                    if ui.selectable_label(self.s.mic_device == d, &d).clicked() {
                        self.s.mic_device = d;
                        self.mic = None;
                    }
                }
            });
            ui.label("Gain");
            if ui.add(egui::Slider::new(&mut self.s.mic_gain, 0.0..=8.0).logarithmic(true)).changed() {
                self.live.set_gain(self.s.mic_gain);
            }
        });
        ui.horizontal(|ui| {
            if self.mic.is_none() {
                if ui.button("Open the microphone").clicked() {
                    self.open_mic();
                }
            } else {
                let lv = self.live.level();
                ui.add(egui::ProgressBar::new(lv.min(1.0)).desired_width(160.0).text(format!("{:.0} dBFS", 20.0 * lv.max(1e-5).log10())));
                if lv >= 1.0 {
                    ui.colored_label(Color32::YELLOW, "clipping: less gain");
                }
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
            }
            if !self.mic_error.is_empty() {
                ui.colored_label(Color32::YELLOW, &self.mic_error);
            }
        });
        ui.checkbox(&mut self.s.ptt_hold, "Push to talk (transmit only while the button is held)");
        if self.s.ptt_hold {
            let busy = self.starting.is_some();
            let label = if self.ptt_down { "ON AIR: release to stop" } else { "PUSH TO TALK (hold)" };
            let fill = if self.ptt_down { Color32::DARK_RED } else { ui.visuals().widgets.inactive.bg_fill };
            let b = egui::Button::new(RichText::new(label).strong()).fill(fill).min_size(egui::vec2(220.0, 36.0));
            let r = ui.add_enabled(!busy || self.ptt_down, b);
            let down = r.is_pointer_button_down_on();
            if down && !self.ptt_down {
                self.ptt_down = true;
                self.ptt_start = true;
            } else if !down && self.ptt_down {
                self.ptt_down = false;
                self.stop();
                self.message = "push to talk released".into();
            }
        }
    }
}
