// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The safety section of the Transmit page (kept as it was: licence class, call sign, time limit,
//! identification, the radio output tick).

use super::*;

impl TxPanel {
    pub(super) fn safety_ui(&mut self, ui: &mut Ui) {
        let sc = &mut self.s.safety;
        ui.horizontal(|ui| {
            ui.label("Licence class");
            let mut i = LicenceClass::NAMES
                .iter()
                .position(|n| *n == sc.licence.name())
                .unwrap_or(0);
            egui::ComboBox::from_id_salt("tx_licence")
                .selected_text(LicenceClass::NAMES[i])
                .show_index(ui, &mut i, LicenceClass::NAMES.len(), |k| {
                    LicenceClass::NAMES[k]
                });
            if LicenceClass::NAMES[i] != sc.licence.name() {
                sc.licence = match i {
                    1 => LicenceClass::Entry,
                    2 => LicenceClass::Intermediate,
                    3 => LicenceClass::Full,
                    4 => LicenceClass::Custom(LicenceClass::Entry.bands()),
                    _ => LicenceClass::None,
                };
            }
            ui.label("Call sign");
            ui.add(egui::TextEdit::singleline(&mut sc.callsign).desired_width(80.0));
            if !sc.callsign.is_empty() && !safety::call_valid(&sc.callsign) {
                ui.colored_label(Color32::YELLOW, "not a valid call sign");
            }
        });
        if let LicenceClass::Custom(bands) = &mut sc.licence {
            let mut remove = None;
            for (i, b) in bands.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut b.name).desired_width(50.0));
                    let mut lo = b.lo_hz / 1e6;
                    let mut hi = b.hi_hz / 1e6;
                    ui.add(egui::DragValue::new(&mut lo).speed(0.01).suffix(" MHz"));
                    ui.add(egui::DragValue::new(&mut hi).speed(0.01).suffix(" MHz"));
                    ui.add(
                        egui::DragValue::new(&mut b.max_power_w)
                            .range(0.0..=2000.0)
                            .suffix(" W"),
                    );
                    b.lo_hz = lo * 1e6;
                    b.hi_hz = hi * 1e6;
                    if ui.small_button("x").clicked() {
                        remove = Some(i);
                    }
                });
            }
            if let Some(i) = remove {
                bands.remove(i);
            }
            if ui.small_button("Add band").clicked() {
                bands.push(safety::BandLimit {
                    name: "new".into(),
                    lo_hz: 144e6,
                    hi_hz: 146e6,
                    max_power_w: 10.0,
                });
            }
        } else if !sc.licence.bands().is_empty() {
            let t: Vec<String> = sc
                .licence
                .bands()
                .iter()
                .map(|b| format!("{} {:.0} W", b.name, b.max_power_w))
                .collect();
            ui.small(format!(
                "Example table: {}. Check your national rules.",
                t.join(", ")
            ));
        }
        ui.horizontal(|ui| {
            ui.label("Time limit");
            ui.add(
                egui::DragValue::new(&mut sc.time_limit_s)
                    .range(1.0..=safety::MAX_TIME_LIMIT_S)
                    .suffix(" s"),
            );
            ui.label("ID every");
            ui.add(
                egui::DragValue::new(&mut sc.id_interval_s)
                    .range(10.0..=600.0)
                    .suffix(" s"),
            );
            ui.add(
                egui::DragValue::new(&mut sc.id_wpm)
                    .range(5.0..=40.0)
                    .suffix(" WPM"),
            );
        });
        ui.checkbox(
            &mut sc.radio_output,
            RichText::new("Enable radio output (RF from the antenna; not saved)")
                .color(Color32::LIGHT_RED),
        );
    }
}
