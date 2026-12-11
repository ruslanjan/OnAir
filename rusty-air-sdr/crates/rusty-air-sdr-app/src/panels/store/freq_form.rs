// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Add entry" form of the Frequencies window.

use super::frequencies::FrequenciesPanel;
use super::*;
use rusty_air_sdr_store::freqdb::FreqEntry;
use rusty_air_sdr_store::freqdb_user as user;

/// The "Add entry" form.
#[derive(Default)]
pub(super) struct AddForm {
    pub(super) open: bool,
    pub(super) mhz: String,
    pub(super) bw_khz: String,
    pub(super) name: String,
    pub(super) mode: String,
    pub(super) region: String,
    pub(super) category: String,
    pub(super) notes: String,
    pub(super) error: String,
}

impl AddForm {
    /// The entry of the form, or what is wrong with it.
    fn entry(&self) -> Result<FreqEntry, String> {
        let hz = memory::parse_freq(&self.mhz)
            .filter(|h| *h > 0)
            .ok_or("Type the frequency in MHz, for example 145.500.")?;
        if self.name.trim().is_empty() {
            return Err("Type a name.".into());
        }
        let bw = self.bw_khz.trim().replace(',', ".");
        let bw_hz = if bw.is_empty() {
            0.0
        } else {
            bw.parse::<f64>()
                .ok()
                .filter(|b| (0.0..=100_000.0).contains(b))
                .ok_or("The bandwidth is in kHz, for example 12.5.")?
                * 1000.0
        };
        Ok(FreqEntry {
            hz,
            mode: if self.mode.is_empty() {
                user::GENERAL.into()
            } else {
                self.mode.clone()
            },
            name: self.name.trim().into(),
            region: self.region.trim().into(),
            category: self.category.trim().into(),
            notes: self.notes.trim().into(),
            source: String::new(),
            bw_hz,
        })
    }
}

impl FrequenciesPanel {
    pub(super) fn add_form_ui(&mut self, ui: &mut Ui) {
        if !self.add.open {
            return;
        }
        ui.separator();
        ui.strong("Add entry");
        egui::Grid::new("store-freq-add")
            .num_columns(2)
            .show(ui, |ui| {
                let row = |ui: &mut Ui, label: &str, text: &mut String, hint: &str| {
                    ui.label(label);
                    ui.add(
                        egui::TextEdit::singleline(text)
                            .hint_text(hint)
                            .desired_width(260.0),
                    );
                    ui.end_row();
                };
                row(ui, "Name", &mut self.add.name, "");
                row(ui, "Frequency (MHz)", &mut self.add.mhz, "145.500");
                row(
                    ui,
                    "Mode",
                    &mut self.add.mode,
                    "mode id, empty: frequency only",
                );
                row(ui, "Bandwidth (kHz)", &mut self.add.bw_khz, "0: automatic");
                row(ui, "Region", &mut self.add.region, "GLOBAL, EU, US …");
                row(ui, "Category", &mut self.add.category, "");
                row(ui, "Notes", &mut self.add.notes, "");
            });
        if !self.add.error.is_empty() {
            ui.colored_label(ui.visuals().error_fg_color, &self.add.error);
        }
        ui.horizontal(|ui| {
            if ui.button("Save").clicked() {
                match self.add.entry() {
                    Err(e) => self.add.error = e,
                    Ok(e) if !self.add.mode.is_empty() && !mode_known(&self.add.mode) => {
                        self.add.error =
                            format!("This build has no mode with the id \"{}\".", e.mode)
                    }
                    Ok(e) => {
                        if self.add_entry(e) {
                            self.add.open = false;
                            self.status = "Entry added.".into();
                        } else {
                            self.add.error =
                                "An entry with this frequency and mode exists already.".into();
                        }
                    }
                }
            }
            if ui.button("Cancel").clicked() {
                self.add.open = false;
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_form_checks_the_input() {
        let mut f = AddForm {
            mhz: "abc".into(),
            name: "x".into(),
            ..AddForm::default()
        };
        assert!(f.entry().is_err());
        f.mhz = "145,5".into();
        f.bw_khz = "12.5".into();
        let e = f.entry().unwrap();
        assert_eq!(
            (e.hz, e.bw_hz, e.mode.as_str()),
            (145_500_000, 12_500.0, user::GENERAL)
        );
        f.name.clear();
        assert!(f.entry().is_err());
    }
}
