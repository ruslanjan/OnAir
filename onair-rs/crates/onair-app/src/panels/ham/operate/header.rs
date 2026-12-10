// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ham header, above the sub-tabs of every Ham page: the dial, the
//! mode radios, the band buttons, the callsign and grid, the licence, Halt
//! TX and Arm TX, and the station setup window (`hamStationHeader`,
//! `hamBandBar` and `hamSetupWizard` of the C++ app).

use super::*;
use onair_core::Station;
use onair_ham::band::{band_name_for, call_valid, grid_valid};
use onair_ham::qso::BAND_DIALS;
use onair_tx::safety::LicenceClass;

/// The steps of the station setup.
const STEPS: [&str; 4] = ["Station", "Licence", "Transmit output", "Done"];

/// The licence classes that the header offers (the TX panel can set a custom one).
pub(super) fn licence_name(l: &LicenceClass) -> &'static str {
    match l {
        LicenceClass::None => "no licence",
        LicenceClass::Entry => "entry",
        LicenceClass::Intermediate => "intermediate",
        LicenceClass::Full => "full",
        LicenceClass::Custom(_) => "custom",
    }
}

impl OperatePanel {
    pub(super) fn header_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let dial = cx.center + cx.offset;
        let band = band_name_for(dial);
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("{:.4}", dial / 1e6))
                    .size(22.0)
                    .strong(),
            )
            .on_hover_text("The dial frequency (MHz): the top bar's centre and offset.");
            ui.label(RichText::new(format!("MHz {band}")).weak());
            if band.is_empty() {
                ui.colored_label(Color32::from_rgb(255, 160, 60), "not an amateur band");
            }
            if let Some((t, at)) = self.hub.borrow().toast.clone()
                && now_utc() - at < 6.0
            {
                ui.colored_label(Color32::LIGHT_BLUE, t);
            }
        });
        // the mode radios
        ui.horizontal_wrapped(|ui| {
            for m in SlotMode::ALL {
                let label = if m == SlotMode::Wspr {
                    "WSPR beacon"
                } else {
                    m.name()
                };
                if ui.radio(self.s.mode == m, label).clicked() && self.s.mode != m {
                    self.set_mode(m, cx);
                }
            }
        });
        // the band buttons
        ui.horizontal_wrapped(|ui| {
            for b in BAND_DIALS {
                let mhz = self.s.mode.dial_mhz(b.0);
                if mhz <= 0.0 {
                    continue;
                }
                if ui
                    .selectable_label(band == b.0, b.0)
                    .on_hover_text(format!("{mhz:.4} MHz, the usual frequency"))
                    .clicked()
                {
                    self.tune(mhz * 1e6, cx);
                }
            }
        });
        // the station
        if self.call_edit.is_empty() && !cx.station.callsign.is_empty() {
            self.call_edit = cx.station.callsign.clone();
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("Callsign");
            if ui
                .add(egui::TextEdit::singleline(&mut self.call_edit).desired_width(90.0))
                .changed()
            {
                self.call_edit = self.call_edit.trim().to_ascii_uppercase();
                cx.set_station(Station {
                    callsign: self.call_edit.clone(),
                    ..cx.station.clone()
                });
            }
            ui.label("Grid");
            if ui
                .add(egui::TextEdit::singleline(&mut self.s.grid).desired_width(60.0))
                .changed()
            {
                self.s.grid = self.s.grid.trim().to_ascii_uppercase();
            }
            if ui
                .small_button("Setup")
                .on_hover_text("Station setup: callsign, grid, licence, transmit output")
                .clicked()
            {
                self.wizard = Some(0);
            }
            ui.small_button("?").on_hover_ui(shortcuts_ui);
            let mut lic = self.s.out.safety.licence.clone();
            egui::ComboBox::from_id_salt("ham_licence")
                .selected_text(format!("Licence: {}", licence_name(&lic)))
                .show_ui(ui, |ui| {
                    for l in [
                        LicenceClass::None,
                        LicenceClass::Entry,
                        LicenceClass::Intermediate,
                        LicenceClass::Full,
                    ] {
                        let n = licence_name(&l);
                        ui.selectable_value(&mut lic, l, n);
                    }
                });
            self.s.out.safety.licence = lic;
        });
        if !self.station_ok() {
            ui.colored_label(
                Color32::from_rgb(255, 180, 80),
                "Enter your callsign and a 4 or 6 character grid locator.",
            );
        }
        if self.s.out.safety.licence == LicenceClass::None {
            ui.colored_label(
                Color32::from_rgb(255, 180, 80),
                "No licence set: the dummy load and IQ files work; a radio refuses to transmit.",
            );
        }
        self.arm_row(ui);
        self.wizard_ui(ui, cx);
        if !self.s.setup_done && self.wizard.is_none() && !self.station_ok() {
            self.wizard = Some(0);
            self.s.setup_done = true;
        }
    }

    fn arm_row(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            let halt = egui::Button::new(RichText::new("Halt TX").color(Color32::WHITE)).fill(Color32::from_rgb(140, 38, 25));
            if ui.add(halt).on_hover_text("Stops at once: the burst, the QSO and the beacon; disarms (Esc)").clicked() {
                self.halt();
            }
            let (text, fill) =
                if self.armed { ("ARMED: click to disarm", Color32::from_rgb(190, 25, 25)) } else { ("Arm TX", Color32::from_gray(75)) };
            let arm = egui::Button::new(RichText::new(text).color(Color32::WHITE)).fill(fill);
            if ui
                .add(arm)
                .on_hover_text(
                    "Nothing is sent unless this is armed. It is never saved; Halt and the watchdog disarm it. \
                     The TX path then checks the output, the licence, the band and the time limit.",
                )
                .clicked()
            {
                self.armed = !self.armed;
                self.eng.user_action(now_utc());
                self.beacon.user_action();
            }
            ui.label(RichText::new(format!("to: {}", target_name(self.s.out.target))).weak());
            if let Some(r) = &self.running {
                ui.colored_label(Color32::from_rgb(255, 90, 80), format!("TX  {}", r.msg));
            } else if !self.status.is_empty() {
                ui.colored_label(Color32::from_rgb(255, 205, 100), &self.status);
            }
        });
    }

    pub(super) fn set_mode(&mut self, m: SlotMode, cx: &mut PanelCtx<'_>) {
        let band = band_name_for(cx.center + cx.offset).to_owned();
        self.halt();
        self.status.clear();
        self.s.mode = m;
        self.rows.clear();
        self.sel = None;
        cx.set_mode(mode_id(m));
        let mhz = m.dial_mhz(&band);
        if mhz > 0.0 {
            self.tune(mhz * 1e6, cx);
        }
    }

    /// Tune the dial (centre + offset) to `hz`: the offset stays.
    pub(super) fn tune(&mut self, hz: f64, cx: &mut PanelCtx<'_>) {
        if self.eng.active() {
            self.eng.halt();
        }
        cx.tune(Some(hz - cx.offset), None);
    }

    fn wizard_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let Some(mut step) = self.wizard else { return };
        let mut open = true;
        // in the middle of the screen: not over the menu bar and the tab row
        let mid = ui.ctx().content_rect().center();
        egui::Window::new("Station setup")
            .id(egui::Id::unique("ham_setup"))
            .open(&mut open)
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(mid)
            .show(ui.ctx(), |ui| {
                ui.horizontal(|ui| {
                    for (i, s) in STEPS.iter().enumerate() {
                        let t = RichText::new(format!("{} {s}", i + 1));
                        ui.label(if i == step { t.color(Color32::LIGHT_BLUE) } else { t.weak() });
                    }
                });
                ui.separator();
                let mut can_next = true;
                match step {
                    0 => {
                        ui.label("Your callsign and your grid locator go into every message and every log entry.");
                        ui.horizontal(|ui| {
                            ui.label("Callsign");
                            if ui.text_edit_singleline(&mut self.call_edit).changed() {
                                self.call_edit = self.call_edit.trim().to_ascii_uppercase();
                                cx.set_station(Station { callsign: self.call_edit.clone(), ..cx.station.clone() });
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Grid");
                            ui.text_edit_singleline(&mut self.s.grid);
                            if let Some(g) = cx.station.locator().filter(|g| !g.eq_ignore_ascii_case(&self.s.grid))
                                && ui.small_button(format!("From my position: {g}")).clicked()
                            {
                                self.s.grid = g.to_ascii_uppercase();
                            }
                        });
                        let (c, g) = (call_valid(&self.call_edit), grid_valid(&self.s.grid));
                        if !self.call_edit.is_empty() && !c {
                            ui.colored_label(Color32::from_rgb(255, 160, 80), "That does not look like a callsign.");
                        }
                        if !self.s.grid.is_empty() && !g {
                            ui.colored_label(
                                Color32::from_rgb(255, 160, 80),
                                "A grid is 2 letters, 2 digits and optionally 2 letters (KO24 / KO24pq).",
                            );
                        }
                        if c {
                            let h = DxccDb::builtin().lookup(&self.call_edit);
                            ui.label(RichText::new(format!("Callsign of {}, CQ {}, ITU {}", h.name(), h.cqz, h.ituz)).weak());
                        }
                        can_next = c && g;
                    }
                    1 => {
                        ui.label(
                            "A radio transmits only after Arm TX, with a licence class, a valid callsign and a signal inside a band of \
                         that class. The bands of the classes are examples: national rules differ, and you are responsible for \
                         your transmissions and your hardware.",
                        );
                        let mut lic = self.s.out.safety.licence.clone();
                        for l in [LicenceClass::None, LicenceClass::Entry, LicenceClass::Intermediate, LicenceClass::Full] {
                            let n = licence_name(&l);
                            ui.radio_value(&mut lic, l, n);
                        }
                        self.s.out.safety.licence = lic;
                    }
                    2 => self.out_ui(ui),
                    _ => {
                        ui.label(format!(
                            "{}  {}   licence: {}",
                            cx.station.callsign,
                            self.s.grid,
                            licence_name(&self.s.out.safety.licence)
                        ));
                        ui.label(format!("Transmit to: {}", target_name(self.s.out.target)));
                        ui.label(
                            "Next: pick a band, wait for the decodes, then double click a CQ (or press Answer best CQ). \
                         Arm TX before the first transmission. The Guide tab tells more.",
                        );
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if step > 0 && ui.button("Back").clicked() {
                        step -= 1;
                    }
                    if ui.add_enabled(can_next, egui::Button::new(if step + 1 < STEPS.len() { "Next" } else { "Finish" })).clicked() {
                        if step + 1 < STEPS.len() {
                            step += 1;
                        } else {
                            self.s.setup_done = true;
                            step = usize::MAX;
                        }
                    }
                });
            });
        self.wizard = (open && step != usize::MAX).then_some(step);
    }

    /// Where the transmissions go: the dummy load by default.
    pub(super) fn out_ui(&mut self, ui: &mut Ui) {
        let o = &mut self.s.out;
        ui.horizontal_wrapped(|ui| {
            ui.label("Transmit to");
            for t in [Target::DummyLoad, Target::IqFile, Target::Radio] {
                ui.radio_value(&mut o.target, t, target_name(t));
            }
        });
        match o.target {
            Target::IqFile => {
                ui.horizontal(|ui| {
                    ui.label(format!(
                        "Folder: {}",
                        o.folder.as_ref().map_or_else(
                            || "(the working folder)".into(),
                            |p| p.display().to_string()
                        )
                    ));
                    if ui.button("Choose...").clicked()
                        && let Some(p) = rfd::FileDialog::new().pick_folder()
                    {
                        o.folder = Some(p);
                    }
                });
            }
            Target::Radio => {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Driver");
                    ui.add(egui::TextEdit::singleline(&mut o.radio_driver).desired_width(90.0));
                    ui.label("Arguments");
                    ui.add(egui::TextEdit::singleline(&mut o.radio_args).desired_width(160.0));
                    ui.label("Power W");
                    ui.add(egui::DragValue::new(&mut o.power_w).range(0.0..=1500.0));
                });
                ui.checkbox(
                    &mut o.safety.radio_output,
                    "Radio output on (until the app closes; never saved)",
                );
            }
            _ => {}
        }
        ui.horizontal(|ui| {
            ui.label("Level");
            ui.add(egui::Slider::new(&mut o.level, 0.05..=1.0));
        });
    }
}

pub(super) fn target_name(t: Target) -> &'static str {
    match t {
        Target::DummyLoad => "dummy load",
        Target::IqFile => "IQ file",
        Target::Network => "network",
        Target::Radio => "radio",
        Target::SoundCard => "sound card",
    }
}

/// The keyboard shortcuts of the Operate page.
pub(crate) const SHORTCUTS: &[(&str, &str)] = &[
    ("Esc", "Halt TX: stop at once, disarm"),
    ("F4", "clear the DX call (stop the QSO)"),
    ("F6", "call CQ"),
    ("F7", "answer the best CQ of the last slot (new DXCC first)"),
    ("Enter", "call the station picked in the decode list"),
    (
        "Ctrl+1 .. Ctrl+6",
        "send message Tx1 .. Tx6 in the next slot",
    ),
];

pub(crate) fn shortcuts_ui(ui: &mut Ui) {
    egui::Grid::new("ham_keys").striped(true).show(ui, |ui| {
        for (k, v) in SHORTCUTS {
            ui.label(RichText::new(*k).strong());
            ui.label(*v);
            ui.end_row();
        }
    });
    ui.label(RichText::new("Arm TX has no shortcut on purpose: it is always a click.").weak());
}
