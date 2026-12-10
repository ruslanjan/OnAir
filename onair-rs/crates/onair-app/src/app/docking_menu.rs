// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! View > Docking: the switch, the commands of each panel, and the layouts
//! (save, load, delete, reset).

use super::OnAirApp;
use super::docking::tab_menu;
use crate::dock;
use egui::Ui;

impl OnAirApp {
    /// Use this tree as the layout, and keep it in the settings.
    fn dock_apply(&mut self, tree: dock::Node) {
        self.dock.set(tree);
        self.dock_save();
    }

    /// `--show` for screenshots: "dock" (docking on), "dock:<layout>" (a
    /// layout of `dock::PRESETS`), "tour" (the first-run tour) and "tour:<n>"
    /// (guided tour n); several with "+", for example "dock:Scope+tour".
    pub(super) fn apply_show(&mut self, show: &str) {
        for part in show.split('+') {
            let (what, arg) = part.split_once(':').unwrap_or((part, ""));
            match what {
                "dock" => {
                    self.s.dock.on = true;
                    if let Some(t) = dock::preset(arg) {
                        self.dock_apply(t);
                    }
                }
                "tour" => self.tour_start(arg.parse().ok()),
                _ => {}
            }
        }
    }

    pub(super) fn docking_menu(&mut self, ui: &mut Ui) {
        ui.menu_button("Docking", |ui| {
            ui.checkbox(&mut self.s.dock.on, "Use docking").on_hover_text(
                "Arrange the panels of the RX page: drag a tab onto a target, drag the bars between the panels, and save the layout under a name. Off: the fixed layout.",
            );
            ui.separator();
            if !self.s.dock.on {
                ui.weak("Turn docking on to use the commands below.");
            }
            ui.add_enabled_ui(self.s.dock.on, |ui| self.docking_commands(ui));
        });
    }

    fn docking_commands(&mut self, ui: &mut Ui) {
        ui.menu_button("Panels and windows", |ui| {
            // the built-in panels, then the open platform panels
            let mut keys: Vec<String> = dock::BUILTINS.iter().map(|b| b.0.to_owned()).collect();
            keys.extend(
                self.panels
                    .iter()
                    .map(|p| p.id())
                    .filter(|id| self.s.open_panels.contains(*id))
                    .map(str::to_owned),
            );
            let mut act = None;
            for k in &keys {
                let docked = self.dock.tree.contains(k);
                let title = self.dock_title(k);
                ui.menu_button(
                    if docked {
                        title
                    } else {
                        format!("{title} (floating)")
                    },
                    |ui| {
                        if let Some(a) = tab_menu(ui, k, docked) {
                            act = Some((k.clone(), a));
                        }
                    },
                );
            }
            if let Some((k, a)) = act {
                self.dock_act(&k, a);
            }
        });
        ui.menu_button("Save layout as", |ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.dock.save_name)
                    .hint_text("Name")
                    .desired_width(160.0),
            );
            let name = self.dock.save_name.trim().to_owned();
            let full = self.s.dock.layouts.len() >= dock::MAX_NAMED
                && !self.s.dock.layouts.iter().any(|l| l.name == name);
            let tip = if full {
                "The list of layouts is full. Delete a layout first."
            } else {
                "Type a name first."
            };
            if ui
                .add_enabled(!name.is_empty() && !full, egui::Button::new("Save"))
                .on_disabled_hover_text(tip)
                .clicked()
            {
                let tree = dock::serialise(&self.dock.tree);
                if self.s.dock.put(&name, &tree) {
                    self.dock.save_name.clear();
                }
                ui.close();
            }
        });
        ui.menu_button("Load layout", |ui| {
            let mut pick = None;
            for name in dock::PRESETS {
                if ui.button(name).clicked() {
                    pick = dock::preset(name);
                }
            }
            if !self.s.dock.layouts.is_empty() {
                ui.separator();
            }
            for l in &self.s.dock.layouts {
                if ui.button(&l.name).clicked() {
                    pick = dock::parse(&l.tree);
                }
            }
            if let Some(t) = pick {
                self.dock_apply(t);
                ui.close();
            }
        });
        ui.menu_button("Delete layout", |ui| {
            if self.s.dock.layouts.is_empty() {
                ui.weak("No saved layouts");
            }
            let mut drop = None;
            for l in &self.s.dock.layouts {
                if ui.button(&l.name).clicked() {
                    drop = Some(l.name.clone());
                }
            }
            if let Some(n) = drop {
                self.s.dock.drop_named(&n);
                ui.close();
            }
        });
        ui.separator();
        if ui
            .button("Undock all")
            .on_hover_text(
                "Every docked tool window floats again. The three panels of the page stay.",
            )
            .clicked()
        {
            for k in self.dock.tree.panels() {
                if !dock::is_builtin(&k) {
                    self.dock.tree.remove(&k);
                }
            }
            self.dock_save();
            ui.close();
        }
        if ui.button("Reset docked layout").clicked() {
            (self.s.show_left, self.s.show_decodes) = (true, true);
            self.dock_apply(dock::default_tree());
            ui.close();
        }
    }
}
