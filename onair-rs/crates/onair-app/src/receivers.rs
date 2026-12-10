// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receivers and their row at the bottom of the window ("RX 1 +"), as
//! in the C++ app: each receiver is a whole [`OnAirApp`] with its own
//! engine, radio, mode and panels. The row selects the receiver on the
//! screen; the others continue in the background. Only one receiver plays
//! its sound. A receiver costs CPU, so the row starts with one.

use crate::app::{OnAirApp, Options};
use crate::widgets::icons::{Icon, icon_button};
use egui::{Color32, Panel, Sense, Ui, vec2};
use std::time::Duration;

pub const MAX_RECEIVERS: u8 = 4;
/// Bit n: receiver n was open at exit (n = 2..=4).
const OPEN_KEY: &str = "onair-rx-open";

/// The storage key of receiver `id`: the first receiver uses the plain key.
pub fn rx_key(key: &str, id: u8) -> String {
    if id <= 1 {
        key.to_owned()
    } else {
        format!("{key}.rx{id}")
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Act {
    Select(u8),
    Hear(u8),
    Close(u8),
    Add,
}

pub struct Receivers {
    apps: Vec<OnAirApp>,
    /// The receiver on the screen and the one that plays its sound (ids).
    shown: u8,
    heard: u8,
    no_engine: bool,
    /// A screenshot run: one receiver, nothing saved.
    shot: bool,
}

impl Receivers {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> Receivers {
        let (shot, no_engine) = (opts.screenshot.is_some(), opts.no_engine);
        let mut r = Receivers {
            apps: vec![OnAirApp::new(cc, opts)],
            shown: 1,
            heard: 1,
            no_engine,
            shot,
        };
        let mask = cc
            .storage
            .filter(|_| !shot)
            .and_then(|st| eframe::get_value::<u32>(st, OPEN_KEY))
            .unwrap_or(0);
        for id in 2..=MAX_RECEIVERS {
            if mask & (1 << id) != 0 {
                r.open(&cc.egui_ctx, cc.storage, id);
            }
        }
        r
    }

    fn open(&mut self, ctx: &egui::Context, storage: Option<&dyn eframe::Storage>, id: u8) {
        let opts = Options {
            no_engine: self.no_engine,
            ..Options::default()
        };
        self.apps.push(OnAirApp::with_id(ctx, storage, opts, id));
        self.apps.sort_by_key(|a| a.rx_id);
    }

    /// Opens the receiver with the lowest free number and shows it.
    fn add(&mut self, ctx: &egui::Context, storage: Option<&dyn eframe::Storage>) {
        let free = (2..=MAX_RECEIVERS).find(|id| self.apps.iter().all(|a| a.rx_id != *id));
        if let Some(id) = free {
            self.open(ctx, storage, id);
            self.shown = id;
        }
    }

    /// Stops receiver `id` (not the first) and lets its radio go.
    fn close(&mut self, id: u8) {
        if id < 2 {
            return;
        }
        if let Some(i) = self.apps.iter().position(|a| a.rx_id == id) {
            let mut a = self.apps.remove(i);
            eframe::App::on_exit(&mut a, None);
        }
        if self.shown == id {
            self.shown = 1;
        }
        if self.heard == id {
            self.heard = self.shown;
        }
    }

    fn row(&self, ui: &mut Ui) -> Option<Act> {
        let mut act = None;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            for a in &self.apps {
                let id = a.rx_id;
                let (running, what) = a.rx_summary();
                let (dot_rect, _) = ui.allocate_exact_size(vec2(14.0, 22.0), Sense::hover());
                let dot = if running {
                    Color32::from_rgb(110, 200, 120)
                } else {
                    Color32::from_gray(110)
                };
                ui.painter().circle_filled(dot_rect.center(), 3.5, dot);
                let chip = egui::Button::selectable(self.shown == id, format!("RX {id}  {what}"));
                let tip = if running {
                    "Receiving. Select to show this receiver."
                } else {
                    "Stopped. Select to show this receiver."
                };
                if ui.add(chip).on_hover_text(tip).clicked() {
                    act = Some(Act::Select(id));
                }
                let heard = self.heard == id;
                let icon = if heard {
                    Icon::Speaker
                } else {
                    Icon::SpeakerOff
                };
                if icon_button(
                    ui,
                    icon,
                    &format!("Hear RX {id}"),
                    false,
                    heard,
                    vec2(26.0, 22.0),
                    None,
                )
                .on_hover_text(
                    "Only one receiver plays its sound at a time: select to hear this one",
                )
                .clicked()
                {
                    act = Some(Act::Hear(id));
                }
                if id > 1
                    && icon_button(
                        ui,
                        Icon::Close,
                        &format!("Close RX {id}"),
                        false,
                        false,
                        vec2(22.0, 22.0),
                        None,
                    )
                    .on_hover_text("Close this receiver: it stops and lets its radio go")
                    .clicked()
                {
                    act = Some(Act::Close(id));
                }
                ui.separator();
            }
            let room = self.apps.len() < usize::from(MAX_RECEIVERS) && !self.shot;
            let add = ui
                .add_enabled_ui(room, |ui| {
                    icon_button(
                        ui,
                        Icon::Plus,
                        "Add a receiver",
                        false,
                        false,
                        vec2(26.0, 22.0),
                        None,
                    )
                })
                .inner;
            let tip = if room {
                "Add a receiver: another radio with its own mode. Each receiver uses more CPU."
            } else {
                "The most receivers are open"
            };
            if add.on_hover_text(tip).on_disabled_hover_text(tip).clicked() {
                act = Some(Act::Add);
            }
        });
        act
    }
}

impl eframe::App for Receivers {
    fn ui(&mut self, ui: &mut Ui, frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let mut busy = false;
        for a in &mut self.apps {
            a.silenced = a.rx_id != self.heard;
            if a.rx_id != self.shown {
                a.background(&ctx);
                busy |= a.running();
            }
        }
        let row = Panel::bottom("receiver-row").show(ui, |ui| self.row(ui));
        crate::tour::mark(&ctx, crate::tour::Anchor::Receivers, row.response.rect);
        let act = row.inner;
        if let Some(a) = self.apps.iter_mut().find(|a| a.rx_id == self.shown) {
            a.ui(ui, frame);
        }
        match act {
            Some(Act::Select(id)) => self.shown = id,
            Some(Act::Hear(id)) => self.heard = id,
            Some(Act::Close(id)) => self.close(id),
            Some(Act::Add) => self.add(&ctx, frame.storage()),
            None => {}
        }
        if busy {
            // the receivers in the background give their data to the panels
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        if self.shot {
            return;
        }
        for a in &mut self.apps {
            a.save(storage);
        }
        let mask = self
            .apps
            .iter()
            .filter(|a| a.rx_id > 1)
            .fold(0u32, |m, a| m | 1 << a.rx_id);
        eframe::set_value(storage, OPEN_KEY, &mask);
    }

    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        for a in &mut self.apps {
            a.on_exit(gl);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::App as _;
    use egui_kittest::Harness;
    use egui_kittest::kittest::Queryable;

    #[test]
    fn keys_of_the_receivers() {
        assert_eq!(rx_key("onair-settings", 1), "onair-settings");
        assert_eq!(rx_key("panel.memories", 3), "panel.memories.rx3");
    }

    #[test]
    fn the_row_adds_selects_and_closes_receivers() {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx);
        let mut rx = Receivers::new(
            &cc,
            Options {
                no_engine: true,
                ..Options::default()
            },
        );
        let mut frame = eframe::Frame::_new_kittest();
        // the check of the names is for the tests of the parts; this one is of the row
        let mut h = Harness::builder()
            .with_size(vec2(1400.0, 840.0))
            .with_accessibility_check(false)
            .build_ui(move |ui| {
                rx.ui(ui, &mut frame);
                ui.ctx().data_mut(|d| {
                    d.insert_temp(egui::Id::NULL, (rx.apps.len(), rx.shown, rx.heard))
                });
            });
        let state = |h: &Harness<'_>| {
            h.ctx
                .data(|d| d.get_temp::<(usize, u8, u8)>(egui::Id::NULL))
                .unwrap()
        };
        h.run();
        assert_eq!(state(&h), (1, 1, 1));
        h.get_by_label("Add a receiver").click();
        h.run();
        assert_eq!(state(&h), (2, 2, 1));
        h.get_by_label("Hear RX 2").click();
        h.run();
        assert_eq!(state(&h), (2, 2, 2));
        h.get_by_label_contains("RX 1  ").click();
        h.run();
        assert_eq!(state(&h).1, 1);
        h.get_by_label("Close RX 2").click();
        h.run();
        assert_eq!(state(&h), (1, 1, 1));
    }
}
