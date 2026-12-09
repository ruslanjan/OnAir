// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The app's side of the audio clean-up pop-up, Radio settings and the
//! RATE box and second mode of the Tuner section: it draws them, sends
//! their commands and runs the calibration tap.

use super::OnAirApp;
use crate::widgets::cleanup::{cleanup_popup, popup_id};
use crate::widgets::radio_settings::{RadioReq, RadioUi, radio_settings};
use crate::widgets::tuner::{TunerUi, rate_row, second_mode};
use egui::{Rect, Ui};
use onair_engine::Command;
use onair_tools::selfcal::CalibrateTap;
use std::sync::Arc;

/// State of these parts between frames.
#[derive(Default)]
pub(super) struct MoreUi {
    /// `Options::show` (screenshots).
    pub show: Option<String>,
    pub radio: RadioUi,
    pub tuner: TunerUi,
    /// The part of `show` was opened.
    opened: bool,
    /// Frames that scrolled to it.
    frames: u32,
}

impl MoreUi {
    /// `Some(true)` in the first frames when `show` names this part (a
    /// collapsing header opens for the screenshot), else None.
    pub fn show_once(&self, part: &str) -> Option<bool> {
        (self.show.as_deref() == Some(part) && !self.opened).then_some(true)
    }

    /// Scroll the left panel to the part that `show` names (once).
    pub fn scroll_once(&mut self, part: &str, header: &egui::Response) {
        if self.show.as_deref() == Some(part) && !self.opened {
            header.scroll_to_me(Some(egui::Align::TOP));
            self.frames += 1;
            self.opened = self.frames > 3;
        }
    }
}

impl OnAirApp {
    /// The audio clean-up pop-up under its button of the top bar.
    pub(super) fn cleanup_popup(&mut self, ui: &Ui, button: Option<Rect>, clicked: bool) {
        let Some(rect) = button else { return };
        let ctx = ui.ctx().clone();
        let id = popup_id();
        if clicked {
            egui::Popup::toggle_id(&ctx, id);
        } else if !self.more.opened && self.more.show.as_deref().is_some_and(|s| s.starts_with("cleanup")) {
            // screenshots: "cleanup" or "cleanup-advanced"
            egui::Popup::open_id(&ctx, id);
            self.s.cleanup_advanced |= self.more.show.as_deref() == Some("cleanup-advanced");
            self.more.opened = true;
        }
        let snap = Arc::clone(&self.snap);
        let stats = snap.running.then_some(&snap.cleanup.stats);
        let mut out = Vec::new();
        let (bank, adv, mode) = (&mut self.s.cleanup, &mut self.s.cleanup_advanced, self.s.mode);
        egui::Popup::new(id, ctx, rect, ui.layer_id())
            .open_memory(None)
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
            .align(egui::RectAlign::BOTTOM_END)
            .gap(2.0)
            .show(|ui| cleanup_popup(ui, bank, adv, mode, stats, &mut out));
        self.send_more(out);
    }

    /// Radio settings of the left panel.
    pub(super) fn radio_settings_part(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        let mut out = Vec::new();
        let req = radio_settings(ui, &mut self.s, &snap, &mut self.more.radio, &mut out);
        self.send_more(out);
        self.calibration(req);
    }

    /// The RATE box of the Tuner section.
    pub(super) fn tuner_rate(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        let mut out = Vec::new();
        rate_row(ui, &mut self.s, &snap, &mut out);
        self.send_more(out);
    }

    /// The second mode of the Tuner section.
    pub(super) fn tuner_second(&mut self, ui: &mut Ui) {
        let snap = Arc::clone(&self.snap);
        let mut out = Vec::new();
        second_mode(ui, &mut self.s, &snap, &mut self.more.tuner, &mut out);
        self.send_more(out);
    }

    /// Send the commands of these parts; `sync` then has nothing more to
    /// send for them.
    fn send_more(&mut self, cmds: Vec<Command>) {
        if cmds.is_empty() || !self.engine.is_ok() {
            return;
        }
        for c in cmds {
            self.send(c);
        }
        self.sent.radio = Some(self.s.radio.clone());
        self.sent.rate = Some(self.s.sample_rate);
        self.sent.cleanup = Some(self.s.cleanup.clone());
        self.sent.second = Some(self.s.second.spec());
    }

    /// Start or stop the calibration tap.
    fn calibration(&mut self, req: RadioReq) {
        if (req.stop_cal || req.start_cal.is_some())
            && let Some((Some(id), _)) = self.more.radio.cal.take()
        {
            self.engine.remove_tap(id);
        }
        if let Some((kind, hz, quick)) = req.start_cal {
            let (tap, handle) = CalibrateTap::new(kind, hz, quick, self.s.ppm);
            let id = self.engine.add_tap(Box::new(tap));
            self.more.radio.cal = Some((id, handle));
        }
        if self.more.radio.cal.is_some() {
            self.poke();
        }
    }
}
