// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Push to talk: the hold button, the release check of each frame and the time limit.
//!
//! The button sees its release only while it is drawn. Thus [`TxPanel::ptt_tick`] (called from `tick`, each
//! frame, also when the panel is closed) stops the transmission when the button was not drawn in the last
//! frame, the pointer is not down on it, or the window has no focus.

use super::*;

/// The longest push-to-talk transmission when "until stopped" is set (s).
pub(super) const PTT_MAX_S: f64 = 120.0;

/// What the release check knows of the last frame.
#[derive(Default)]
pub(super) struct PttState {
    /// The button was drawn since the last tick.
    pub drawn: bool,
    /// The area of the button when it was last drawn.
    pub rect: Option<egui::Rect>,
    /// The context that drew the button (to read the pointer in `tick`).
    pub ctx: Option<egui::Context>,
}

/// True while push to talk must stay on: the button was drawn, the window has focus and the primary pointer
/// button is down on the button.
pub(super) fn ptt_held(drawn: bool, focused: bool, pointer_down: bool, on_button: bool) -> bool {
    drawn && focused && pointer_down && on_button
}

/// The time limit of a transmission (s, None: until stopped). Push to talk always has a limit: the smaller of
/// [`PTT_MAX_S`] and the safety time limit.
pub(super) fn duration_s(s: &Saved, ptt: bool) -> Option<f64> {
    let set = (!s.endless).then_some(s.seconds.max(0.1));
    if !ptt {
        return set;
    }
    let limit = PTT_MAX_S.min(safety::effective_time_limit(&s.safety));
    Some(set.map_or(limit, |d| d.min(limit)))
}

impl TxPanel {
    /// Voice from the microphone with the hold button.
    pub(super) fn ptt_mode(&self) -> bool {
        self.s.what == What::Voice && self.s.audio == AudioIn::Microphone && self.s.ptt_hold
    }

    /// Stop push to talk when the button is not held (each frame, before the panel is drawn).
    pub(super) fn ptt_tick(&mut self) {
        let drawn = std::mem::take(&mut self.ptt.drawn);
        if !self.ptt_down {
            return;
        }
        let rect = self.ptt.rect;
        let (focused, down, on) = self.ptt.ctx.as_ref().map_or((false, false, false), |c| {
            c.input(|i| {
                let on = i
                    .pointer
                    .latest_pos()
                    .zip(rect)
                    .is_some_and(|(p, r)| r.contains(p));
                (i.focused, i.pointer.primary_down(), on)
            })
        });
        if !ptt_held(drawn, focused, down, on) {
            self.ptt_release();
        }
    }

    fn ptt_release(&mut self) {
        self.ptt_down = false;
        self.ptt_start = false;
        self.stop();
        self.message = "push to talk released".into();
    }

    /// The hold button.
    pub(super) fn ptt_button_ui(&mut self, ui: &mut Ui) {
        let busy = self.starting.is_some();
        let label = if self.ptt_down {
            "ON AIR: release to stop"
        } else {
            "PUSH TO TALK (hold)"
        };
        let fill = if self.ptt_down {
            Color32::DARK_RED
        } else {
            ui.visuals().widgets.inactive.bg_fill
        };
        let b = egui::Button::new(RichText::new(label).strong())
            .fill(fill)
            .min_size(egui::vec2(220.0, 36.0));
        let r = ui.add_enabled(!busy || self.ptt_down, b);
        let limit = duration_s(&self.s, true).unwrap_or(PTT_MAX_S);
        r.clone().on_hover_text(format!("Stops after {limit:.0} s"));
        self.ptt.drawn = true;
        self.ptt.rect = Some(r.rect);
        self.ptt.ctx = Some(ui.ctx().clone());
        let down = ptt_held(
            true,
            ui.input(|i| i.focused),
            r.is_pointer_button_down_on(),
            r.contains_pointer(),
        );
        if down && !self.ptt_down {
            self.ptt_down = true;
            self.ptt_start = true;
        } else if !down && self.ptt_down {
            self.ptt_release();
        }
        if self.ptt_down {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(50));
        }
    }
}
