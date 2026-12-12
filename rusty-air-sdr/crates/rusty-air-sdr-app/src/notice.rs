// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A short note at the bottom of the window for an action whose result is
//! not otherwise on the screen: "Copied to the clipboard", "Saved …",
//! "Found 2 radios". Any button that copies text gets "Copied" by itself
//! ([`ui`] sees the copy in the output of the frame).

use egui::{Context, Id};

/// How long a note stays (seconds).
const SHOW_S: f64 = 3.0;

fn key() -> Id {
    Id::unique("rusty-air-sdr-notice")
}

/// Show `text` for a few seconds.
pub fn show(ctx: &Context, text: impl Into<String>) {
    let now = ctx.input(|i| i.time);
    ctx.data_mut(|d| d.insert_temp(key(), (text.into(), now)));
}

/// The note shown now, if any.
pub fn current(ctx: &Context) -> Option<String> {
    let now = ctx.input(|i| i.time);
    ctx.data(|d| d.get_temp::<(String, f64)>(key())).filter(|(_, t)| now - t < SHOW_S).map(|(s, _)| s)
}

/// Draw the note `gap` above the bottom of the window: above the status
/// and receiver bars, or the tab bar of the phone layout, over the lower
/// edge of the waterfall. Call once a frame after everything else.
pub fn ui(ctx: &Context, gap: f32) {
    let copied = ctx.output(|o| o.commands.iter().any(|c| matches!(c, egui::OutputCommand::CopyText(t) if !t.is_empty())));
    if copied {
        show(ctx, "Copied to the clipboard");
    }
    let Some(text) = current(ctx) else { return };
    let rect = ctx.content_rect();
    egui::Area::new(key().with("area"))
        .order(egui::Order::Tooltip)
        .interactable(false)
        .pivot(egui::Align2::CENTER_BOTTOM)
        .fixed_pos(egui::pos2(rect.center().x, rect.bottom() - gap))
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.label(text);
            });
        });
    ctx.request_repaint_after(std::time::Duration::from_millis(500));
}
