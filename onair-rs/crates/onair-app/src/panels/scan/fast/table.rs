// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel list of the Sweep tab: one row per channel, active ones
//! first, with Tune, Save, Lock, Prio and x.

use super::FastPanel;
use super::controls::AMBER;
use crate::panels::PanelCtx;
use egui::{Color32, RichText, Ui};
use onair_scan::fastscan::{ChannelInfo, FastScanCmd};

/// The headers of the list.
pub(in crate::panels::scan) const HEADERS: [&str; 12] =
    ["MHz", "Type", "Seen", "BW kHz", "Peak dBFS", "SNR dB", "Best", "First seen", "Last seen", "Hits", "State", ""];

/// Unix seconds as "HH:MM:SS" UTC.
fn hms(t: f64) -> String {
    super::super::clock(t)
}

/// The rows that the list shows, in its order: active first, then the
/// newest.
pub(in crate::panels::scan) fn rows(channels: &[ChannelInfo], reliable_only: bool) -> Vec<&ChannelInfo> {
    let mut v: Vec<&ChannelInfo> = channels.iter().filter(|c| !reliable_only || c.reliable()).collect();
    v.sort_by(|a, b| b.hit.active.cmp(&a.hit.active).then(b.hit.last_seen.total_cmp(&a.hit.last_seen)));
    v
}

/// What a button of a row asks for.
enum Act {
    Tune,
    Save,
    Lock,
    Prio,
    Remove,
}

impl FastPanel {
    pub(super) fn table_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let channels = self.snap.channels.clone();
        let rows = rows(&channels, self.saved.reliable_only);
        let mut unlock = None;
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("Channels ({})", rows.len()));
            ui.label(RichText::new("locked:").weak());
            if self.snap.locked.is_empty() {
                ui.label(RichText::new("-").weak());
            }
            for f in &self.snap.locked {
                if ui.small_button(format!("{:.4} x", f / 1e6)).on_hover_text("Unlock").clicked() {
                    unlock = Some(*f);
                }
            }
            if !self.snap.priority.is_empty() {
                ui.label(RichText::new(format!("priority: {}", self.snap.priority.iter().map(|f| format!("{:.4}", f / 1e6)).collect::<Vec<_>>().join(", "))).weak());
            }
        });
        if let Some(f) = unlock {
            self.command(FastScanCmd::Unlock(f));
        }
        let mut act: Option<(Act, usize)> = None;
        egui::ScrollArea::both().id_salt("fs-table").auto_shrink([false, false]).show(ui, |ui| {
            egui::Grid::new("fs-channels").striped(true).num_columns(HEADERS.len()).spacing([14.0, 3.0]).show(ui, |ui| {
                for h in HEADERS {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for (i, c) in rows.iter().enumerate() {
                    let h = &c.hit;
                    let sel = self.selected == Some(h.id);
                    if ui.selectable_label(sel, format!("{:.4}", h.freq_hz / 1e6)).on_hover_text("Click: tune and listen").clicked() {
                        self.selected = Some(h.id);
                        act = Some((Act::Tune, i));
                    }
                    let label = self.extras.label_at(h.freq_hz);
                    let ty = match label.filter(|l| !l.name.is_empty()) {
                        Some(l) => format!("{}: {}", c.type_text(), l.name),
                        None => c.type_text().to_string(),
                    };
                    let r = if c.reliable() { ui.label(ty) } else { ui.label(RichText::new(ty).color(AMBER)) };
                    if let Some(l) = label {
                        r.on_hover_text(&l.headline);
                    }
                    ui.label(format!("{} sweeps, {:.0}%", c.sweeps, c.presence * 100.0));
                    ui.label(format!("{:.1}", h.bw_hz / 1e3));
                    ui.label(format!("{:.1}", h.peak_db));
                    ui.label(format!("{:.1}", h.snr_db));
                    ui.label(format!("{:.1}", h.max_snr_db));
                    ui.label(hms(h.first_seen));
                    ui.label(hms(h.last_seen));
                    ui.label(h.count.to_string());
                    if h.active {
                        ui.colored_label(Color32::from_rgb(90, 220, 110), "active");
                    } else {
                        ui.label(RichText::new("idle").weak());
                    }
                    ui.horizontal(|ui| {
                        if ui.small_button("Tune").clicked() {
                            act = Some((Act::Tune, i));
                        }
                        if ui.small_button("Save").on_hover_text("Add to the memories (group Fast scan) with the guessed mode").clicked() {
                            act = Some((Act::Save, i));
                        }
                        if ui.small_button("Lock").on_hover_text("Lockout: ignore this frequency from now on").clicked() {
                            act = Some((Act::Lock, i));
                        }
                        let prio = if h.priority { "Prio *" } else { "Prio" };
                        if ui.small_button(prio).on_hover_text("Priority: its step is visited more often").clicked() {
                            act = Some((Act::Prio, i));
                        }
                        if ui.small_button("x").on_hover_text("Remove the row (it comes back if the signal does)").clicked() {
                            act = Some((Act::Remove, i));
                        }
                    });
                    ui.end_row();
                }
            });
            if rows.is_empty() {
                ui.label(RichText::new("No channels yet.").weak());
            }
        });
        let Some((a, i)) = act else { return };
        let h = rows[i].hit;
        match a {
            Act::Tune => self.tune(cx, h.freq_hz),
            Act::Save => self.save_hit(cx, &h),
            Act::Lock => self.command(FastScanCmd::Lock(h.id)),
            Act::Prio if h.priority => {
                let f = self.snap.priority.iter().copied().min_by(|a, b| (a - h.freq_hz).abs().total_cmp(&(b - h.freq_hz).abs())).unwrap_or(h.freq_hz);
                self.command(FastScanCmd::Unprio(f));
            }
            Act::Prio => self.command(FastScanCmd::Prio(h.id)),
            Act::Remove => self.command(FastScanCmd::Remove(h.id)),
        }
    }
}
