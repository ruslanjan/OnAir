// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Recent" list of the Memory window: the frequencies and modes that
//! the receiver stayed on for some seconds, the newest first.

use super::*;
use std::collections::VecDeque;

/// The receiver must stay this long on a frequency.
const STAY: Duration = Duration::from_secs(3);
const MAX: usize = 15;

#[derive(Default)]
pub(super) struct Recent {
    list: VecDeque<(u64, String)>,
    /// The frequency and mode of now, and since when.
    now: Option<(u64, String, Instant)>,
}

impl Recent {
    /// Call each frame with the tuned frequency and the mode.
    pub(super) fn note(&mut self, hz: f64, mode: &str, running: bool, t: Instant) {
        let hz = hz.round().max(0.0) as u64;
        if !running || hz == 0 {
            self.now = None;
            return;
        }
        match &self.now {
            Some((h, m, since)) if *h == hz && m == mode => {
                if t.duration_since(*since) >= STAY
                    && self.list.front().is_none_or(|f| f.0 != hz || f.1 != mode)
                {
                    self.list.retain(|e| e.0 != hz || e.1 != mode);
                    self.list.push_front((hz, mode.to_owned()));
                    self.list.truncate(MAX);
                }
            }
            _ => self.now = Some((hz, mode.to_owned(), t)),
        }
    }

    /// The list. Returns the entry to keep in the memories.
    pub(super) fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> Option<(u64, String)> {
        let mut keep = None;
        egui::CollapsingHeader::new(format!("Recent ({})", self.list.len()))
            .id_salt("mem-recent")
            .show(ui, |ui| {
                if self.list.is_empty() {
                    ui.weak("The frequencies that the receiver stays on for 3 seconds come here.");
                    return;
                }
                egui::Grid::new("mem-recent-grid")
                    .striped(true)
                    .show(ui, |ui| {
                        for (hz, mode) in &self.list {
                            let def = onair_modes::registry::lookup(mode);
                            ui.monospace(freq_text(*hz as f64));
                            ui.label(def.map_or(mode.as_str(), |d| d.info.name));
                            if ui.small_button("Tune").clicked() {
                                cx.tune(Some(*hz as f64), Some(0.0));
                                if let Some(d) = def {
                                    cx.set_mode(d.info.id);
                                }
                            }
                            if ui
                                .small_button("Store")
                                .on_hover_text("Keep this frequency and mode in the memories")
                                .clicked()
                            {
                                keep = Some((*hz, mode.clone()));
                            }
                            ui.end_row();
                        }
                    });
                if ui.small_button("Clear the list").clicked() {
                    self.list.clear();
                }
            });
        keep
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recent_keeps_frequencies_that_stay() {
        let mut r = Recent::default();
        let t = Instant::now();
        r.note(100e6, "fm", true, t);
        r.note(101e6, "fm", true, t + Duration::from_secs(1)); // passed through
        r.note(101e6, "fm", true, t + Duration::from_secs(5));
        r.note(101e6, "fm", true, t + Duration::from_secs(6));
        assert_eq!(r.list, [(101_000_000, "fm".to_owned())]);
        r.note(145e6, "nfm", true, t + Duration::from_secs(7));
        r.note(145e6, "nfm", true, t + Duration::from_secs(11));
        r.note(101e6, "fm", true, t + Duration::from_secs(12));
        r.note(101e6, "fm", true, t + Duration::from_secs(16));
        assert_eq!(r.list.len(), 2);
        assert_eq!(r.list[0].0, 101_000_000);
        r.note(101e6, "fm", false, t + Duration::from_secs(17));
        assert!(r.now.is_none());
    }
}
