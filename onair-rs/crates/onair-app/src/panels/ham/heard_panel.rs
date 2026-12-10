// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_heard`: the Spots page. The stations heard in the last hour by the
//! own WSJT decoders (FT8, FT4, WSPR ...), one row per call and band
//! (`hamSpotsTab` of the C++ app). Nothing comes from the network; the DX
//! cluster is the Cluster page.

use super::hub::Hub;
use super::*;
use onair_core::Decode;
use onair_ham::heard::{HeardDecode, HeardList};
use onair_ham::qso::SlotMode;

/// Rows older than this go, s.
const MAX_AGE: f64 = 3600.0;

pub(super) struct HeardPanel {
    hub: Hub,
    list: HeardList,
    cq_only: bool,
    band: String,
    last_expire: f64,
}

impl HeardPanel {
    pub(super) fn new(hub: Hub) -> Self {
        HeardPanel {
            hub,
            list: HeardList::default(),
            cq_only: false,
            band: String::new(),
            last_expire: 0.0,
        }
    }

    pub(super) fn take(&mut self, decodes: &[Decode], dial_hz: f64) {
        for d in decodes {
            let Some(m) = SlotMode::from_mode_id(d.mode.0) else {
                continue;
            };
            let Some(r) = super::operate::row_of(d, m) else {
                continue;
            };
            let rf: f64 = d
                .fields
                .iter()
                .find(|f| f.0 == "rf_hz")
                .and_then(|f| f.1.parse().ok())
                .unwrap_or(dial_hz + r.hz);
            let dial = rf - r.hz;
            self.list.heard(&HeardDecode {
                call: &r.call,
                grid: &r.grid,
                band: onair_ham::band::band_name_for(dial),
                mode: m.name(),
                utc: r.slot,
                dial_hz: dial,
                hz: r.hz,
                snr: r.snr,
                cq: r.cq,
                msg: &r.msg,
            });
        }
    }

    pub(super) fn rows(&self) -> &[onair_ham::heard::Heard] {
        self.list.rows()
    }
}

impl Panel for HeardPanel {
    fn id(&self) -> &'static str {
        "ham_heard"
    }
    fn title(&self) -> &str {
        "Stations heard"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        self.take(cx.new_decodes, cx.center + cx.offset);
        let now = now_utc();
        if now - self.last_expire > 30.0 {
            self.last_expire = now;
            self.list.expire(now, MAX_AGE);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "{} stations heard by your own decoders in the last hour",
                self.list.rows().len()
            ));
            ui.checkbox(&mut self.cq_only, "CQ only");
            ui.label("Band");
            ui.add(
                egui::TextEdit::singleline(&mut self.band)
                    .hint_text("all")
                    .desired_width(50.0),
            );
            if ui.button("Clear").clicked() {
                self.list.clear();
            }
        });
        let mut pick = None;
        let mut tune = None;
        egui::ScrollArea::vertical()
            .id_salt("ham_heard")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Grid::new("ham_heard_grid")
                    .striped(true)
                    .num_columns(10)
                    .show(ui, |ui| {
                        for h in [
                            "UTC",
                            "Call",
                            "Grid",
                            "Band",
                            "Mode",
                            "dB",
                            "Best",
                            "Count",
                            "Last message",
                            "",
                        ] {
                            ui.label(RichText::new(h).strong());
                        }
                        ui.end_row();
                        for r in self.list.rows() {
                            if (self.cq_only && !r.cq)
                                || (!self.band.trim().is_empty()
                                    && !r.band.eq_ignore_ascii_case(self.band.trim()))
                            {
                                continue;
                            }
                            ui.label(super::operate::hhmm_of(r.last_utc));
                            ui.label(RichText::new(&r.call).strong());
                            ui.label(&r.grid);
                            ui.label(&r.band);
                            ui.label(&r.mode);
                            ui.label(format!("{:+}", r.snr));
                            ui.label(format!("{:+}", r.best_snr));
                            ui.label(r.count.to_string());
                            let t = RichText::new(&r.last_msg).monospace();
                            ui.label(if r.cq {
                                t.color(Color32::from_rgb(100, 230, 100))
                            } else {
                                t
                            });
                            ui.horizontal(|ui| {
                                if ui
                                    .small_button("Pick")
                                    .on_hover_text(
                                        "Put the station in the QSO box of the Operate page",
                                    )
                                    .clicked()
                                {
                                    pick = Some((r.call.clone(), r.grid.clone()));
                                }
                                if ui
                                    .small_button("Tune")
                                    .on_hover_text("Tune the dial to where it was heard")
                                    .clicked()
                                {
                                    tune = Some(r.dial_hz);
                                }
                            });
                            ui.end_row();
                        }
                    });
            });
        if let Some(p) = pick {
            let mut h = self.hub.borrow_mut();
            h.toast = Some((
                format!("{} picked: it is in the QSO box of Operate", p.0),
                now_utc(),
            ));
            h.picked = Some(p);
        }
        if let Some(d) = tune.filter(|d| *d > 0.0) {
            cx.tune(Some(d - cx.offset), None);
        }
    }
}
