// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_radios`: the Radios tab of the Scan page. A card for the radio
//! that the receiver uses (its family, span, usable width per step and the
//! sweep speed that the retune time allows), and a table of every radio
//! family the sweep knows. The roles of more than one radio (Scan /
//! Listen / Decode) are not ported.

use super::super::{Panel, PanelCtx, PanelGroup};
use super::shared::Sh;
use egui::{Color32, RichText, Ui};
use onair_core::SourceKind;
use onair_scan::fastscan::{
    RadioProfile, ceiling_mhz_per_s, radio_for_source, radio_profiles, whole_span,
};

pub(super) struct RadiosPanel {
    sh: Sh,
}

impl RadiosPanel {
    pub(super) fn new(sh: Sh) -> Self {
        RadiosPanel { sh }
    }
}

/// The source as the user sees it.
fn source_text(k: &SourceKind) -> String {
    match k {
        SourceKind::TestSignal(m) => format!("Test signal ({})", m.as_str()),
        SourceKind::File { path, .. } => format!("IQ file {path}"),
        SourceKind::RtlTcp { host, port } => format!("rtl_tcp {host}:{port}"),
        SourceKind::RtlUsb { index } => format!("RTL-SDR on USB #{index}"),
        SourceKind::Device { driver, args } if args.is_empty() => driver.clone(),
        SourceKind::Device { driver, args } => format!("{driver} ({args})"),
    }
}

/// The numbers of a radio family: span, usable width per step, sweep speed.
pub(super) fn figures(r: &RadioProfile) -> (String, String, String) {
    let span = whole_span(r);
    (
        format!(
            "{} - {} MHz",
            trim(span.lo_hz / 1e6),
            trim(span.hi_hz / 1e6)
        ),
        format!("{:.1} MHz", r.rate_hz * r.usable_frac / 1e6),
        format!("{:.1} MHz/s", ceiling_mhz_per_s(r, r.min_dwell_s)),
    )
}

fn trim(v: f64) -> String {
    let t = format!("{v:.1}");
    t.trim_end_matches('0').trim_end_matches('.').to_owned()
}

impl Panel for RadiosPanel {
    fn id(&self) -> &'static str {
        "scan_radios"
    }
    fn title(&self) -> &str {
        "Scan radios"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let (sweeping, used) = {
            let sh = self.sh.get();
            (sh.sweeping, sh.sweep_radio.clone())
        };
        ui.group(|ui| {
            ui.set_min_width(360.0);
            match cx.source {
                None => {
                    ui.label(
                        RichText::new("No radio yet: start the receiver on the RX tab.").weak(),
                    );
                }
                Some(k) => {
                    let r = radio_for_source(k);
                    ui.label(RichText::new(source_text(k)).strong());
                    ui.label(RichText::new(&r.name).weak());
                    if cx.snapshot.running {
                        ui.colored_label(Color32::from_rgb(90, 220, 110), "connected");
                    } else {
                        ui.label(RichText::new("stopped").weak());
                    }
                    ui.label(if sweeping { "Sweeping" } else { "Idle" });
                    let (span, usable, speed) = figures(&r);
                    egui::Grid::new("radio-card").num_columns(2).show(ui, |ui| {
                        for (k, v) in [("Span", span), ("Usable", usable), ("Sweep", speed)] {
                            ui.label(RichText::new(k).weak());
                            ui.label(v);
                            ui.end_row();
                        }
                    });
                    if !used.is_empty() && used != r.name {
                        ui.label(RichText::new(format!("The last sweep used {used}.")).weak());
                    }
                }
            }
        });
        ui.label(
            RichText::new("Not ported yet: more than one radio at a time with roles (Scan, Listen, Decode), Auto roles and Find radios. The receiver uses one radio.")
                .weak(),
        );
        ui.add_space(8.0);
        ui.label(RichText::new("Radio families that the sweep knows").strong());
        egui::Grid::new("radio-families")
            .striped(true)
            .num_columns(6)
            .spacing([16.0, 3.0])
            .show(ui, |ui| {
                for h in [
                    "Radio",
                    "Span",
                    "Usable per step",
                    "Settle",
                    "Sweep (ceiling)",
                    "Firmware sweep",
                ] {
                    ui.label(RichText::new(h).strong());
                }
                ui.end_row();
                for r in radio_profiles() {
                    let (span, usable, speed) = figures(&r);
                    ui.label(&r.name);
                    ui.label(span);
                    ui.label(usable);
                    ui.label(format!("{:.1} ms", r.settle_s * 1e3));
                    ui.label(speed);
                    ui.label(if r.native_sweep {
                        "yes (not ported)"
                    } else {
                        "-"
                    });
                    ui.end_row();
                }
            });
    }
}
