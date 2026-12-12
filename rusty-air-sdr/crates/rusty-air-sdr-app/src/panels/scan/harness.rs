// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Headless drawing of one Scan panel for the tests: the panel gets a
//! snapshot and a source of the test's choice, `tick` and `ui` run each
//! frame, and the test reads the labels (egui_kittest) and the requests.

use super::super::{Panel, PanelCtx, Requests};
use egui_kittest::Harness;
use rusty_air_sdr_core::{ModeId, SourceKind, Station};
use rusty_air_sdr_engine::Snapshot;

pub(super) struct Rig {
    pub panel: Box<dyn Panel>,
    pub snap: Snapshot,
    pub source: Option<SourceKind>,
    /// The requests of the last frame.
    pub req: Requests,
    /// All engine commands that the panel asked for, oldest first.
    pub commands: Vec<rusty_air_sdr_engine::Command>,
    /// All centre frequencies that the panel tuned to.
    pub tunes: Vec<f64>,
}

impl Rig {
    pub fn new(panel: Box<dyn Panel>) -> Rig {
        let snap = Snapshot { running: true, center: 446.1e6, sample_rate: 2.4e6, ..Snapshot::default() };
        Rig { panel, snap, source: Some(SourceKind::RtlUsb { index: 0 }), req: Requests::default(), commands: Vec::new(), tunes: Vec::new() }
    }

    fn frame(&mut self, ui: &mut egui::Ui) {
        let st = Station::default();
        let mut req = Requests::default();
        {
            let mut cx = PanelCtx {
                snapshot: &self.snap,
                new_decodes: &[],
                new_text: &[],
                mode: ModeId("nfm"),
                center: self.snap.center,
                offset: 0.0,
                station: &st,
                identify: None,
                identify_all: false,
                whole_span: false,
                follow_calls: false,
                muted: false,
                source: self.source.as_ref(),
                new_memories: &[],
                requests: &mut req,
            };
            self.panel.tick(&mut cx);
            egui::ScrollArea::vertical().show(ui, |ui| self.panel.ui(ui, &mut cx));
        }
        self.commands.extend(req.commands.iter().cloned());
        self.tunes.extend(req.center);
        self.req = req;
    }
}

/// A harness that draws the panel of `rig` (1400 x 900).
pub(super) fn harness(rig: Rig) -> Harness<'static, Rig> {
    Harness::builder()
        .with_size(egui::vec2(1400.0, 900.0))
        .with_max_steps(60)
        .with_accessibility_check(false)
        .build_ui_state(|ui, rig: &mut Rig| rig.frame(ui), rig)
}
