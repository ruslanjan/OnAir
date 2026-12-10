// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Sources" menu of the map: one switch for each kind of source
//! (aircraft, ships, APRS, sondes ...), with the number of tracks.

use super::*;
use onair_geo::layers::Layer;

impl MapPanel {
    /// The tracks and other positions of each layer, in the order of
    /// [`Layer::ALL`].
    pub(super) fn layer_counts(&self) -> [usize; 8] {
        let sh = self.sh.borrow();
        let mut n = [0; 8];
        let modes = sh
            .tracks
            .tracks()
            .map(|t| t.mode.as_str())
            .chain(sh.tracks.loose.iter().map(|l| l.0.as_str()));
        for mode in modes {
            let layer = layer_of(mode);
            if let Some(i) = Layer::ALL.iter().position(|l| *l == layer) {
                n[i] += 1;
            }
        }
        n
    }

    pub(super) fn set_layer(&mut self, layer: Layer, on: bool) {
        self.s.hidden_layers.retain(|k| k != layer.key());
        if !on {
            self.s.hidden_layers.push(layer.key().to_owned());
        }
    }

    pub(super) fn sources_menu(&mut self, ui: &mut Ui) {
        let hidden = self.s.hidden_layers.len();
        let title = if hidden == 0 {
            "Sources".to_owned()
        } else {
            format!("Sources ({hidden} hidden)")
        };
        ui.menu_button(title, |ui| {
            let counts = self.layer_counts();
            for (layer, n) in Layer::ALL.into_iter().zip(counts) {
                let mut on = !self.s.hidden_layers.iter().any(|k| k == layer.key());
                if ui
                    .checkbox(&mut on, format!("{} ({n})", layer.name()))
                    .on_hover_text(layer.about())
                    .changed()
                {
                    self.set_layer(layer, on);
                }
            }
            ui.separator();
            if ui.button("Show all").clicked() {
                self.s.hidden_layers.clear();
            }
        })
        .response
        .on_hover_text("Which kinds of sources the map draws");
    }
}
