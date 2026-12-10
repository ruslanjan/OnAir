// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pages of the TX, Ham and Scan workspace tabs, as in the C++ app: each
//! tab is a whole page under the tab buttons; Ham and Scan have a row of
//! sub-tabs. A page shows the platform panels of its package (they then
//! have no window). A sub-tab whose back end is not in the Rust port yet
//! says so in one line.

use super::OnAirApp;
use crate::settings::Workspace;
use egui::{RichText, Ui};

/// What a sub-tab shows.
#[derive(Clone, Copy)]
pub(super) enum Show {
    /// A panel (by id), and the part of it (see `Panel::section_ui`).
    Panel(&'static str, Option<&'static str>),
    /// Panels one under the other, each under a heading that opens.
    Stack(&'static [(&'static str, &'static str)]),
    /// Not in the Rust port yet: this text says what is missing.
    NotPorted(&'static str),
}

/// One sub-tab: its name, its hover text and what it shows.
pub(super) type SubTab = (&'static str, &'static str, Show);

/// The sub-tabs of the Scan tab (C++ `scan_view.cpp`).
pub(super) const SCAN_TABS: &[SubTab] = &[
    (
        "Sweep",
        "Sweep a frequency range: traces of the whole range and a list of the channels found",
        Show::Panel("scan_fastscan", None),
    ),
    (
        "Hunt",
        "Scan a channel list: stop on a signal, lockouts, hit log",
        Show::Panel("scan_scanner", None),
    ),
    (
        "Channels",
        "The listening set",
        Show::NotPorted(
            "Not ported yet: the listening set (the channels that the hunt opens, with mute, solo and record) is not in the Rust port. The channels that the sweep finds are in Sweep.",
        ),
    ),
    (
        "Radios",
        "The radio that scans, and what each radio family can do",
        Show::Panel("scan_radios", None),
    ),
    (
        "Lists",
        "The channel lists of the hunt",
        Show::Panel("scan_lists", None),
    ),
    (
        "Log",
        "Every hit of the sweep and the hunt",
        Show::Panel("scan_log", None),
    ),
    (
        "Learn",
        "Watchlists, automation rules and decode triggers",
        Show::Stack(&[
            ("Watchlists", "scan_watchlists"),
            ("Automation rules", "scan_rules"),
            ("Decode triggers", "scan_triggers"),
        ]),
    ),
];

/// The sub-tabs of the Ham tab (C++ `ham_ui.cpp`), then the ham panels
/// that the C++ app has in other places.
pub(super) const HAM_TABS: &[SubTab] = &[
    (
        "Operate",
        "Weak-signal operating (FT8, FT4 ...): the decodes, CQ, the auto-sequence, the TX slots",
        Show::Panel("ham_operate", None),
    ),
    ("Log", "The logbook", Show::Panel("ham_log", None)),
    (
        "Awards",
        "DXCC, WAS and the other awards of the logbook",
        Show::Panel("ham_log", Some("awards")),
    ),
    ("Map", "The map", Show::Panel("geo_map", None)),
    (
        "Spots",
        "The stations heard by your own decoders",
        Show::Panel("ham_heard", None),
    ),
    (
        "Cluster",
        "The DX cluster connection and its spots",
        Show::Panel("ham_spots", None),
    ),
    (
        "Contest",
        "Contest mode: exchange, dupes, serials, score, Cabrillo",
        Show::Panel("ham_contest", None),
    ),
    (
        "Activate",
        "POTA, SOTA and WWFF activations",
        Show::Panel("ham_activate", None),
    ),
    (
        "Guide",
        "A guide to the ham pages",
        Show::Panel("ham_guide", None),
    ),
    (
        "APRS",
        "APRS stations and messages",
        Show::Panel("ham_aprs", None),
    ),
    ("Keyer", "The CW keyer", Show::Panel("ham_keyer", None)),
    (
        "Antenna",
        "Antenna design",
        Show::Panel("ham_antenna", None),
    ),
    (
        "Repeaters",
        "Repeaters near you",
        Show::Panel("ham_repeaters", None),
    ),
    ("Winlink", "Winlink mail", Show::Panel("ham_winlink", None)),
    ("EchoLink", "EchoLink", Show::Panel("ham_echolink", None)),
];

/// The index of the sub-tab named `name` (the first when unknown).
pub(super) fn tab_index(tabs: &[SubTab], name: &str) -> usize {
    tabs.iter().position(|t| t.0 == name).unwrap_or(0)
}

impl OnAirApp {
    /// The page of the TX, Ham or Scan tab.
    pub(super) fn workspace_page(&mut self, ui: &mut Ui) {
        match self.s.workspace {
            Workspace::Rx => {}
            Workspace::Tx => {
                egui::ScrollArea::vertical()
                    .id_salt("tx-page")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.show(ui, Show::Panel("tx_transmit", None));
                    });
            }
            Workspace::Ham => {
                // the ham header (mode, band, station, Arm TX) above the sub-tabs, as in the C++ app
                self.show(ui, Show::Panel("ham_operate", Some("header")));
                ui.separator();
                let mut name = std::mem::take(&mut self.s.ham_tab);
                self.sub_tabs(ui, HAM_TABS, &mut name, "ham");
                self.s.ham_tab = name;
            }
            Workspace::Scan => {
                let mut name = std::mem::take(&mut self.s.scan_tab);
                self.sub_tabs(ui, SCAN_TABS, &mut name, "scan");
                self.s.scan_tab = name;
            }
        }
    }

    /// A row of sub-tabs and the page of the selected one.
    fn sub_tabs(&mut self, ui: &mut Ui, tabs: &[SubTab], name: &mut String, salt: &str) {
        let cur = tab_index(tabs, name);
        ui.horizontal_wrapped(|ui| {
            for (i, (n, tip, _)) in tabs.iter().enumerate() {
                if ui
                    .selectable_label(i == cur, *n)
                    .on_hover_text(*tip)
                    .clicked()
                {
                    *name = (*n).to_owned();
                }
            }
        });
        ui.separator();
        let cur = tab_index(tabs, name);
        if name.is_empty() {
            *name = tabs[cur].0.to_owned();
        }
        let show = tabs[cur].2;
        // the Sweep page lays out its own plot and table to the bottom
        if matches!(show, Show::Panel("scan_fastscan", _)) {
            self.show(ui, show);
            return;
        }
        egui::ScrollArea::vertical()
            .id_salt((salt, "page", cur))
            .auto_shrink([false, false])
            .show(ui, |ui| self.show(ui, show));
    }

    fn show(&mut self, ui: &mut Ui, show: Show) {
        match show {
            Show::Panel(id, section) => {
                if !self.panel_page(ui, id, section) {
                    ui.label(RichText::new(format!("The panel {id} is not in this build.")).weak());
                }
            }
            Show::Stack(list) => {
                for (title, id) in list {
                    egui::CollapsingHeader::new(*title)
                        .id_salt(("stack", *id))
                        .default_open(true)
                        .show(ui, |ui| {
                            self.show(ui, Show::Panel(id, None));
                        });
                }
            }
            Show::NotPorted(text) => {
                ui.add_space(8.0);
                ui.label(RichText::new(text).weak());
            }
        }
    }
}
