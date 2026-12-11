// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The command-line options that change the app at its start (for
//! screenshots), and the helpers that only the tests use.

use super::*;

impl RustyAirSdrApp {
    /// The options for screenshots: the tab, the radio and a sweep.
    pub(super) fn apply_options(&mut self, opts: &Options) {
        if let Some(t) = &opts.tab {
            let (w, sub) = t.split_once('/').unwrap_or((t.as_str(), ""));
            if let Some(w) = Workspace::ALL.into_iter().find(|x| x.name().eq_ignore_ascii_case(w)) {
                self.s.workspace = w;
            }
            // a tab of the phone layout: --tab phone/radio
            if w.eq_ignore_ascii_case("phone")
                && let Some(t) = crate::widgets::phone_bar::PhoneTab::ALL.into_iter().find(|x| x.name().eq_ignore_ascii_case(sub))
            {
                self.mobile.tab = t;
            }
            let pick = |tabs: &[pages::SubTab]| tabs.iter().find(|x| x.0.eq_ignore_ascii_case(sub)).map(|x| x.0.to_owned());
            if let Some(n) = pick(pages::SCAN_TABS) {
                self.s.scan_tab = n;
            } else if let Some(n) = pick(pages::HAM_TABS) {
                self.s.ham_tab = n;
            }
        }
        if opts.device.as_deref() == Some("rtlusb") {
            // the RTL-SDR on USB (screenshots of its Radio settings)
            self.s.source.kind = SourceType::RtlUsb;
        } else if let Some(d) = &opts.device {
            let (driver, args) = d.split_once(':').unwrap_or((d.as_str(), ""));
            self.s.source.kind = SourceType::Device;
            self.s.source.device_driver = driver.to_owned();
            self.s.source.device_args = args.to_owned();
        }
        // set once the spectrum has bins (an empty one holds the zoom at 1)
        self.zoom_option = opts.zoom;
        self.more.show = opts.show.clone();
        // a panel window for a screenshot: --show panel:store_frequencies
        if let Some(id) = opts.show.as_deref().and_then(|s| s.strip_prefix("panel:"))
            && self.panels.iter().any(|p| p.id() == id)
        {
            self.s.open_panels.insert(id.to_owned());
        }
        self.apply_show(opts.show.as_deref().unwrap_or(""));
        self.show_tab(opts.show.as_deref());
        if let Some(bands) = &opts.sweep
            && let Some(p) = self.panels.iter_mut().find(|p| p.id() == "scan_fastscan")
        {
            let text = serde_json::json!({ "profile": { "name": "Custom", "bands": bands, "min_dur_s": 0.0 }, "start_on_load": true });
            p.load(&text.to_string());
        }
    }
}

#[cfg(test)]
impl RustyAirSdrApp {
    pub(super) fn waterfall_width(&self) -> usize {
        self.waterfall.width()
    }

    pub(crate) fn test_add_panel(&mut self, p: Box<dyn PlatformPanel>, open: bool) {
        if open {
            self.s.open_panels.insert(p.id().to_owned());
        }
        self.panels.push(p);
    }

    /// Decodes as if the engine gave them this frame (no engine in tests).
    pub(crate) fn test_push_decodes(&mut self, d: Vec<Decode>) {
        self.frame_decodes = d;
    }

    pub(crate) fn test_panel_state(&self) -> (Hz, Option<String>) {
        (self.s.offset, self.panels.last().and_then(|p| p.save()))
    }
}
