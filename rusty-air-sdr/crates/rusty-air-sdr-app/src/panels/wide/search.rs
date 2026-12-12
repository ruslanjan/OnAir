// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "Wide search" panel of the platform package `wide` : whole-span decoding and call follow.
//!
//! * The panel's own switch: find the carriers of the span, identify each
//!   one and give it a receiver of its mode.
//! * "Whole span" (the button above the spectrum, `PanelCtx::whole_span`):
//!   every carrier of the span gets a receiver of the mode of the main
//!   receiver, without identification (the C++ `wideDecode`).
//! * "Follow calls" (`PanelCtx::follow_calls`, the C++ `wideFollow`): the
//!   main receiver goes to the carrier whose receiver decodes a voice call
//!   (`rusty_air_sdr_wide::follow`). A trunked system such as DMR Capacity Plus puts
//!   each call on another carrier. A control channel that grants the calls
//!   (DMR Tier III) keeps the main receiver: the Trunking follower goes to
//!   each call from its grant (`toolbox::trunking`), so this follower waits.

use super::*;
use rusty_air_sdr_wide::follow::{Carrier, Follower};
use std::time::Instant;

#[cfg(test)]
#[path = "search_tests.rs"]
mod tests;

/// Whole span works for a mode with a narrow channel: the bank gives each
/// carrier a receiver, and a wide mode fills the span with one channel.
pub fn mode_supports_whole_span(mode: ModeId) -> bool {
    registry::lookup(mode.0).is_some_and(|d| d.info.sample_rate <= 100_000.0)
}

#[derive(serde::Serialize, serde::Deserialize, Default)]
#[serde(default)]
struct SearchSaved {
    on: bool,
    cfg: AutoConfig,
}

pub(super) struct Search {
    wide: Rc<Wide>,
    /// The panel's own switch (search with identification).
    on: bool,
    cfg: AutoConfig,
    /// What the worker has now (None: the search is off).
    applied: Option<AutoConfig>,
    /// The mode forced on every carrier (Whole span, Follow calls).
    force: String,
    follower: Follower,
    started: Instant,
    /// The last tune of the follower, for the panel.
    followed: String,
    /// When a receiver last heard a control channel that grants calls, on the clock of `started`.
    grants_at: Option<f64>,
    /// The settings differ from what the worker has.
    changed: bool,
    known_mode: ModeId,
    known_mhz: f64,
    search: String,
    fallback_search: String,
    /// Per entry: the mode picked to give it by hand.
    pick: HashMap<u32, ModeId>,
}

impl Search {
    pub(super) fn new(wide: Rc<Wide>) -> Search {
        Search {
            wide,
            on: false,
            cfg: AutoConfig::default(),
            applied: None,
            force: String::new(),
            follower: Follower::default(),
            started: Instant::now(),
            followed: String::new(),
            grants_at: None,
            changed: false,
            known_mode: ModeId("pocsag"),
            known_mhz: 0.0,
            search: String::new(),
            fallback_search: String::new(),
            pick: HashMap::new(),
        }
    }

    /// The settings the worker must have: the panel's, with the forced mode.
    fn wanted(&self) -> Option<AutoConfig> {
        (self.on || !self.force.is_empty()).then(|| AutoConfig {
            force: self.force.clone(),
            ..self.cfg.clone()
        })
    }

    fn apply(&mut self) {
        self.applied = self.wanted();
        self.wide.set_auto(self.applied.clone());
        self.changed = false;
    }

    /// Whole span and Follow calls, each frame.
    fn sync(&mut self, cx: &mut PanelCtx<'_>) {
        if let Some(on) = cx.identify_all {
            self.on = on;
        }
        cx.requests.search_on = Some(self.on);
        let forced = (cx.whole_span || cx.follow_calls) && mode_supports_whole_span(cx.mode);
        self.force = if forced {
            cx.mode.0.to_owned()
        } else {
            String::new()
        };
        // the settings under "Settings" wait for the Apply button
        let mut want = self.wanted();
        if let (Some(w), Some(a)) = (&mut want, &self.applied)
            && self.changed
        {
            *w = AutoConfig {
                force: w.force.clone(),
                ..a.clone()
            };
        }
        if want != self.applied {
            self.applied = want;
            self.wide.set_auto(self.applied.clone());
        }
        if !(cx.follow_calls && forced && cx.snapshot.running) {
            self.follower.reset();
            return;
        }
        let st = self.wide.status();
        let carriers: Vec<Carrier> = st
            .bank
            .channels
            .iter()
            .filter(|c| c.spec.mode == cx.mode)
            .map(|c| Carrier {
                hz: c.spec.freq_hz,
                voice: c.voice,
                level_db: c.level_db,
            })
            .collect();
        let now = self.started.elapsed().as_secs_f64();
        // a control channel that grants the calls (a DMR Tier III aloha or grant, of any receiver): the Trunking
        // follower keeps the main receiver on it and goes to each call
        let grant = |d: &&rusty_air_sdr_core::Decode| {
            let f = |k: &str| d.fields.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str());
            f("type") == Some("grant") || (d.mode.0 == "dmr" && f("fid") == Some("0") && f("opcode") == Some("0x19"))
        };
        if cx.new_decodes.iter().any(|d| grant(&d)) {
            self.grants_at = Some(now);
        }
        if self.on_control_channel(now) || cx.snapshot.second.active {
            self.follower.reset();
            return;
        }
        if let Some(hz) = self.follower.pick(now, cx.center + cx.offset, &carriers) {
            cx.tune(None, Some(hz - cx.center));
            self.followed = format!("Followed a call to {} MHz", mhz(hz));
        }
    }
}

impl Search {
    /// A control channel that grants the calls was heard lately: the Trunking follower takes them.
    fn on_control_channel(&self, now: f64) -> bool {
        self.grants_at.is_some_and(|t| now - t < CONTROL_HOLD_S)
    }
}

/// After the last control channel decode, this follower leaves the main receiver alone this long, s.
const CONTROL_HOLD_S: f64 = 30.0;

impl Panel for Search {
    fn id(&self) -> &'static str {
        "wide_search"
    }
    fn title(&self) -> &str {
        "Wide search"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        self.sync(cx);
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let st = self.wide.status();
        if !self.force.is_empty() {
            ui.label(format!(
                "Whole span is on: each carrier gets a {} receiver.{}",
                registry::name(cx.mode),
                if cx.follow_calls {
                    " Follow calls is on."
                } else {
                    ""
                }
            ));
            if cx.follow_calls && self.on_control_channel(self.started.elapsed().as_secs_f64()) {
                ui.weak("A control channel grants the calls here: the receiver stays on it and each call is followed from its grant (Scan > Trunking follower).");
            } else if cx.follow_calls && !self.followed.is_empty() {
                ui.weak(&self.followed);
            }
        }
        ui.horizontal_wrapped(|ui| {
            if ui
                .checkbox(
                    &mut self.on,
                    "Find, identify and decode the carriers of the span",
                )
                .changed()
            {
                self.apply();
            }
            if st.auto_on {
                ui.label(format!(
                    "{} carriers, floor {:.0} dBFS",
                    st.auto.len(),
                    st.noise_db
                ));
            }
        });
        ui.collapsing("Settings", |ui| {
            let mut ch = false;
            ui.horizontal_wrapped(|ui| {
                ui.label("Raster");
                egui::ComboBox::from_id_salt("wide-search-step")
                    .selected_text(format!("{} kHz", self.cfg.step_hz / 1e3))
                    .show_ui(ui, |ui| {
                        for s in [6_250.0, 12_500.0, 25_000.0, 100_000.0, 200_000.0] {
                            ch |= ui
                                .selectable_value(
                                    &mut self.cfg.step_hz,
                                    s,
                                    format!("{} kHz", s / 1e3),
                                )
                                .changed();
                        }
                    });
                ui.label("threshold");
                ch |= ui
                    .add(
                        egui::DragValue::new(&mut self.cfg.on_db)
                            .range(3.0..=40.0)
                            .suffix(" dB"),
                    )
                    .changed();
                ui.label("at most");
                ch |= ui
                    .add(egui::DragValue::new(&mut self.cfg.max_carriers).range(1..=64))
                    .changed();
                ui.label("carriers, hold");
                ch |= ui
                    .add(
                        egui::DragValue::new(&mut self.cfg.hold_sec)
                            .range(0.0..=600.0)
                            .suffix(" s"),
                    )
                    .changed();
            });
            ui.horizontal_wrapped(|ui| {
                ch |= ui
                    .checkbox(
                        &mut self.cfg.analogue,
                        "AM / NFM receivers for analogue carriers",
                    )
                    .changed();
                ch |= ui
                    .checkbox(&mut self.cfg.airband, "Air band (118 to 137 MHz) is AM")
                    .changed();
            });
            ui.horizontal_wrapped(|ui| {
                let mut fb = registry::lookup(&self.cfg.fallback)
                    .map(|d| d.info.id)
                    .unwrap_or(ModeId(""));
                let mut use_fb = !self.cfg.fallback.is_empty();
                ch |= ui
                    .checkbox(&mut use_fb, "Unidentified carriers get")
                    .changed();
                if use_fb {
                    if fb.0.is_empty() {
                        fb = ModeId("nfm");
                    }
                    mode_picker(
                        ui,
                        "wide-search-fallback",
                        &mut fb,
                        &mut self.fallback_search,
                    );
                    if self.cfg.fallback != fb.0 {
                        self.cfg.fallback = fb.0.to_owned();
                        ch = true;
                    }
                } else if !self.cfg.fallback.is_empty() {
                    self.cfg.fallback.clear();
                    ch = true;
                }
            });
            ui.label("Known channels (a carrier within 7 kHz gets this mode):");
            let mut del = None;
            for (i, (hz, m)) in self.cfg.known.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{} MHz  {}", mhz(*hz), m));
                    if ui.small_button("x").clicked() {
                        del = Some(i);
                    }
                });
            }
            if let Some(i) = del {
                self.cfg.known.remove(i);
                ch = true;
            }
            ui.horizontal_wrapped(|ui| {
                mode_picker(
                    ui,
                    "wide-search-known",
                    &mut self.known_mode,
                    &mut self.search,
                );
                ui.label("at");
                ui.add(
                    egui::DragValue::new(&mut self.known_mhz)
                        .range(0.0..=100_000.0)
                        .speed(0.001)
                        .max_decimals(6)
                        .suffix(" MHz"),
                );
                if ui.button("Here").clicked() {
                    self.known_mhz = (cx.center + cx.offset) / 1e6;
                    self.known_mode = cx.mode;
                }
                if ui.add_enabled(self.known_mhz > 0.0, egui::Button::new("Add")).on_disabled_hover_text("Type a frequency or press Here first").clicked() {
                    self.cfg
                        .known
                        .push((self.known_mhz * 1e6, self.known_mode.0.to_owned()));
                    ch = true;
                }
            });
            self.changed |= ch;
            if self.changed && ui.button("Apply (the search starts again)").clicked() {
                self.apply();
            }
        });
        ui.separator();
        if !st.auto_on {
            ui.label("The search is off.");
            return;
        }
        if st.auto.is_empty() {
            ui.label("No carrier found yet.");
            return;
        }
        egui::ScrollArea::vertical().show(ui, |ui| {
            egui::Grid::new("wide-search-grid")
                .striped(true)
                .num_columns(7)
                .show(ui, |ui| {
                    for h in ["MHz", "width", "SNR", "state", "mode", "identity", ""] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for e in &st.auto {
                        let mhz_text = mhz(e.abs_hz);
                        if e.active {
                            ui.strong(mhz_text);
                        } else {
                            ui.label(mhz_text);
                        }
                        ui.label(format!("{:.1} kHz", e.width_hz / 1e3));
                        ui.label(format!("{:.0} dB", e.snr_db));
                        ui.label(e.state.text());
                        ui.label(e.mode.map(registry::name).unwrap_or("-"));
                        ui.label(&e.identity);
                        ui.horizontal(|ui| {
                            if e.state == AutoState::Off {
                                if ui.small_button("On").clicked() {
                                    self.wide.auto_enable(e.id, true);
                                }
                            } else if ui.small_button("Off").clicked() {
                                self.wide.auto_enable(e.id, false);
                            }
                            if ui
                                .small_button("Tune")
                                .on_hover_text("The main receiver to this carrier")
                                .clicked()
                            {
                                cx.tune(None, Some(e.abs_hz - cx.center));
                            }
                            let m = self
                                .pick
                                .entry(e.id)
                                .or_insert(e.mode.unwrap_or(ModeId("nfm")));
                            let mut s = String::new();
                            mode_picker(ui, &format!("wide-search-pick-{}", e.id), m, &mut s);
                            if ui
                                .small_button("Set")
                                .on_hover_text("Give it this mode")
                                .clicked()
                            {
                                self.wide.auto_mode(e.id, Some(*m));
                            }
                        });
                        ui.end_row();
                    }
                });
        });
        if self.pick.len() > st.auto.len() * 2 + 16 {
            self.pick.retain(|k, _| st.auto.iter().any(|e| e.id == *k));
        }
    }

    fn save(&self) -> Option<String> {
        serde_json::to_string(&SearchSaved {
            on: false,
            cfg: self.cfg.clone(),
        })
        .ok()
    }

    fn load(&mut self, saved: &str) {
        if let Ok(v) = serde_json::from_str::<SearchSaved>(saved) {
            // the search is not started again at launch: it decodes every
            // carrier of the span in the background, which the user forgets
            // (it came on with "Identify all signals" of the spectrum menu)
            self.on = false;
            self.cfg = AutoConfig {
                force: String::new(),
                ..v.cfg
            };
            self.apply();
        }
    }
}
