// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parts of the Hunt tab from C++ `app/scan/hunt_tab.cpp`: the setup
//! row (Ranges with "+ Range", "Look for", Width, the proof filter), the
//! Catch card (frequency, mode, proof, level, hang, Hold / Skip / Lock out
//! / Open in RX, keys H S L and Space), the Found list (All / Proven /
//! Unknown / Locked out, sort, star, right-click menu) and the numbers of
//! this hunt. The model is `rusty_air_sdr_scan::huntbook`.

use super::*;
use rusty_air_sdr_scan::huntbook::{self, Filter, FoundBook, LOOK_FOR, Sort, catch_card, count, last_text, look_for_label, parse_range, range_items, range_text, visible};
use rusty_air_sdr_scan::scanner::{Phase, ScanStatus};
use std::time::Instant;

/// The hunt settings of the Hunt tab (saved).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct HuntSaved {
    pub ranges: Vec<(f64, f64)>,
    /// A mode id of `LOOK_FOR` ("": any signal).
    pub look_for: String,
    /// Channel step of the ranges, kHz (0: Auto = 12.5 kHz).
    pub width_khz: f64,
    /// Hunt the list (CSV) too.
    pub with_list: bool,
    /// The proof filter: leave a hit with no proof after this time.
    pub proof_filter: bool,
    pub proof_wait_s: f64,
    pub filter: Filter,
    pub sort: Sort,
    pub book: FoundBook,
}

impl Default for HuntSaved {
    fn default() -> Self {
        HuntSaved {
            ranges: Vec::new(),
            look_for: String::new(),
            width_khz: 0.0,
            with_list: true,
            proof_filter: false,
            proof_wait_s: 2.0,
            filter: Filter::All,
            sort: Sort::LastHeard,
            book: FoundBook::default(),
        }
    }
}

/// What the Hunt tab keeps while the app runs.
#[derive(Default)]
pub(super) struct HuntRun {
    pub started: Option<Instant>,
    pub range_text: String,
    pub selected: Option<f64>,
    /// When the signal went (the hang runs from then).
    pub quiet_since: Option<f64>,
    pub t0: Option<Instant>,
    /// The hunt asked the recorder for an IQ recording ("Rec IQ").
    pub rec_iq: bool,
}

impl HuntRun {
    pub fn now(&mut self) -> f64 {
        self.t0.get_or_insert_with(Instant::now).elapsed().as_secs_f64()
    }
}

const WIDTHS: [f64; 4] = [0.0, 6.25, 12.5, 25.0];

impl HuntSaved {
    /// The list of a hunt: the ranges, then the list (when asked).
    pub fn list(&self, csv: &str) -> (ScanList, usize) {
        let step = if self.width_khz > 0.0 { self.width_khz * 1e3 } else { 12_500.0 };
        let (mut list, bad) = if self.with_list || self.ranges.is_empty() { ScanList::from_csv("Hunt", csv) } else { (ScanList::default(), 0) };
        let mut items = range_items(&self.ranges, &self.look_for, step);
        items.append(&mut list.items);
        list.items = items;
        (list, bad)
    }

    /// The scanner settings with "Look for" and the proof filter.
    pub fn settings(&self, base: &ScanSettings) -> ScanSettings {
        let mut s = base.clone();
        if self.look_for == huntbook::SWEEP_ONLY {
            s.max_hold_s = s.dwell_s.max(0.05);
            s.stop_on_hit = false;
        }
        s.proof_wait_s = if self.proof_filter && self.look_for != huntbook::SWEEP_ONLY { self.proof_wait_s.max(0.2) } else { 0.0 };
        s.checked()
    }
}

impl ScannerPanel {
    pub(super) fn setup_ui(&mut self, ui: &mut Ui, running: bool) {
        let h = &mut self.saved.hunt;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Ranges").weak());
            let mut del = None;
            for (i, (lo, hi)) in h.ranges.iter().enumerate() {
                ui.add_enabled_ui(!running, |ui| {
                    ui.label(range_text(*lo, *hi));
                    if ui.small_button("x").on_hover_text("Remove this range").clicked() {
                        del = Some(i);
                    }
                });
            }
            if let Some(i) = del {
                h.ranges.remove(i);
            }
            ui.add_enabled_ui(!running, |ui| {
                let r = ui.add(egui::TextEdit::singleline(&mut self.run.range_text).hint_text("118-137 (MHz)").desired_width(110.0));
                let ok = parse_range(&self.run.range_text);
                let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                if (ui.add_enabled(ok.is_some(), egui::Button::new("+ Range")).clicked() || enter)
                    && let Some(x) = ok
                {
                    h.ranges.push(x);
                    self.run.range_text.clear();
                }
                ui.label(RichText::new("Look for").weak());
                egui::ComboBox::from_id_salt("hunt-look-for").selected_text(look_for_label(&h.look_for)).width(170.0).show_ui(ui, |ui| {
                    for (id, label) in LOOK_FOR {
                        ui.selectable_value(&mut h.look_for, (*id).to_owned(), *label);
                    }
                });
                ui.label(RichText::new("Width").weak());
                let w = |k: f64| if k > 0.0 { format!("{k} kHz") } else { "Auto".into() };
                egui::ComboBox::from_id_salt("hunt-width").selected_text(w(h.width_khz)).width(90.0).show_ui(ui, |ui| {
                    for k in WIDTHS {
                        ui.selectable_value(&mut h.width_khz, k, w(k));
                    }
                });
                ui.checkbox(&mut h.with_list, "and the list");
                ui.checkbox(&mut h.proof_filter, "proven only").on_hover_text(
                    "The proof filter: leave a signal that gives no proof (no decode, no receiver lock) after the time here. Use it with a mode in Look for.",
                );
                if h.proof_filter {
                    ui.add(egui::DragValue::new(&mut h.proof_wait_s).range(0.2..=60.0).speed(0.1).suffix(" s"));
                }
            });
        });
    }

    /// Feed the Found list from the events of this frame.
    pub(super) fn book_event(&mut self, e: &ScanEvent, st: &ScanStatus, now: f64) {
        let b = &mut self.saved.hunt.book;
        match e {
            ScanEvent::Opened { freq_hz, snr_db } => {
                let r = b.seen(*freq_hz, "", "", now);
                if !r.proven {
                    r.proof = format!("SNR {snr_db:.1} dB, no proof yet");
                }
                if let Some(c) = st.channel.as_ref().filter(|c| (c.freq_hz - freq_hz).abs() < 1.0) {
                    r.tag = c.name.clone();
                }
                r.hits -= 1; // the hit is counted when it closes
            }
            ScanEvent::Hit(h) => {
                let proven = !h.proof.is_empty();
                b.seen(h.freq_hz, if proven { &h.mode } else { "" }, &h.proof, now);
            }
            ScanEvent::AutoLocked(f) => {
                if let Some(r) = b.find_mut(*f as f64) {
                    r.locked = true;
                }
            }
            ScanEvent::Pass(_) => {}
        }
    }

    /// The Catch card and the numbers of this hunt.
    pub(super) fn catch_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>, st: &ScanStatus) {
        let now = self.run.now();
        let open = st.phase == Phase::Open;
        let squelch = self.saved.settings.squelch_db;
        let quiet = open && st.snr_db < squelch - 3.0;
        match (quiet, self.run.quiet_since) {
            (true, None) => self.run.quiet_since = Some(now),
            (false, Some(_)) => self.run.quiet_since = None,
            _ => {}
        }
        let hang = self.saved.settings.hang_s;
        let card = catch_card(st.running, open, quiet, st.held, now, self.run.quiet_since.map_or(now, |q| q + hang), hang);
        let ch = st.channel.clone();
        ui.group(|ui| {
            ui.set_min_width(330.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Catch").strong());
                ui.label(RichText::new(card.word).weak());
            });
            match (&ch, card.show_signal) {
                (Some(c), true) => {
                    ui.label(RichText::new(format!("{:.5} MHz", c.freq_hz / 1e6)).monospace().size(22.0));
                    let row = self.saved.hunt.book.find(c.freq_hz);
                    let mode = row.filter(|r| r.proven).map_or(c.mode.clone(), |r| r.mode.clone());
                    ui.label(RichText::new(if mode.is_empty() { "not proven yet".to_owned() } else { mode }).color(Color32::from_rgb(90, 220, 110)));
                    if let Some(r) = row.filter(|r| !r.proof.is_empty()) {
                        ui.label(RichText::new(&r.proof).weak().monospace());
                    }
                    let frac = ((st.snr_db / 40.0) as f32).clamp(0.0, 1.0);
                    ui.add(egui::ProgressBar::new(frac).desired_height(6.0).text(format!("SNR {:.0} dB", st.snr_db)));
                    ui.label(RichText::new(format!("hang {:.1} s", card.hang_left_s)).weak());
                }
                _ => {
                    ui.label(RichText::new(if st.running { "Listening for a signal" } else { "Press Start to hunt" }).weak());
                }
            }
            ui.add_enabled_ui(card.show_signal, |ui| {
                ui.horizontal(|ui| {
                    if ui.selectable_label(st.held, "Hold").on_hover_text("Keep this channel (H)").clicked() {
                        self.send(if st.held { ScanCmd::Resume } else { ScanCmd::Hold });
                    }
                    if ui.button("Skip").on_hover_text("Go on now (S)").clicked() {
                        self.send(ScanCmd::Skip);
                    }
                    if ui.button("Lock out").on_hover_text("Never stop here again (L)").clicked() {
                        self.lock_current(st);
                    }
                    if ui.button("Open in RX").on_hover_text("Stop the hunt and listen here").clicked()
                        && let Some(c) = &ch
                    {
                        self.open_in_rx(cx, c.freq_hz, &c.mode);
                    }
                    self.rec_button(ui, cx);
                });
            });
        });
        let rows = self.saved.hunt.book.rows();
        let secs = self.run.started.filter(|_| st.running).map_or(0, |t| t.elapsed().as_secs());
        ui.group(|ui| {
            ui.label(RichText::new("This hunt").strong());
            egui::Grid::new("hunt-stats").num_columns(2).show(ui, |ui| {
                for (k, v) in [
                    ("Time", format!("{:02}:{:02}", secs / 60, secs % 60)),
                    ("Passes", st.passes.to_string()),
                    ("Hits", st.hits.to_string()),
                    ("Found", rows.len().to_string()),
                    ("Proven", count(rows, Filter::Proven).to_string()),
                    ("Locked out", st.locks.len().to_string()),
                ] {
                    ui.label(RichText::new(k).weak());
                    ui.label(v);
                    ui.end_row();
                }
            });
        });
        self.keys(ui, cx, st, card.show_signal);
    }

    fn lock_current(&mut self, st: &ScanStatus) {
        if let Some(c) = &st.channel {
            self.send(ScanCmd::Lock { freq_hz: c.key(), kind: LockKind::Perm, seconds: 0.0 });
            if let Some(r) = self.saved.hunt.book.find_mut(c.freq_hz) {
                r.locked = true;
            }
            self.send(ScanCmd::Skip);
        }
    }

    fn open_in_rx(&mut self, cx: &mut PanelCtx<'_>, hz: f64, mode: &str) {
        self.send(ScanCmd::Stop);
        if let Some(def) = rusty_air_sdr_modes::registry::lookup(mode)
            && def.info.id != cx.mode
        {
            cx.set_mode(def.info.id);
        }
        cx.tune(Some(hz), Some(0.0));
    }

    fn keys(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>, st: &ScanStatus, signal: bool) {
        if ui.ctx().egui_wants_keyboard_input() {
            return;
        }
        let k = |key| ui.input(|i| i.key_pressed(key));
        if k(egui::Key::Space) {
            if st.running {
                self.send(ScanCmd::Stop);
            } else {
                self.start();
            }
        }
        if !signal {
            return;
        }
        if k(egui::Key::H) {
            self.send(if st.held { ScanCmd::Resume } else { ScanCmd::Hold });
        }
        if k(egui::Key::S) {
            self.send(ScanCmd::Skip);
        }
        if k(egui::Key::L) {
            self.lock_current(st);
        }
        if k(egui::Key::Enter)
            && let Some(c) = &st.channel
        {
            self.open_in_rx(cx, c.freq_hz, &c.mode);
        }
    }

    /// The Found list.
    pub(super) fn found_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = self.run.now();
        let h = &mut self.saved.hunt;
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("Found {}", h.book.rows().len())).strong());
            for f in Filter::ALL {
                let n = count(h.book.rows(), f);
                if ui.selectable_label(h.filter == f, format!("{} {n}", f.name())).clicked() {
                    h.filter = f;
                }
            }
            egui::ComboBox::from_id_salt("hunt-sort").selected_text(h.sort.name()).width(110.0).show_ui(ui, |ui| {
                for s in Sort::ALL {
                    ui.selectable_value(&mut h.sort, s, s.name());
                }
            });
            if crate::widgets::act_small_button(ui, "Clear", !h.book.rows().is_empty(), crate::widgets::NOTHING_YET).clicked() {
                h.book.clear();
            }
        });
        let ix = visible(h.book.rows(), h.filter, h.sort);
        if ix.is_empty() {
            ui.label(RichText::new(if h.book.rows().is_empty() { "Nothing found yet" } else { "Nothing in this filter" }).weak());
            return;
        }
        let mut act: Option<(f64, &'static str, String)> = None;
        egui::ScrollArea::vertical().id_salt("hunt-found").max_height(260.0).show(ui, |ui| {
            egui::Grid::new("hunt-found-grid").striped(true).num_columns(7).spacing([12.0, 2.0]).show(ui, |ui| {
                for t in ["", "Frequency", "Mode", "Proof", "Hits", "Last", "Tags"] {
                    ui.label(RichText::new(t).strong());
                }
                ui.end_row();
                for i in ix {
                    let r = &h.book.rows()[i];
                    if ui.selectable_label(r.star, if r.star { "*" } else { "." }).on_hover_text("Priority").clicked() {
                        act = Some((r.freq_hz, "star", String::new()));
                    }
                    let f = format!("{:.4}", r.freq_hz / 1e6);
                    let resp = ui.selectable_label(self.run.selected == Some(r.freq_hz), &f);
                    if resp.clicked() {
                        self.run.selected = Some(r.freq_hz);
                    }
                    if resp.double_clicked() {
                        act = Some((r.freq_hz, "open", r.mode.clone()));
                    }
                    resp.context_menu(|ui| {
                        if ui.button("Open in RX").clicked() {
                            act = Some((r.freq_hz, "open", r.mode.clone()));
                        }
                        if ui.button(if r.locked { "Unlock" } else { "Lock out" }).clicked() {
                            act = Some((r.freq_hz, "lock", String::new()));
                        }
                        if ui.button("Priority").clicked() {
                            act = Some((r.freq_hz, "star", String::new()));
                        }
                        if ui.button("Copy frequency").clicked() {
                            ui.ctx().copy_text(f.clone());
                        }
                    });
                    if r.proven {
                        ui.colored_label(Color32::from_rgb(90, 220, 110), &r.mode);
                    } else {
                        ui.label(RichText::new("unknown").weak());
                    }
                    ui.label(RichText::new(&r.proof).weak().monospace());
                    ui.label(r.hits.to_string());
                    ui.label(RichText::new(last_text(now - r.last_s)).weak());
                    ui.label(RichText::new(&r.tag).weak());
                    ui.end_row();
                }
            });
        });
        if let Some((f, what, mode)) = act {
            match what {
                "star" => {
                    if let Some(r) = self.saved.hunt.book.find_mut(f) {
                        r.star = !r.star;
                    }
                }
                "lock" => {
                    let locked = self.saved.hunt.book.find(f).is_some_and(|r| r.locked);
                    let key = f.round() as i64;
                    self.send(if locked { ScanCmd::Unlock(key) } else { ScanCmd::Lock { freq_hz: key, kind: LockKind::Perm, seconds: 0.0 } });
                    if let Some(r) = self.saved.hunt.book.find_mut(f) {
                        r.locked = !locked;
                    }
                }
                _ => self.open_in_rx(cx, f, &mode),
            }
        }
    }
}
