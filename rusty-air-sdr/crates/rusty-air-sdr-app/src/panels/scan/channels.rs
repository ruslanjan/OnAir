// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_channels`: the Channels tab of the Scan page (C++
//! `app/scan/channels_tab.cpp`). The listening set
//! (`rusty_air_sdr_scan::channels::ChannelSet`) as a grid of cards: frequency,
//! mode, level, hang, last heard, M (mute), S (solo), Rec and Remove.
//!
//! Each channel is a receiver of the engine on the same capture
//! (`Command::SetListen`), so several channels inside the captured band
//! decode at the same time. A channel opens when the hunt parks on it,
//! when its receiver hears a voice call, or when its level is over its
//! squelch; it closes after its hang. The sound of the open channels that
//! pass the mix (solo wins over mute) is mixed in place of the RX sound.

use super::super::{Panel, PanelCtx, PanelGroup};
use super::channels_rec::{ChannelRecorder, scan_recordings_dir};
use super::shared::Sh;
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_engine::{Command, ListenSpec, MAX_LISTEN};
use rusty_air_sdr_scan::channels::{ChannelFilter, ChannelSet, DEFAULT_WIDTH_HZ, ListenChannel};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::time::Instant;

/// The part of the captured band that a channel must be in.
const USABLE: f64 = 0.9;

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    set: ChannelSet,
    filter: ChannelFilter,
    /// The hunt adds a channel for each hit that it parks on.
    from_hunt: bool,
}

pub(super) struct ChannelsPanel {
    sh: Sh,
    saved: Saved,
    t0: Instant,
    recorders: HashMap<u32, ChannelRecorder>,
    /// What the engine was told last (id, mode, freq, play, rec).
    sent: Vec<(u32, String, i64, bool, bool)>,
    msg: String,
}

impl ChannelsPanel {
    pub(super) fn new(sh: Sh) -> Self {
        let saved = Saved { set: ChannelSet::new(0.0), from_hunt: true, ..Saved::default() };
        ChannelsPanel { sh, saved, t0: Instant::now(), recorders: HashMap::new(), sent: Vec::new(), msg: String::new() }
    }

    fn now(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    /// Start and stop the recorders to agree with the Rec switches.
    fn sync_recorders(&mut self) {
        let want: Vec<(u32, f64, String)> =
            self.saved.set.channels().iter().filter(|c| c.recording).map(|c| (c.id, c.freq_hz, c.mode.clone())).collect();
        let gone: Vec<u32> = self.recorders.keys().copied().filter(|id| !want.iter().any(|w| w.0 == *id)).collect();
        for id in gone {
            if let Some(r) = self.recorders.remove(&id) {
                self.msg = format!("Saved {}", r.path.display());
                r.finish();
            }
        }
        for (id, f, mode) in want {
            if self.recorders.contains_key(&id) {
                continue;
            }
            match ChannelRecorder::start(&scan_recordings_dir(), f, &mode) {
                Ok(r) => {
                    self.recorders.insert(id, r);
                }
                Err(e) => {
                    self.msg = format!("Cannot record: {e}");
                    if let Some(c) = self.saved.set.find_mut(id) {
                        c.recording = false;
                    }
                }
            }
        }
    }

    /// The channels for the engine (only the ones in the band).
    fn specs(&self) -> Vec<ListenSpec> {
        let s = &self.saved.set;
        s.channels()
            .iter()
            .filter(|c| s.in_span(c.freq_hz, c.bandwidth_hz))
            .filter_map(|c| {
                let def = rusty_air_sdr_modes::registry::lookup(&c.mode)?;
                Some(ListenSpec {
                    id: c.id,
                    mode: def.info.id,
                    freq: c.freq_hz,
                    play: s.audible(c.id),
                    audio_out: self.recorders.get(&c.id).and_then(|r| r.sender()),
                })
            })
            .take(MAX_LISTEN)
            .collect()
    }

    /// Tell the engine when the channels changed.
    fn send_specs(&mut self, cx: &mut PanelCtx<'_>) {
        let specs = self.specs();
        let key: Vec<_> = specs.iter().map(|s| (s.id, s.mode.0.to_owned(), s.freq.round() as i64, s.play, s.audio_out.is_some())).collect();
        if key != self.sent && cx.send(Command::SetListen(specs)) {
            self.sent = key;
        }
    }

    fn card(&mut self, ui: &mut Ui, c: &ListenChannel, now: f64, width: f32) -> Option<u32> {
        let mut remove = None;
        let set = &mut self.saved.set;
        let st = self.sh.get_listen(c.id);
        ui.group(|ui| {
            ui.set_width(width);
            ui.set_opacity(if c.muted { 0.62 } else { 1.0 });
            ui.horizontal(|ui| {
                let f = RichText::new(format!("{:.5}", c.freq_hz / 1e6)).monospace().strong();
                ui.label(if c.open { f.color(Color32::from_rgb(90, 200, 250)) } else { f });
                ui.label(RichText::new(&c.mode).weak());
                if c.recording {
                    ui.colored_label(Color32::from_rgb(230, 80, 80), "rec");
                }
                let hang = ChannelSet::hang_left(c, now);
                if hang > 0.0 {
                    ui.label(RichText::new(format!("{hang:.1} s")).weak());
                }
            });
            let frac = ((c.level_db + 90.0) / 90.0).clamp(0.0, 1.0) as f32;
            ui.add(egui::ProgressBar::new(frac).desired_width(width - 8.0).desired_height(6.0));
            let state = match &st {
                Some(s) if !s.active => s.note.clone().unwrap_or_else(|| "not running".into()),
                Some(s) if s.voice => format!("{:.0} dB, voice", c.level_db),
                Some(s) => format!("{:.0} dB, {} decodes", c.level_db, s.decodes),
                None => "waiting for the engine".into(),
            };
            ui.label(RichText::new(state).weak());
            let heard = if c.last_voice_s < 0.0 { "Nothing heard yet".to_owned() } else { format!("Last heard {:.0} s", (now - c.last_voice_s).max(0.0)) };
            ui.label(RichText::new(heard).weak());
            ui.horizontal(|ui| {
                let Some(m) = set.find_mut(c.id) else { return };
                ui.toggle_value(&mut m.muted, "M").on_hover_text("Mute");
                ui.toggle_value(&mut m.solo, "S").on_hover_text("Solo: only the soloed channels play");
                ui.toggle_value(&mut m.recording, "Rec").on_hover_text("Record the sound of this channel (WAV, scan recordings folder)");
                ui.add(egui::DragValue::new(&mut m.squelch_db).range(-120.0..=0.0).speed(0.5).suffix(" dB")).on_hover_text("Squelch: the channel opens over this level");
                if ui.button("Remove").clicked() {
                    remove = Some(c.id);
                }
            });
        });
        remove
    }
}

impl Panel for ChannelsPanel {
    fn id(&self) -> &'static str {
        "scan_channels"
    }
    fn title(&self) -> &str {
        "Scan channels"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let now = self.now();
        let s = cx.snapshot;
        let set = &mut self.saved.set;
        set.set_span(s.center, s.sample_rate * USABLE);
        for l in &s.listen {
            set.report(l.id, f64::from(l.level_db), l.voice, now);
        }
        let hunt = self.sh.get().hunt_open.clone();
        if let Some((f, mode)) = hunt {
            let mode = if mode.is_empty() { cx.mode.0.to_owned() } else { mode };
            set.prove(f, &mode, now, self.saved.from_hunt, MAX_LISTEN);
        }
        set.tick(now);
        self.sh.get().listen = s.listen.clone();
        self.sync_recorders();
        self.send_specs(cx);
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = self.now();
        let tuned = cx.center + cx.offset;
        ui.horizontal(|ui| {
            if ui.button("+ Channel").on_hover_text("Add a channel on the frequency of the RX tab").clicked() {
                let mode = cx.mode.0.to_owned();
                if self.saved.set.add(tuned, &mode, DEFAULT_WIDTH_HZ, MAX_LISTEN).is_none() {
                    self.msg = format!("{:.5} MHz is not in the captured band, or the set is full ({MAX_LISTEN}).", tuned / 1e6);
                }
            }
            egui::ComboBox::from_id_salt("scan-ch-filter").selected_text(self.saved.filter.name()).width(110.0).show_ui(ui, |ui| {
                for f in ChannelFilter::ALL {
                    ui.selectable_value(&mut self.saved.filter, f, f.name());
                }
            });
            ui.label(RichText::new(format!("{} / {}", self.saved.set.open_count(), self.saved.set.channels().len())).weak())
                .on_hover_text("Open / all. Channels open when the hunt or their receiver hears a signal and close after the hang. Solo plays only the soloed channels.");
            if crate::widgets::act_button(ui, "Mute all", self.saved.set.channels().iter().any(|c| !c.muted), "No channel to mute").clicked() {
                self.saved.set.mute_all(true);
            }
            if crate::widgets::act_button(ui, "Unmute all", self.saved.set.channels().iter().any(|c| c.muted), "No channel is muted").clicked() {
                self.saved.set.mute_all(false);
            }
            ui.checkbox(&mut self.saved.from_hunt, "add the catches of the hunt");
        });
        if !self.msg.is_empty() {
            ui.colored_label(Color32::from_rgb(230, 170, 60), &self.msg);
        }
        for (id, r) in &self.recorders {
            let e = r.error();
            if !e.is_empty() {
                ui.colored_label(ui.visuals().error_fg_color, format!("Channel {id}: {e}"));
            }
        }
        ui.separator();
        if self.saved.set.channels().is_empty() {
            ui.label(RichText::new("No channels. Catches of the hunt and channels added with + Channel appear here.").weak());
            return;
        }
        let col_w = 280.0;
        let cols = (((ui.available_width() + 6.0) / (col_w + 6.0)) as usize).max(1);
        let list: Vec<ListenChannel> = self.saved.set.channels().iter().filter(|c| self.saved.filter.passes(c)).cloned().collect();
        let mut remove = Vec::new();
        for row in list.chunks(cols) {
            ui.horizontal_top(|ui| {
                for c in row {
                    if let Some(id) = self.card(ui, c, now, col_w) {
                        remove.push(id);
                    }
                }
            });
        }
        for id in remove {
            self.saved.set.remove(id);
        }
    }
    fn recording(&self) -> bool {
        !self.recorders.is_empty()
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(mut s) = serde_json::from_str::<Saved>(saved) {
            // a recording does not go on over a restart
            for c in s.set.channels().iter().map(|c| c.id).collect::<Vec<_>>() {
                if let Some(c) = s.set.find_mut(c) {
                    c.recording = false;
                }
            }
            self.saved = s;
        }
    }
}

#[cfg(test)]
#[path = "channels_tests.rs"]
mod tests;
