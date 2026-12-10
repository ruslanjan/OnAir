// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `tx` (onair-tx); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this folder.
//!
//! "Transmit" (the TX tab, port of `app/panels/tx_panel.cpp` and its parts):
//! the mode list with the message form of each mode that can encode one, the
//! Radio ID, voice with push to talk from the microphone, DTMF, a carrier;
//! where to send it (a radio that can transmit, the dummy load by default, an
//! IQ file, the network, a sound card) and the output level; the preview
//! (spectrum, waterfall, constellation, peak, RMS, occupied bandwidth); the
//! TX log; presets; the safety settings; a stop that always works.
//!
//! "TX studio" (port of `app/panels/tx_studio.cpp`): see [`studio`].

use super::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use onair_core::ModeId;
use onair_tx::dtmf::{DtmfQueue, DtmfTiming};
use onair_tx::measure;
use onair_tx::mic::{LiveAudio, MicInput};
use onair_tx::radio::RadioList;
use onair_tx::safety::{self, AuditLog, LicenceClass, Target, TxPlan};
use onair_tx::sink::{FileFormat, SoundMode};
use onair_tx::voice::Modulation;
use onair_tx::{SessionConfig, TxSession};
use state::{AudioIn, LogEntry, Saved, What};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};

mod build;
mod mic;
#[cfg(test)]
mod mic_tests;
mod msgform;
mod presets;
mod preview;
mod ptt;
#[cfg(test)]
mod ptt_tests;
mod safety_ui;
mod state;
mod status;
pub(crate) mod studio;
mod target;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod ui_tests;
mod what;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(TxPanel::default()),
        Box::new(studio::StudioPanel::default()),
    ]
}

/// A WAV file read on its own thread: the path and the audio at the voice rate.
type WavResult = Result<(PathBuf, Vec<f32>), String>;

/// A session started on the worker thread, with its log line.
type Started = Result<(TxSession, LogEntry), String>;

struct TxPanel {
    s: Saved,
    session: Option<TxSession>,
    starting: Option<Receiver<Started>>,
    message: String,
    dtmf: Arc<DtmfQueue>,
    audit: Arc<AuditLog>,
    measured: Option<String>,
    wav_audio: Option<(PathBuf, Arc<Vec<f32>>)>,
    wav_loading: Option<Receiver<WavResult>>,
    /// The microphone queue and the open microphone (closed a few seconds after the last use).
    live: Arc<LiveAudio>,
    mic: Option<MicInput>,
    mic_error: String,
    radios: Option<RadioList>,
    radios_loading: Option<Receiver<RadioList>>,
    preview: preview::PreviewState,
    log: Vec<LogEntry>,
    current: Option<LogEntry>,
    search: String,
    preset_name: String,
    /// The push-to-talk button is held.
    ptt_down: bool,
    /// The push-to-talk button went down this frame: start.
    ptt_start: bool,
    /// What the release check of push to talk knows of the last frame.
    ptt: ptt::PttState,
    /// When the microphone closes, and its device list.
    mic_state: mic::MicState,
}

impl Default for TxPanel {
    fn default() -> Self {
        TxPanel {
            s: Saved::default(),
            session: None,
            starting: None,
            message: String::new(),
            dtmf: Arc::new(DtmfQueue::new()),
            audit: Arc::new(AuditLog::new()),
            measured: None,
            wav_audio: None,
            wav_loading: None,
            live: LiveAudio::new(),
            mic: None,
            mic_error: String::new(),
            radios: None,
            radios_loading: None,
            preview: preview::PreviewState::default(),
            log: Vec::new(),
            current: None,
            search: String::new(),
            preset_name: String::new(),
            ptt_down: false,
            ptt_start: false,
            ptt: ptt::PttState::default(),
            mic_state: mic::MicState::default(),
        }
    }
}

/// The modes that can send: (id, name, has a message form).
fn modes_with_generator() -> Vec<(&'static str, &'static str, bool)> {
    onair_modes::registry::all()
        .iter()
        .filter(|d| d.generator.is_some() || onair_tx::msg::form(d.info.id.0).is_some())
        .map(|d| {
            (
                d.info.id.0,
                d.info.name,
                onair_tx::msg::form(d.info.id.0).is_some(),
            )
        })
        .collect()
}

impl TxPanel {
    fn mode_id(&self, cx: &PanelCtx<'_>) -> ModeId {
        self.s
            .mode
            .as_deref()
            .and_then(onair_modes::registry::lookup)
            .map_or(cx.mode, |d| d.info.id)
    }

    fn sending(&self) -> bool {
        self.starting.is_some() || self.session.as_ref().is_some_and(|s| s.running())
    }

    /// What the payload is made from.
    fn spec(&self, mode: ModeId, live: bool) -> build::Spec {
        build::Spec {
            s: self.s.clone(),
            mode,
            wav: self
                .wav_audio
                .as_ref()
                .filter(|(p, _)| Some(p) == self.s.wav.as_ref())
                .map(|(_, a)| a.clone()),
            live: live.then(|| self.live.clone()),
            dtmf: if live {
                self.dtmf.clone()
            } else {
                Arc::new(DtmfQueue::new())
            },
            align_utc: live,
        }
    }

    /// Check, make the payload, open the sink and start, on a worker thread.
    fn start(&mut self, cx: &PanelCtx<'_>) {
        self.measured = None;
        let center = self.s.center_mhz * 1e6;
        let offset = self.s.offset_khz * 1e3;
        if self.s.what == What::Dtmf && self.dtmf.push(&self.s.keys) == 0 {
            self.message = "type DTMF keys (0-9 * # A-D) first".into();
            return;
        }
        let spec = self.spec(self.mode_id(cx), true);
        if self.s.what == What::Voice && self.s.audio == AudioIn::Microphone {
            self.open_mic();
            if self.mic.is_none() {
                self.message = format!("no microphone: {}", self.mic_error);
                return;
            }
            self.live.set_ptt(true);
        }
        let duration = ptt::duration_s(&self.s, self.ptt_mode());
        let safety_cfg = self.s.safety.clone();
        self.audit.set_file(self.s.audit_file.clone());
        let audit = self.audit.clone();
        let s = self.s.clone();
        let (tx, rx): (Sender<Started>, _) = channel();
        self.starting = Some(rx);
        self.message = "starting".into();
        let spawned = std::thread::Builder::new()
            .name("onair-tx-start".into())
            .spawn(move || {
                let r = (|| {
                    let made = build::make(&spec)?;
                    let plan = TxPlan {
                        target: s.target,
                        label: made.label.clone(),
                        lo_hz: center + offset + made.band.0,
                        hi_hz: center + offset + made.band.1,
                        power_w: s.power_w,
                        duration_s: duration,
                    };
                    // a refusal is found before any sink (a radio) is opened
                    safety::check(&safety_cfg, &plan, &[], 0.0).map_err(|e| e.to_string())?;
                    let sink = build::open_sink(&s, center, &made.label)?;
                    let cfg = SessionConfig {
                        target: s.target,
                        label: made.label.clone(),
                        offset_hz: offset,
                        time_limit_s: duration,
                        trim_db: s.level_db.clamp(-60.0, 0.0),
                        audit: Some(audit),
                        ..SessionConfig::default()
                    };
                    let entry = LogEntry {
                        utc: crate::format::time_of_day_utc(std::time::SystemTime::now()),
                        label: made.label.clone(),
                        what: made.what.clone(),
                        target: s.target,
                        mhz: (center + offset) / 1e6,
                        seconds: 0.0,
                        ended: String::new(),
                    };
                    let session =
                        onair_tx::start_checked(&safety_cfg, &plan, sink, made.payload, cfg)
                            .map_err(|e| e.to_string())?;
                    Ok((session, entry))
                })();
                let _ = tx.send(r);
            });
        if spawned.is_err() {
            self.starting = None;
            self.message = "the start thread could not run".into();
        }
    }

    fn stop(&mut self) {
        onair_tx::stop_all();
        self.dtmf.clear();
        self.live.set_ptt(false);
        if let Some(s) = &mut self.session {
            s.stop();
        }
        self.message = "stopped".into();
    }

    /// Open the microphone of push to talk (once).
    fn open_mic(&mut self) {
        if self.mic.is_some() {
            return;
        }
        self.live.set_gain(self.s.mic_gain);
        match MicInput::open(&self.s.mic_device, self.live.clone()) {
            Ok(m) => {
                self.mic = Some(m);
                self.mic_state.used = Some(std::time::Instant::now());
                self.mic_error.clear();
            }
            Err(e) => self.mic_error = e,
        }
    }

    /// The top row: the stop that always works, the start, the state.
    fn top_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            let stop = egui::Button::new(RichText::new("STOP").strong().color(Color32::WHITE))
                .fill(Color32::DARK_RED);
            if ui
                .add(stop)
                .on_hover_text("Stops every transmission at once (also Esc)")
                .clicked()
            {
                self.stop();
            }
            let busy = self.sending();
            let ptt = self.ptt_mode();
            if !ptt && ui.add_enabled(!busy, egui::Button::new("Start")).clicked() {
                self.start(cx);
            }
            if ui
                .button("From the receiver")
                .on_hover_text("The top bar's centre and offset")
                .clicked()
            {
                self.s.center_mhz = cx.center / 1e6;
                self.s.offset_khz = cx.offset / 1e3;
            }
            let (word, col) = if busy {
                if self.s.target.is_rf() {
                    ("ON AIR", Color32::LIGHT_RED)
                } else {
                    ("SENDING (no RF)", Color32::YELLOW)
                }
            } else {
                ("Idle", ui.visuals().weak_text_color())
            };
            ui.label(RichText::new(word).strong().color(col));
            ui.label(format!(
                "{:.6} MHz",
                self.s.center_mhz + self.s.offset_khz / 1e3
            ));
        });
    }
}

impl Panel for TxPanel {
    fn id(&self) -> &'static str {
        "tx_transmit"
    }
    fn title(&self) -> &str {
        "Transmit"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.s.safety.callsign.is_empty() && !cx.station.callsign.is_empty() {
            self.s.safety.callsign = cx.station.callsign.clone();
        }
        self.poll_session();
        self.ptt_tick();
        self.mic_tick();
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.top_ui(ui, cx);
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) && self.sending() {
            self.stop();
        }
        ui.separator();
        let wide = ui.available_width() > 900.0;
        let left = |p: &mut TxPanel, ui: &mut Ui, cx: &mut PanelCtx<'_>| {
            p.what_ui(ui, cx);
            ui.separator();
            p.target_ui(ui);
            ui.separator();
            egui::CollapsingHeader::new("Safety")
                .id_salt("tx_safety")
                .default_open(true)
                .show(ui, |ui| p.safety_ui(ui));
            egui::CollapsingHeader::new("Presets")
                .id_salt("tx_presets")
                .show(ui, |ui| p.presets_ui(ui));
        };
        let ptt = |p: &mut TxPanel, cx: &PanelCtx<'_>| {
            if std::mem::take(&mut p.ptt_start) && !p.sending() {
                p.start(cx);
            }
        };
        if wide {
            ui.columns(2, |c| {
                left(self, &mut c[0], cx);
                ptt(self, cx);
                self.preview_ui(&mut c[1], cx);
                c[1].separator();
                self.status_ui(&mut c[1]);
            });
        } else {
            left(self, ui, cx);
            ptt(self, cx);
            ui.separator();
            self.preview_ui(ui, cx);
            ui.separator();
            self.status_ui(ui);
        }
        if self.sending() || self.preview.busy() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(200));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<Saved>(saved) {
            self.s = s;
            self.s.safety.radio_output = false;
        }
    }
}
