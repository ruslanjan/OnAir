// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `tx` (onair-tx); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! One window, "Transmit": what to send (a mode's test signal, voice from a
//! WAV file, DTMF keys, a carrier), where to send it (the dummy load by
//! default, an IQ file, the network, or a radio), the safety settings, a stop
//! button that always works, the session's status and its measurements.

use super::{Panel, PanelCtx, PanelGroup};
use egui::{Color32, RichText, Ui};
use onair_core::{ModeId, Sink};
use onair_tx::dtmf::{DtmfQueue, DtmfTiming};
use onair_tx::measure;
use onair_tx::payload::Carrier;
use onair_tx::safety::{self, AuditLog, LicenceClass, SafetyConfig, Target, TxPlan};
use onair_tx::sink::{self, DummyLoad, FileFormat, IqFileSink, NetMode, NetSink};
use onair_tx::voice::{AudioSource, Modulation, VoicePayload};
use onair_tx::{ModePayload, Payload, SessionConfig, TxSession};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};

mod forms;
#[cfg(test)]
mod tests;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![Box::new(TxPanel::default())]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
enum What {
    Mode,
    Voice,
    Dtmf,
    Carrier,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    safety: SafetyConfig,
    what: What,
    mode: Option<String>,
    wav: Option<PathBuf>,
    modulation: Modulation,
    looped: bool,
    keys: String,
    target: Target,
    folder: Option<PathBuf>,
    format: FileFormat,
    rate: f64,
    net_tcp: bool,
    net_addr: String,
    radio_driver: String,
    radio_args: String,
    center_mhz: f64,
    offset_khz: f64,
    power_w: f64,
    seconds: f64,
    endless: bool,
    audit_file: Option<PathBuf>,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            safety: SafetyConfig::default(),
            what: What::Mode,
            mode: None,
            wav: None,
            modulation: Modulation::Nfm,
            looped: false,
            keys: String::new(),
            target: Target::DummyLoad,
            folder: None,
            format: FileFormat::SigmfCf32,
            rate: 1_000_000.0,
            net_tcp: false,
            net_addr: format!("127.0.0.1:{}", sink::NET_PORT),
            radio_driver: String::new(),
            radio_args: String::new(),
            center_mhz: 145.5,
            offset_khz: 0.0,
            power_w: 5.0,
            seconds: 10.0,
            endless: false,
            audit_file: None,
        }
    }
}

/// A WAV file read on its own thread: the path and the audio at the voice rate.
type WavResult = Result<(PathBuf, Vec<f32>), String>;

struct TxPanel {
    s: Saved,
    session: Option<TxSession>,
    starting: Option<Receiver<Result<TxSession, String>>>,
    message: String,
    dtmf: Arc<DtmfQueue>,
    audit: Arc<AuditLog>,
    measured: Option<String>,
    wav_audio: Option<(PathBuf, Arc<Vec<f32>>)>,
    wav_loading: Option<Receiver<WavResult>>,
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
        }
    }
}

fn modes_with_generator() -> Vec<(&'static str, &'static str)> {
    onair_modes::registry::all()
        .iter()
        .filter(|d| d.generator.is_some())
        .map(|d| (d.info.id.0, d.info.name))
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

    /// Build the plan, the payload and the sink factory, and start on a worker thread.
    fn start(&mut self, cx: &PanelCtx<'_>) {
        self.measured = None;
        let center = self.s.center_mhz * 1e6;
        let offset = self.s.offset_khz * 1e3;
        let (payload, band, label): (Box<dyn Payload>, (f64, f64), String) = match self.s.what {
            What::Mode => {
                let id = self.mode_id(cx);
                let Some(def) = onair_modes::registry::get(id) else {
                    self.message = format!("the mode \"{id}\" is not known");
                    return;
                };
                let Some(p) = ModePayload::new(def) else {
                    self.message = format!("{} has no transmit generator", def.info.name);
                    return;
                };
                (Box::new(p), def.info.band(), id.0.to_owned())
            }
            What::Voice => {
                let Some((_, a)) = &self.wav_audio else {
                    self.message = "load a WAV file first".into();
                    return;
                };
                let p = VoicePayload::new(
                    self.s.modulation,
                    AudioSource::Samples {
                        audio: a.clone(),
                        looped: self.s.looped,
                    },
                    Some(self.dtmf.clone()),
                );
                (
                    Box::new(p),
                    self.s.modulation.band(),
                    format!("{} voice", self.s.modulation.name()),
                )
            }
            What::Dtmf => {
                if self.dtmf.push(&self.s.keys) == 0 {
                    self.message = "type DTMF keys (0-9 * # A-D) first".into();
                    return;
                }
                let p = VoicePayload::dtmf_only(self.s.modulation, self.dtmf.clone());
                (Box::new(p), self.s.modulation.band(), "DTMF".into())
            }
            What::Carrier => (
                Box::new(Carrier {
                    rate: 48_000.0,
                    level: 1.0,
                }),
                (-50.0, 50.0),
                "carrier".into(),
            ),
        };
        let duration = (!self.s.endless).then_some(self.s.seconds.max(0.1));
        let plan = TxPlan {
            target: self.s.target,
            label: label.clone(),
            lo_hz: center + offset + band.0,
            hi_hz: center + offset + band.1,
            power_w: self.s.power_w,
            duration_s: duration,
        };
        let safety_cfg = self.s.safety.clone();
        self.audit.set_file(self.s.audit_file.clone());
        let cfg = SessionConfig {
            target: self.s.target,
            label: label.clone(),
            offset_hz: offset,
            time_limit_s: duration,
            audit: Some(self.audit.clone()),
            ..SessionConfig::default()
        };
        let s = self.s.clone();
        let (tx, rx): (Sender<Result<TxSession, String>>, _) = channel();
        self.starting = Some(rx);
        self.message = "starting".into();
        let spawned = std::thread::Builder::new()
            .name("onair-tx-start".into())
            .spawn(move || {
                let r = (|| {
                    // a refusal is found before any sink (a radio) is opened
                    safety::check(&safety_cfg, &plan, &[], 0.0).map_err(|e| e.to_string())?;
                    let sink = open_sink(&s, center, &label)?;
                    onair_tx::start_checked(&safety_cfg, &plan, sink, payload, cfg)
                        .map_err(|e| e.to_string())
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
        if let Some(s) = &mut self.session {
            s.stop();
        }
        self.message = "stopped".into();
    }
}

fn open_sink(s: &Saved, center: f64, label: &str) -> Result<Box<dyn Sink>, String> {
    Ok(match s.target {
        Target::DummyLoad => Box::new(DummyLoad::new(s.rate, true)),
        Target::IqFile => {
            let base = sink::file_base_name(label, center, s.rate);
            let folder = s.folder.clone().unwrap_or_default();
            let path = sink::file_path(&folder, &base, s.format);
            Box::new(
                IqFileSink::create(&path, s.format, s.rate, center, label, false)
                    .map_err(|e| e.to_string())?,
            )
        }
        Target::Network => {
            let mode = if s.net_tcp {
                NetMode::Tcp
            } else {
                NetMode::Udp
            };
            Box::new(NetSink::open(mode, &s.net_addr, s.rate, center).map_err(|e| e.to_string())?)
        }
        Target::Radio => {
            let mut k = onair_sdr::open_sink(&s.radio_driver, &s.radio_args, s.rate)
                .map_err(|e| e.to_string())?;
            k.set_center_frequency(center).map_err(|e| e.to_string())?;
            k
        }
    })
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
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        // the stop is first and always active
        ui.horizontal(|ui| {
            let stop = egui::Button::new(RichText::new("STOP").strong().color(Color32::WHITE))
                .fill(Color32::DARK_RED);
            if ui.add(stop).clicked() {
                self.stop();
            }
            let busy = self.sending();
            if ui.add_enabled(!busy, egui::Button::new("Start")).clicked() {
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
        });
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) && self.sending() {
            self.stop();
        }
        ui.separator();
        self.what_ui(ui, cx);
        ui.separator();
        self.target_ui(ui);
        ui.separator();
        egui::CollapsingHeader::new("Safety")
            .id_salt("tx_safety")
            .default_open(true)
            .show(ui, |ui| self.safety_ui(ui));
        ui.separator();
        self.status_ui(ui);
        if self.sending() {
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
