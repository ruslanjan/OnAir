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

    fn safety_ui(&mut self, ui: &mut Ui) {
        let sc = &mut self.s.safety;
        ui.horizontal(|ui| {
            ui.label("Licence class");
            let mut i = LicenceClass::NAMES
                .iter()
                .position(|n| *n == sc.licence.name())
                .unwrap_or(0);
            egui::ComboBox::from_id_salt("tx_licence")
                .selected_text(LicenceClass::NAMES[i])
                .show_index(ui, &mut i, LicenceClass::NAMES.len(), |k| {
                    LicenceClass::NAMES[k]
                });
            if LicenceClass::NAMES[i] != sc.licence.name() {
                sc.licence = match i {
                    1 => LicenceClass::Entry,
                    2 => LicenceClass::Intermediate,
                    3 => LicenceClass::Full,
                    4 => LicenceClass::Custom(LicenceClass::Entry.bands()),
                    _ => LicenceClass::None,
                };
            }
            ui.label("Call sign");
            ui.add(egui::TextEdit::singleline(&mut sc.callsign).desired_width(80.0));
            if !sc.callsign.is_empty() && !safety::call_valid(&sc.callsign) {
                ui.colored_label(Color32::YELLOW, "not a valid call sign");
            }
        });
        if let LicenceClass::Custom(bands) = &mut sc.licence {
            let mut remove = None;
            for (i, b) in bands.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut b.name).desired_width(50.0));
                    let mut lo = b.lo_hz / 1e6;
                    let mut hi = b.hi_hz / 1e6;
                    ui.add(egui::DragValue::new(&mut lo).speed(0.01).suffix(" MHz"));
                    ui.add(egui::DragValue::new(&mut hi).speed(0.01).suffix(" MHz"));
                    ui.add(
                        egui::DragValue::new(&mut b.max_power_w)
                            .range(0.0..=2000.0)
                            .suffix(" W"),
                    );
                    b.lo_hz = lo * 1e6;
                    b.hi_hz = hi * 1e6;
                    if ui.small_button("x").clicked() {
                        remove = Some(i);
                    }
                });
            }
            if let Some(i) = remove {
                bands.remove(i);
            }
            if ui.small_button("Add band").clicked() {
                bands.push(safety::BandLimit {
                    name: "new".into(),
                    lo_hz: 144e6,
                    hi_hz: 146e6,
                    max_power_w: 10.0,
                });
            }
        } else if !sc.licence.bands().is_empty() {
            let t: Vec<String> = sc
                .licence
                .bands()
                .iter()
                .map(|b| format!("{} {:.0} W", b.name, b.max_power_w))
                .collect();
            ui.small(format!(
                "Example table: {}. Check your national rules.",
                t.join(", ")
            ));
        }
        ui.horizontal(|ui| {
            ui.label("Time limit");
            ui.add(
                egui::DragValue::new(&mut sc.time_limit_s)
                    .range(1.0..=safety::MAX_TIME_LIMIT_S)
                    .suffix(" s"),
            );
            ui.label("ID every");
            ui.add(
                egui::DragValue::new(&mut sc.id_interval_s)
                    .range(10.0..=600.0)
                    .suffix(" s"),
            );
            ui.add(
                egui::DragValue::new(&mut sc.id_wpm)
                    .range(5.0..=40.0)
                    .suffix(" WPM"),
            );
        });
        ui.checkbox(
            &mut sc.radio_output,
            RichText::new("Enable radio output (RF from the antenna; not saved)")
                .color(Color32::LIGHT_RED),
        );
    }

    fn what_ui(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.what, What::Mode, "Mode test signal");
            ui.radio_value(&mut self.s.what, What::Voice, "Voice (WAV)");
            ui.radio_value(&mut self.s.what, What::Dtmf, "DTMF");
            ui.radio_value(&mut self.s.what, What::Carrier, "Carrier");
        });
        match self.s.what {
            What::Mode => {
                let cur = self.mode_id(cx);
                let name = onair_modes::registry::name(cur);
                egui::ComboBox::from_id_salt("tx_mode")
                    .selected_text(name)
                    .height(400.0)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(self.s.mode.is_none(), "The selected receive mode")
                            .clicked()
                        {
                            self.s.mode = None;
                        }
                        for (id, n) in modes_with_generator() {
                            if ui
                                .selectable_label(self.s.mode.as_deref() == Some(id), n)
                                .clicked()
                            {
                                self.s.mode = Some(id.to_owned());
                            }
                        }
                    });
                if onair_modes::registry::get(cur).is_some_and(|d| d.generator.is_none()) {
                    ui.colored_label(Color32::YELLOW, format!("{name} has no transmit generator"));
                }
            }
            What::Voice | What::Dtmf => {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("tx_mod")
                        .selected_text(self.s.modulation.name())
                        .show_ui(ui, |ui| {
                            for m in Modulation::ALL {
                                ui.selectable_value(&mut self.s.modulation, m, m.name());
                            }
                        });
                    if self.s.what == What::Voice {
                        if ui.button("WAV file...").clicked()
                            && let Some(p) = rfd::FileDialog::new()
                                .add_filter("WAV", &["wav"])
                                .pick_file()
                        {
                            self.s.wav = Some(p);
                            self.wav_audio = None;
                        }
                        ui.checkbox(&mut self.s.looped, "loop");
                    }
                });
                if self.s.what == What::Voice {
                    self.wav_status(ui);
                }
                ui.horizontal(|ui| {
                    ui.label("Keys");
                    ui.add(egui::TextEdit::singleline(&mut self.s.keys).desired_width(120.0));
                    for k in [
                        "1", "2", "3", "A", "4", "5", "6", "B", "7", "8", "9", "C", "*", "0", "#",
                        "D",
                    ] {
                        if ui.small_button(k).clicked() {
                            if self.sending() {
                                self.dtmf.push(k);
                            } else {
                                self.s.keys.push_str(k);
                            }
                        }
                    }
                });
                if self.sending() && ui.button("Send the keys now").clicked() {
                    self.dtmf.set_timing(DtmfTiming::default());
                    self.dtmf.push(&self.s.keys);
                }
                let sent = self.dtmf.sent();
                if !sent.is_empty() {
                    ui.small(format!("Keys sent: {sent}"));
                }
            }
            What::Carrier => {
                ui.small("An unmodulated carrier, for drive and SWR into a dummy load.");
            }
        }
    }

    fn wav_status(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.wav_loading
            && let Ok(r) = rx.try_recv()
        {
            self.wav_loading = None;
            match r {
                Ok((p, a)) => self.wav_audio = Some((p, Arc::new(a))),
                Err(e) => self.message = e,
            }
        }
        let Some(p) = self.s.wav.clone() else {
            ui.small("No WAV file.");
            return;
        };
        match &self.wav_audio {
            Some((lp, a)) if *lp == p => {
                ui.small(format!(
                    "{}: {:.1} s",
                    p.display(),
                    a.len() as f64 / onair_tx::voice::VOICE_RATE
                ));
            }
            _ if self.wav_loading.is_some() => {
                ui.small("Reading the WAV file...");
            }
            _ => {
                let (tx, rx) = channel();
                self.wav_loading = Some(rx);
                std::thread::spawn(move || {
                    let r = std::fs::read(&p)
                        .map_err(|e| format!("{}: {e}", p.display()))
                        .and_then(|b| {
                            onair_tx::voice::wav_to_voice_rate(&b).map_err(|e| e.to_string())
                        })
                        .map(|a| (p, a));
                    let _ = tx.send(r);
                });
            }
        }
    }

    fn target_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("Send to");
            ui.radio_value(&mut self.s.target, Target::DummyLoad, "Dummy load");
            ui.radio_value(&mut self.s.target, Target::IqFile, "IQ file");
            ui.radio_value(&mut self.s.target, Target::Network, "Network");
            ui.radio_value(&mut self.s.target, Target::Radio, "Radio");
        });
        match self.s.target {
            Target::DummyLoad => {
                ui.small("Nothing leaves the computer.");
            }
            Target::IqFile => {
                ui.horizontal(|ui| {
                    let f = self
                        .s
                        .folder
                        .as_ref()
                        .map_or("(the current folder)".into(), |p| p.display().to_string());
                    ui.label(f);
                    if ui.button("Folder...").clicked()
                        && let Some(p) = rfd::FileDialog::new().pick_folder()
                    {
                        self.s.folder = Some(p);
                    }
                    egui::ComboBox::from_id_salt("tx_fmt")
                        .selected_text(self.s.format.name())
                        .show_ui(ui, |ui| {
                            for f in FileFormat::ALL {
                                ui.selectable_value(&mut self.s.format, f, f.name());
                            }
                        });
                });
            }
            Target::Network => {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.s.net_tcp, false, "UDP to");
                    ui.radio_value(&mut self.s.net_tcp, true, "TCP, serve on");
                    ui.add(egui::TextEdit::singleline(&mut self.s.net_addr).desired_width(150.0));
                });
            }
            Target::Radio => {
                ui.horizontal(|ui| {
                    ui.label("Driver");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.s.radio_driver).desired_width(80.0),
                    );
                    ui.label("Arguments");
                    ui.add(egui::TextEdit::singleline(&mut self.s.radio_args).desired_width(160.0));
                    ui.label("Power");
                    ui.add(
                        egui::DragValue::new(&mut self.s.power_w)
                            .range(0.0..=2000.0)
                            .suffix(" W"),
                    );
                });
                if !self.s.safety.radio_output {
                    ui.colored_label(
                        Color32::YELLOW,
                        "Radio output is off: the start is refused.",
                    );
                }
            }
        }
        if self.s.target != Target::Radio {
            ui.horizontal(|ui| {
                ui.label("Sample rate");
                ui.add(
                    egui::DragValue::new(&mut self.s.rate)
                        .range(8_000.0..=20e6)
                        .speed(1000.0)
                        .suffix(" Hz"),
                );
            });
        }
        ui.horizontal(|ui| {
            ui.label("Centre");
            ui.add(
                egui::DragValue::new(&mut self.s.center_mhz)
                    .range(0.0..=10_000.0)
                    .speed(0.001)
                    .suffix(" MHz"),
            );
            ui.label("Offset");
            ui.add(
                egui::DragValue::new(&mut self.s.offset_khz)
                    .range(-10_000.0..=10_000.0)
                    .suffix(" kHz"),
            );
            ui.checkbox(&mut self.s.endless, "until stopped");
            if !self.s.endless {
                ui.add(
                    egui::DragValue::new(&mut self.s.seconds)
                        .range(0.1..=3600.0)
                        .suffix(" s"),
                );
            }
        });
    }

    fn status_ui(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.starting
            && let Ok(r) = rx.try_recv()
        {
            self.starting = None;
            match r {
                Ok(s) => {
                    self.session = Some(s);
                    self.message = "sending".into();
                }
                Err(e) => self.message = format!("refused: {e}"),
            }
        }
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        let Some(s) = &self.session else { return };
        let st = s.stats();
        let state = if st.running {
            if st.sending_id {
                "sending the identification"
            } else {
                "sending"
            }
        } else if st.finished {
            "ended"
        } else if st.stopped {
            "stopped"
        } else {
            "failed"
        };
        ui.label(format!(
            "{state}: {:.1} s, {:.0} samples/s, peak {:.2}, RMS {:.2}, limited {:.2} %, IDs {}{}",
            st.seconds,
            st.rate_hz,
            st.peak,
            st.rms,
            st.limited_pct,
            st.ids_sent,
            st.error
                .map(|e| format!(", error: {e}"))
                .unwrap_or_default()
        ));
        if ui.button("Measure the last 0.5 s").clicked() {
            let (x, rate) = s.tap();
            let p = measure::welch_psd(&x, rate, 4096, 64);
            let papr = measure::papr(&x);
            let obw = measure::obw_hz(&p, 0.99);
            let m = measure::check_mask(
                &p,
                &measure::generic_mask(obw),
                obw,
                measure::centroid_hz(&p),
            );
            self.measured = Some(format!(
                "99 % bandwidth {:.0} Hz, -26 dB bandwidth {:.0} Hz, centre {:+.0} Hz, PAPR {:.1} dB, generic mask {}",
                obw,
                measure::obw_below_peak_hz(&p, 26.0, 0.0),
                measure::centroid_hz(&p),
                papr.papr_db,
                if !m.valid {
                    "not judged".into()
                } else if m.pass {
                    "passed".to_string()
                } else {
                    format!(
                        "exceeded by {:.1} dB at {:+.0} Hz",
                        m.worst_excess_db, m.at_hz
                    )
                }
            ));
        }
        if let Some(m) = &self.measured {
            ui.small(m);
        }
        egui::CollapsingHeader::new("Log")
            .id_salt("tx_log")
            .show(ui, |ui| {
                for l in s.log() {
                    ui.small(l);
                }
                for e in self.audit.recent(20).iter().rev() {
                    ui.small(safety::audit_line(e));
                }
            });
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saved_settings_never_enable_radio_output() {
        let mut p = TxPanel::default();
        p.s.safety.radio_output = true;
        p.s.target = Target::Radio;
        let t = p.save().unwrap();
        let mut q = TxPanel::default();
        q.load(&t);
        assert!(!q.s.safety.radio_output);
        assert_eq!(q.s.target, Target::Radio);
        q.load("not json");
        assert_eq!(TxPanel::default().s.target, Target::DummyLoad);
        assert!(!modes_with_generator().is_empty());
    }
}
