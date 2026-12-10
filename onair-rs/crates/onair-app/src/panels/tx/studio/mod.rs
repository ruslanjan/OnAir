// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tools > TX studio (port of `app/panels/tx_studio.cpp`): a bench for a transmit signal WITHOUT a radio.
//! Test signals (a tone, two tones, many tones, a sweep, noise, pulses, a carrier) or the signal of a mode
//! (its message form or its test signal); impairments (noise, a frequency offset); the preview and the
//! measurements; a check with the mode's own receiver; save to an IQ file or play to the dummy load. Nothing
//! here opens a radio, and the Transmit page's safety settings are not touched.

use super::preview::Plots;
use super::{Panel, PanelCtx, PanelGroup};
use egui::Ui;
use onair_core::{Complex32, ModeId, RxOutput};
use onair_tx::msg::{self, BufPayload, Values};
use onair_tx::preview::{self as pv, Preview};
use onair_tx::sink::{DummyLoad, FileFormat};
use onair_tx::studio::{TestPayload, TestSignal};
use onair_tx::{ModePayload, Payload, SessionConfig, Target, TxSession};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

mod ui;

/// Where the studio's signal comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum Source {
    Test,
    Mode,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct StudioSaved {
    pub source: Source,
    pub test: TestSignal,
    /// The sample rate of a test signal (a mode uses its own).
    pub rate: f64,
    pub mode: String,
    pub message: bool,
    pub msg: BTreeMap<String, Values>,
    pub seconds: f64,
    pub snr_on: bool,
    pub snr_db: f64,
    pub cfo_on: bool,
    pub cfo_hz: f64,
    pub center_mhz: f64,
    pub folder: Option<PathBuf>,
    pub base: String,
    pub format: FileFormat,
}

impl Default for StudioSaved {
    fn default() -> Self {
        StudioSaved {
            source: Source::Test,
            test: TestSignal::default(),
            rate: 48_000.0,
            mode: "cw".into(),
            message: true,
            msg: BTreeMap::new(),
            seconds: 2.0,
            snr_on: false,
            snr_db: 20.0,
            cfo_on: false,
            cfo_hz: 100.0,
            center_mhz: 145.5,
            folder: None,
            base: "txstudio".into(),
            format: FileFormat::SigmfCf32,
        }
    }
}

/// A made signal.
pub(crate) struct Signal {
    pub iq: Arc<Vec<Complex32>>,
    pub rate: f64,
    pub label: String,
}

type Made = Result<(Signal, Preview), String>;

#[derive(Default)]
pub(crate) struct StudioPanel {
    pub s: StudioSaved,
    pub signal: Option<Signal>,
    pub shown: Option<Preview>,
    pub plots: Plots,
    pub error: String,
    job: Option<Receiver<Made>>,
    key: String,
    changed: Option<Instant>,
    check: Option<Receiver<Vec<String>>>,
    pub check_lines: Option<Vec<String>>,
    pub file_msg: String,
    pub play: Option<TxSession>,
}

/// The payload of the studio's settings (at its own rate) and its label.
pub(crate) fn payload_of(s: &StudioSaved) -> Result<(Box<dyn Payload>, String), String> {
    match s.source {
        Source::Test => Ok((
            Box::new(TestPayload::new(s.test.clone(), s.rate.clamp(1000.0, 20e6))),
            s.test.kind.name().to_lowercase(),
        )),
        Source::Mode => {
            let def = onair_modes::registry::lookup(&s.mode)
                .ok_or_else(|| format!("the mode \"{}\" is not known", s.mode))?;
            let id = def.info.id.0;
            if s.message
                && let Some(f) = msg::form(id)
            {
                let v = s.msg.get(id).cloned().unwrap_or_else(|| f.defaults());
                return Ok((
                    msg::build(f, &v, def.info.sample_rate, false)?,
                    format!("{id} {}", msg::summary(f, &v)),
                ));
            }
            let p = ModePayload::new(def)
                .ok_or_else(|| format!("{} has no transmit generator", def.info.name))?;
            Ok((Box::new(p), format!("{id} test signal")))
        }
    }
}

/// Make the signal with the impairments, and its preview.
pub(crate) fn make(s: &StudioSaved) -> Made {
    let (mut p, label) = payload_of(s)?;
    let rate = p.sample_rate();
    let mut x = pv::render(p.as_mut(), s.seconds.clamp(0.01, 600.0));
    if x.is_empty() {
        return Err("the signal is empty".into());
    }
    let snr = if s.snr_on { s.snr_db } else { f64::INFINITY };
    let cfo = if s.cfo_on { s.cfo_hz } else { 0.0 };
    onair_tx::measure::impair(&mut x, rate, snr, cfo, 1);
    let prev = pv::analyse(&x, rate);
    Ok((
        Signal {
            iq: Arc::new(x),
            rate,
            label,
        },
        prev,
    ))
}

/// The mode's own receiver on the signal: its decodes and text (at most 50 lines).
pub(crate) fn decoder_check(mode: ModeId, x: &[Complex32]) -> Vec<String> {
    let Some(def) = onair_modes::registry::get(mode) else {
        return vec!["the mode is not known".into()];
    };
    let mut rx = (def.receiver)();
    rx.set_tuning(145e6, 0.0);
    let mut out = RxOutput::default();
    let mut lines = Vec::new();
    let mut text = String::new();
    let mut take = |o: &mut RxOutput, lines: &mut Vec<String>| {
        lines.extend(o.decodes.drain(..).map(|d| d.summary));
        o.text.drain(..).for_each(|t| text.push_str(&t.text));
    };
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        take(&mut out, &mut lines);
    }
    let mut f = rx.flush();
    take(&mut f, &mut lines);
    lines.extend(
        text.lines()
            .map(str::to_owned)
            .filter(|l| !l.trim().is_empty()),
    );
    lines.truncate(50);
    lines
}

impl StudioPanel {
    pub(crate) fn busy(&self) -> bool {
        self.job.is_some() || self.check.is_some() || self.changed.is_some()
    }

    /// Make the signal on a worker thread.
    pub(crate) fn generate(&mut self) {
        self.changed = None;
        let s = self.s.clone();
        let (tx, rx) = channel();
        self.job = Some(rx);
        let started = crate::panels::spawn_job(move || {
            let _ = tx.send(make(&s));
        });
        if !started {
            self.job = None;
        }
    }

    fn poll(&mut self) {
        if let Some(rx) = &self.job
            && let Ok(r) = rx.try_recv()
        {
            self.job = None;
            match r {
                Ok((sig, p)) => {
                    self.signal = Some(sig);
                    self.shown = Some(p);
                    self.plots.dirty = true;
                    self.error.clear();
                    self.check_lines = None;
                }
                Err(e) => self.error = e,
            }
        }
        if let Some(rx) = &self.check
            && let Ok(l) = rx.try_recv()
        {
            self.check = None;
            self.check_lines = Some(l);
        }
        let key = serde_json::to_string(&self.s).unwrap_or_default();
        if key != self.key {
            self.key = key;
            self.changed = Some(Instant::now());
        }
        if self.job.is_none()
            && self
                .changed
                .is_some_and(|t| t.elapsed() > Duration::from_millis(400))
        {
            self.generate();
        }
    }

    /// Run the mode's receiver on the signal.
    pub(crate) fn run_check(&mut self) {
        let (Some(sig), Some(def)) = (&self.signal, onair_modes::registry::lookup(&self.s.mode))
        else {
            return;
        };
        let x = sig.iq.clone();
        let id = def.info.id;
        let (tx, rx) = channel();
        self.check = Some(rx);
        let started = crate::panels::spawn_job(move || {
            let _ = tx.send(decoder_check(id, &x));
        });
        if !started {
            self.check = None;
        }
    }

    /// Write the signal into an IQ file.
    pub(crate) fn save_iq(&mut self) {
        let Some(sig) = &self.signal else { return };
        let folder = self.s.folder.clone().unwrap_or_default();
        let path = onair_tx::sink::file_path(&folder, &self.s.base, self.s.format);
        self.file_msg = match onair_tx::studio::write_iq(
            &path,
            self.s.format,
            sig.rate,
            self.s.center_mhz * 1e6,
            &sig.label,
            &sig.iq,
        ) {
            Ok(n) => format!("Saved: {} ({n} bytes)", path.display()),
            Err(e) => format!("not saved: {e}"),
        };
    }

    /// Play the signal into the dummy load, through the output stage of a transmission. No RF.
    pub(crate) fn play_dummy(&mut self) {
        let Some(sig) = &self.signal else { return };
        if self.play.as_ref().is_some_and(|p| p.running()) {
            return;
        }
        let p = BufPayload::new(sig.iq.clone(), sig.rate, false, &sig.label);
        let cfg = SessionConfig {
            target: Target::DummyLoad,
            label: format!("TX studio: {}", sig.label),
            ..SessionConfig::default()
        };
        self.play = Some(TxSession::start(
            Box::new(DummyLoad::new(sig.rate, true)),
            Box::new(p),
            cfg,
        ));
    }
}

impl Panel for StudioPanel {
    fn id(&self) -> &'static str {
        "tx_studio"
    }
    fn title(&self) -> &str {
        "TX studio"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        self.poll();
        self.studio_ui(ui);
        if self.busy() || self.play.as_ref().is_some_and(|p| p.running()) {
            ui.ctx().request_repaint_after(Duration::from_millis(150));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.s = s;
        }
    }
}

#[cfg(test)]
mod tests;
