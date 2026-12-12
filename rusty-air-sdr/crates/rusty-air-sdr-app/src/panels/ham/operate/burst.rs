// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One transmission of the Operate page: the message is made into audio by
//! the WSJT encoders of `rusty-air-sdr-mode-wsjt` (the tones at the TX audio
//! frequency above the dial, as on the upper side band) and sent through
//! the TX path of `rusty-air-sdr-tx`: its safety check, its time limit, its
//! identification and its sink (the dummy load by default).

use super::*;
use rusty_air_sdr_core::{Complex32, Sink};
use rusty_air_sdr_mode_wsjt::common::AUDIO_RATE;
use rusty_air_sdr_mode_wsjt::signal::add_transmission;
use rusty_air_sdr_mode_wsjt::wave::{Mode, spec_cfg};
use rusty_air_sdr_tx::safety::{SafetyConfig, Target, TxPlan};
use rusty_air_sdr_tx::sink::{DummyLoad, FileFormat, IqFileSink};
use rusty_air_sdr_tx::{Payload, SessionConfig, TxSession};

/// The encoder mode of a slot mode.
pub(crate) fn wsjt_mode(m: SlotMode) -> Mode {
    match m {
        SlotMode::Ft8 => Mode::Ft8,
        SlotMode::Ft4 => Mode::Ft4,
        SlotMode::Ft2 => Mode::Ft2,
        SlotMode::Q65 => Mode::Q65,
        SlotMode::Fst4 => Mode::Fst4,
        SlotMode::Msk144 => Mode::Msk144,
        SlotMode::Jt65 => Mode::Jt65,
        SlotMode::Jt9 => Mode::Jt9,
        SlotMode::Jt4 => Mode::Jt4,
        SlotMode::Wspr => Mode::Wspr,
    }
}

/// The audio of one slot at 12 kHz from the start of the slot to the end
/// of the transmission (complex: the tones at +`hz`; the real part is the
/// USB audio). None when the mode cannot carry the message.
pub(crate) fn render_slot(m: SlotMode, msg: &str, hz: f64, level: f32) -> Option<Vec<Complex32>> {
    let sp = spec_cfg(wsjt_mode(m), 0, m.period());
    let secs = (sp.t0 + sp.nn as f64 * sp.sym_sec + 0.25).min(m.period());
    let mut out = vec![Complex32::default(); (secs * AUDIO_RATE) as usize];
    let amp = f64::from(level.clamp(0.0, 1.0));
    add_transmission(wsjt_mode(m), msg, hz, amp, AUDIO_RATE, sp.t0, 0, sp.period, &mut out).then_some(out)
}

/// A transmission ready in memory.
pub(crate) struct BurstPayload {
    buf: Vec<Complex32>,
    pos: usize,
    what: String,
}

impl Payload for BurstPayload {
    fn sample_rate(&self) -> f64 {
        AUDIO_RATE
    }
    fn fill(&mut self, out: &mut [Complex32]) -> usize {
        let n = out.len().min(self.buf.len() - self.pos);
        out[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
        self.pos += n;
        n
    }
    fn describe(&self) -> String {
        self.what.clone()
    }
}

/// Where the transmissions of the Operate page go. Saved without the
/// radio output switch, which is on only until the app closes.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct TxOut {
    pub target: Target,
    /// The folder of the IQ files.
    pub folder: Option<PathBuf>,
    pub radio_driver: String,
    pub radio_args: String,
    pub radio_rate: f64,
    /// The level of the audio, 0 ..= 1.
    pub level: f32,
    /// The power that the radio sends, W (for the licence check).
    pub power_w: f64,
    pub safety: SafetyConfig,
}

impl Default for TxOut {
    fn default() -> Self {
        TxOut {
            target: Target::DummyLoad,
            folder: None,
            radio_driver: String::new(),
            radio_args: String::new(),
            radio_rate: 1_000_000.0,
            level: 0.5,
            power_w: 5.0,
            safety: SafetyConfig::default(),
        }
    }
}

/// The rate of the dummy load and of the IQ file.
pub(crate) const SINK_RATE: f64 = 48_000.0;

/// What one transmission needs.
pub(crate) struct Burst {
    pub mode: SlotMode,
    pub msg: String,
    pub dial_hz: f64,
    pub audio_hz: f64,
    pub slot_start: f64,
    pub now: f64,
}

impl Burst {
    /// The samples from `now` to the end, or why the burst cannot go: a
    /// transmission that is more than a third gone is not sent.
    pub fn samples(&self, level: f32) -> Result<Vec<Complex32>, String> {
        let buf = render_slot(self.mode, &self.msg, self.audio_hz, level)
            .ok_or_else(|| format!("{} cannot carry \"{}\"", self.mode.name(), self.msg))?;
        let sp = spec_cfg(wsjt_mode(self.mode), 0, self.mode.period());
        let late = self.now - self.slot_start - sp.t0;
        let len = sp.nn as f64 * sp.sym_sec;
        if late > len / 3.0 {
            return Err(format!("too late in the slot ({late:.1} s)"));
        }
        let skip = (((self.now - self.slot_start).max(0.0)) * AUDIO_RATE) as usize;
        Ok(buf[skip.min(buf.len())..].to_vec())
    }

    /// The plan for the safety check: the signal from dial + audio to dial + audio + bandwidth.
    pub fn plan(&self, out: &TxOut, secs: f64) -> TxPlan {
        let lo = self.dial_hz + self.audio_hz;
        TxPlan {
            target: out.target,
            label: self.mode.name().into(),
            lo_hz: lo,
            hi_hz: lo + self.mode.bw_hz(),
            power_w: out.power_w,
            duration_s: Some(secs),
        }
    }
}

fn open_sink(out: &TxOut, b: &Burst) -> Result<Box<dyn Sink>, String> {
    Ok(match out.target {
        Target::DummyLoad => Box::new(DummyLoad::new(SINK_RATE, true)),
        Target::IqFile => {
            let base = rusty_air_sdr_tx::sink::file_base_name(b.mode.mode_id(), b.dial_hz, SINK_RATE);
            let path = rusty_air_sdr_tx::sink::file_path(&out.folder.clone().unwrap_or_default(), &base, FileFormat::SigmfCf32);
            let label = format!("{}: {}", b.mode.name(), b.msg);
            Box::new(IqFileSink::create(&path, FileFormat::SigmfCf32, SINK_RATE, b.dial_hz, &label, false).map_err(|e| e.to_string())?)
        }
        Target::Network => return Err("the Operate page does not send to the network".into()),
        Target::SoundCard => return Err("the Operate page does not send to the sound card; choose the radio, the dummy load or an IQ file".into()),
        Target::Radio => {
            #[cfg(test)]
            crate::hw_guard::refuse("a radio for transmit");
            let mut k = rusty_air_sdr_sdr::open_sink(&out.radio_driver, &out.radio_args, out.radio_rate).map_err(|e| e.to_string())?;
            k.set_center_frequency(b.dial_hz).map_err(|e| e.to_string())?;
            k
        }
    })
}

/// Check, open the sink and start. A refusal opens no sink.
pub(crate) fn start(out: &TxOut, b: &Burst, audit: Option<Arc<rusty_air_sdr_tx::safety::AuditLog>>) -> Result<TxSession, String> {
    let buf = b.samples(out.level)?;
    let secs = buf.len() as f64 / AUDIO_RATE;
    let plan = b.plan(out, secs);
    rusty_air_sdr_tx::safety::check(&out.safety, &plan, &[], 0.0).map_err(|e| e.to_string())?;
    let sink = open_sink(out, b)?;
    let what = format!("{} \"{}\" at {:.0} Hz", b.mode.name(), b.msg, b.audio_hz);
    let cfg =
        SessionConfig { target: out.target, label: plan.label.clone(), time_limit_s: Some(secs + 1.0), audit, ..SessionConfig::default() };
    rusty_air_sdr_tx::start_checked(&out.safety, &plan, sink, Box::new(BurstPayload { buf, pos: 0, what }), cfg).map_err(|e| e.to_string())
}
