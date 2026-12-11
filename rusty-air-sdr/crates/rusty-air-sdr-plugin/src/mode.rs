// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A mode of a plugin as a [`Receiver`]. The receiver owns one instance of
//! the plugin module. `process` copies the samples into the memory of the
//! plugin, calls `rusty_air_sdr_mode_process` with a fuel limit and takes what the
//! plugin reported. When the plugin fails, the receiver shows the reason in
//! its status and gives no more output; a reset (a retune) starts a new
//! instance.

use crate::manifest::{ModeEntry, check_value};
use crate::runtime::{Arg, Code, FUEL_CALL, FUEL_OPEN, Guest};
use rusty_air_sdr_core::{Complex32, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus};

/// Complex samples per call of the plugin.
const CHUNK: usize = 4096;
/// Fuel for one `rusty_air_sdr_mode_process` call: a fixed part and a part for each sample.
const FUEL_PROCESS: u64 = 20_000_000;
const FUEL_PER_SAMPLE: u64 = 20_000;
const BUF_IQ: usize = 0;
const BUF_KEY: usize = 1;
const BUF_VALUE: usize = 2;

/// The receiver of one plugin mode.
pub struct WasmReceiver {
    code: Code,
    entry: ModeEntry,
    index: usize,
    id: ModeId,
    guest: Option<Guest>,
    /// True when the plugin runs and has `rusty_air_sdr_mode_process`.
    process: bool,
    /// Why the plugin does not run; empty when it runs.
    error: String,
    params: Vec<Param>,
    tuning: (f64, f64),
    level_db: f32,
    decodes: u64,
    scratch: Vec<u8>,
}

impl WasmReceiver {
    /// A receiver for mode number `index` of the plugin. It never fails: a
    /// plugin that does not start gives a receiver that shows the reason.
    pub fn new(code: Code, entry: ModeEntry, index: usize) -> WasmReceiver {
        let params = entry
            .params
            .iter()
            .map(|p| Param {
                key: p.key.clone(),
                label: p.label.clone(),
                value: p.default.clone(),
                kind: p.kind.clone(),
            })
            .collect();
        let mut r = WasmReceiver {
            id: ModeId::intern(&entry.id),
            code,
            entry,
            index,
            guest: None,
            process: false,
            error: String::new(),
            params,
            tuning: (0.0, 0.0),
            level_db: -120.0,
            decodes: 0,
            scratch: Vec::new(),
        };
        r.start();
        r
    }

    /// Why the plugin does not run, or an empty text.
    pub fn error(&self) -> &str {
        &self.error
    }

    fn start(&mut self) {
        self.guest = None;
        self.process = false;
        self.error.clear();
        match self.open() {
            Ok(mut g) => {
                self.process = g.has("rusty_air_sdr_mode_process");
                if !self.process {
                    self.error = "the plugin does not export rusty_air_sdr_mode_process".into();
                }
                self.guest = Some(g);
            }
            Err(e) => self.fail(e),
        }
    }

    fn open(&self) -> std::result::Result<Guest, String> {
        let mut g = self.code.instance(self.id)?;
        let args = [
            Arg::I32(self.index as i32),
            Arg::F64(self.entry.sample_rate),
        ];
        let rc = g
            .call("rusty_air_sdr_mode_open", &args, FUEL_OPEN)?
            .ok_or("the plugin does not export rusty_air_sdr_mode_open")?;
        if rc != 0 {
            return Err(format!("rusty_air_sdr_mode_open gave the error {rc}"));
        }
        for p in &self.params {
            send_param(&mut g, &p.key, &p.value)?;
        }
        let tuning = [Arg::F64(self.tuning.0), Arg::F64(self.tuning.1)];
        g.call("rusty_air_sdr_mode_tuning", &tuning, FUEL_CALL)?;
        Ok(g)
    }

    fn fail(&mut self, why: String) {
        log::warn!("plugin mode {}: {why}", self.id);
        self.error = why;
        self.process = false;
    }

    /// Runs `f` on the instance when the plugin runs; an error stops the plugin.
    fn with_guest(&mut self, f: impl FnOnce(&mut Guest) -> std::result::Result<(), String>) {
        if !self.error.is_empty() {
            return;
        }
        if let Some(g) = &mut self.guest
            && let Err(e) = f(g)
        {
            self.fail(e);
        }
    }

    fn take_output(&mut self, out: &mut RxOutput) {
        if let Some(g) = &mut self.guest {
            self.decodes += g.host().out.drain_into(out);
        }
    }
}

/// Gives a setting to the plugin. Returns the result of the plugin (0: accepted), or 0 when
/// the plugin has no `rusty_air_sdr_mode_param`.
fn send_param(g: &mut Guest, key: &str, value: &str) -> std::result::Result<i32, String> {
    let kp = g.buffer(BUF_KEY, key.len())?;
    let vp = g.buffer(BUF_VALUE, value.len())?;
    g.write(kp, key.as_bytes())?;
    g.write(vp, value.as_bytes())?;
    let args = [kp as i32, key.len() as i32, vp as i32, value.len() as i32].map(Arg::I32);
    Ok(g.call("rusty_air_sdr_mode_param", &args, FUEL_CALL)?.unwrap_or(0))
}

impl Receiver for WasmReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let power = iq
            .iter()
            .map(|c| f64::from(c.norm_sqr()))
            .filter(|p| p.is_finite())
            .sum::<f64>();
        self.level_db = (10.0 * (power / iq.len() as f64).max(1e-12).log10()) as f32;
        if !self.process {
            return;
        }
        for chunk in iq.chunks(CHUNK) {
            self.scratch.clear();
            for c in chunk {
                // a plugin never gets a number that is not finite
                let (re, im) = if c.re.is_finite() && c.im.is_finite() {
                    (c.re, c.im)
                } else {
                    (0.0, 0.0)
                };
                self.scratch.extend_from_slice(&re.to_le_bytes());
                self.scratch.extend_from_slice(&im.to_le_bytes());
            }
            let scratch = std::mem::take(&mut self.scratch);
            let fuel = FUEL_PROCESS + FUEL_PER_SAMPLE * chunk.len() as u64;
            self.with_guest(|g| {
                let p = g.buffer(BUF_IQ, scratch.len())?;
                g.write(p, &scratch)?;
                let args = [Arg::I32(p as i32), Arg::I32(chunk.len() as i32)];
                g.call("rusty_air_sdr_mode_process", &args, fuel).map(|_| ())
            });
            self.scratch = scratch;
            if !self.error.is_empty() {
                break;
            }
        }
        self.take_output(out);
    }

    fn status(&self) -> RxStatus {
        let (text, locked, snr_db) = match (&self.guest, self.error.is_empty()) {
            (Some(g), true) => g_out(g),
            _ => (format!("plugin stopped: {}", self.error), false, None),
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        if !self.error.is_empty() || self.guest.is_none() {
            // a new instance: the user can try again with a retune
            self.start();
            return;
        }
        self.with_guest(|g| {
            g.host().out.forget();
            g.call("rusty_air_sdr_mode_reset", &[], FUEL_CALL).map(|_| ())
        });
    }

    fn params(&self) -> Vec<Param> {
        self.params.clone()
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let Some(i) = self.params.iter().position(|p| p.key == key) else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        check_value(&self.params[i].kind, value).map_err(Error::Unsupported)?;
        let mut refused = false;
        self.with_guest(|g| {
            refused = send_param(g, key, value)? != 0;
            Ok(())
        });
        if refused {
            return Err(Error::Unsupported(format!(
                "the plugin refused {key} = \"{value}\""
            )));
        }
        self.params[i].value = value.to_owned();
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        if !center.is_finite() || !offset.is_finite() {
            return;
        }
        self.tuning = (center, offset);
        self.with_guest(|g| {
            g.call(
                "rusty_air_sdr_mode_tuning",
                &[Arg::F64(center), Arg::F64(offset)],
                FUEL_CALL,
            )
            .map(|_| ())
        });
    }

    fn flush(&mut self) -> RxOutput {
        let mut out = RxOutput::default();
        self.with_guest(|g| g.call("rusty_air_sdr_mode_flush", &[], FUEL_OPEN).map(|_| ()));
        self.take_output(&mut out);
        out
    }
}

/// The status that the plugin gave last: text, lock, SNR.
fn g_out(g: &Guest) -> (String, bool, Option<f32>) {
    let o = g.out();
    (o.status.clone(), o.locked, o.snr_db)
}
