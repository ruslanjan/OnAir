// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The WSJT modes (FT8, FT4, WSPR, JT65, ...): one transmission of the operator's message in a slot, from the
//! encoder of the `wsjt` mode crate. The transmission waits for the next UTC slot when the form asks for it.

use super::{BufPayload, MsgForm, Values};
use crate::payload::Payload;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_wsjt::common::AUDIO_RATE;
use rusty_air_sdr_mode_wsjt::signal::add_transmission;
use rusty_air_sdr_mode_wsjt::wave::{Mode, spec_cfg};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

const AMP: f64 = 0.7;

/// The encoder mode of a registry id.
pub(super) fn mode_of(id: &str) -> Option<Mode> {
    Some(match id {
        "ft8" => Mode::Ft8,
        "ft4" => Mode::Ft4,
        "ft2" => Mode::Ft2,
        "wspr" => Mode::Wspr,
        "jt65" => Mode::Jt65,
        "jt9" => Mode::Jt9,
        "q65" => Mode::Q65,
        "fst4" => Mode::Fst4,
        "msk144" => Mode::Msk144,
        "jt4" => Mode::Jt4,
        _ => return None,
    })
}

/// The message text of the form.
pub(super) fn message(form: &MsgForm, v: &Values) -> Result<String, String> {
    let m = if form.mode == "wspr" {
        let call = form.text(v, "call").trim().to_ascii_uppercase();
        let grid = form.text(v, "grid").trim().to_ascii_uppercase();
        format!("{call} {grid} {}", form.int(v, "dbm")?)
    } else {
        form.text(v, "text").trim().to_ascii_uppercase()
    };
    if m.trim().is_empty() {
        Err("type a message first".into())
    } else {
        Ok(m)
    }
}

/// Seconds until the next slot of `period` starts (UTC).
pub fn wait_for_slot(now_s: f64, period: f64) -> f64 {
    let into = now_s.rem_euclid(period);
    if into < 1e-3 { 0.0 } else { period - into }
}

pub(super) fn build(
    form: &MsgForm,
    v: &Values,
    _rate: f64,
    align_utc: bool,
) -> Result<Box<dyn Payload>, String> {
    let mode = mode_of(form.mode).ok_or("not a WSJT mode")?;
    let msg = message(form, v)?;
    let hz = form.int(v, "audio_hz")? as f64;
    let sp = spec_cfg(mode, 0, 0.0);
    let n = (sp.period * AUDIO_RATE).round() as usize;
    let mut slot = vec![Complex32::default(); n];
    let start = if mode == Mode::Msk144 { 0.0 } else { sp.t0 };
    if !add_transmission(
        mode, &msg, hz, AMP, AUDIO_RATE, start, 0, sp.period, &mut slot,
    ) {
        return Err(format!("\"{msg}\" cannot be encoded in {}", mode.name()));
    }
    let lead = if align_utc && form.choice(v, "start") == 0 {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64());
        (wait_for_slot(now, sp.period) * AUDIO_RATE) as usize
    } else {
        0
    };
    let label = format!("{} \"{msg}\"", mode.name());
    Ok(Box::new(
        BufPayload::new(Arc::new(slot), AUDIO_RATE, form.repeat(v), &label).with_lead(lead),
    ))
}
