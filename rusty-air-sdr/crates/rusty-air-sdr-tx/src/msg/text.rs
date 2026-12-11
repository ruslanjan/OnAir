// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The text modes: CW, PSK, RTTY and the fldigi keyboard modes, from the generators of their mode crates
//! with the operator's text and without noise.

use super::forms::{PSK_MODES, RTTY_BAUDS};
use super::{GenPayload, MsgForm, Values};
use crate::payload::Payload;
use rusty_air_sdr_mode_cw::cw::signal::{CwGen, CwSignal};
use rusty_air_sdr_mode_cw::psk::signal::{PskGen, PskSignal, steps};
use rusty_air_sdr_mode_cw::psk::{Modulation as PskMod, baud};
use rusty_air_sdr_mode_fldigi::kbd::{Family, KbdConfig, KbdGen, TxConfig};
use rusty_air_sdr_mode_fldigi::rtty::RttyGen;

/// The peak level of a message signal (the output stage trims and limits it after this).
const AMP: f64 = 0.7;
/// The silence before and after a message sent once, s.
const LEAD_S: f64 = 0.2;
const TAIL_S: f64 = 0.3;

fn need_text(t: &str) -> Result<String, String> {
    let t = t.trim();
    if t.is_empty() {
        Err("type a message first".into())
    } else {
        Ok(t.to_owned())
    }
}

fn len_of(secs: f64, rate: f64) -> u64 {
    (secs * rate).ceil() as u64
}

pub(super) fn cw(form: &MsgForm, v: &Values, rate: f64) -> Result<Box<dyn Payload>, String> {
    let text = need_text(form.text(v, "text"))?.to_ascii_uppercase();
    let wpm = form.int(v, "wpm")? as f64;
    let repeat = form.repeat(v);
    // CwGen sets the amplitude from an SNR against a reference noise of 0.02 in 500 Hz
    let snr_db = 10.0 * (AMP * AMP * rate / (2.0 * 0.02 * 0.02 * 500.0)).log10();
    let s = CwSignal {
        offset_hz: 0.0,
        wpm,
        text,
        snr_db,
        start_sec: LEAD_S,
        pause_sec: 2.0,
        repeat,
        ..CwSignal::default()
    };
    let len = (!repeat).then(|| len_of(LEAD_S + CwGen::message_sec(&s) + TAIL_S, rate));
    let label = format!("CW {wpm:.0} WPM");
    Ok(Box::new(GenPayload::new(
        Box::new(CwGen::new(rate, vec![s], 0.0, 1)),
        rate,
        len,
        1.0,
        &label,
    )))
}

fn psk_mod(i: usize) -> PskMod {
    [
        PskMod::Bpsk31,
        PskMod::Bpsk63,
        PskMod::Qpsk31,
        PskMod::Qpsk63,
        PskMod::Bpsk125,
        PskMod::Bpsk250,
        PskMod::Qpsk125,
    ][i.min(6)]
}

pub(super) fn psk(form: &MsgForm, v: &Values, rate: f64) -> Result<Box<dyn Payload>, String> {
    let text = need_text(form.text(v, "text"))?;
    let i = form.choice(v, "modulation");
    let mode = psk_mod(i);
    let repeat = form.repeat(v);
    let snr_db = 10.0 * (AMP * AMP * rate / (2.0 * 0.02 * 0.02 * baud(mode))).log10();
    let s = PskSignal {
        offset_hz: form.int(v, "audio_hz")? as f64,
        mode,
        text: format!("{text}\n"),
        snr_db,
        start_sec: LEAD_S,
        idle_sec: 0.4,
        pause_sec: 1.0,
        repeat,
        drift_hz_per_min: 0.0,
        clock_ppm: 0.0,
    };
    let len =
        (!repeat).then(|| len_of(LEAD_S + steps(&s).len() as f64 / baud(mode) + TAIL_S, rate));
    let label = PSK_MODES[i.min(PSK_MODES.len() - 1)];
    Ok(Box::new(GenPayload::new(
        Box::new(PskGen::new(rate, vec![s], 0.0, 1)),
        rate,
        len,
        1.0,
        label,
    )))
}

/// Bits of one RTTY sending (the generator's 20 mark bits, start, 5 data and 1.5 stop bits a character, a
/// shift where letters and figures change, then 20 mark bits). The figures are the digits and the signs.
fn rtty_bits(text: &str) -> f64 {
    let mut chars = 1.0; // the first LTRS
    let mut figs = false;
    for c in text.bytes() {
        if c == b'\n' {
            chars += 2.0;
            continue;
        }
        if c == b' ' {
            chars += 1.0;
            continue;
        }
        let f = !c.is_ascii_alphabetic();
        if f != figs {
            chars += 1.0;
            figs = f;
        }
        chars += 1.0;
    }
    20.0 + 7.5 * chars + 20.0
}

pub(super) fn rtty(form: &MsgForm, v: &Values, rate: f64) -> Result<Box<dyn Payload>, String> {
    let text = format!(
        "{}\n",
        need_text(form.text(v, "text"))?.to_ascii_uppercase()
    );
    let b = form.choice(v, "baud");
    let shift = form.choice(v, "shift");
    let reverse = form.choice(v, "polarity") == 1;
    let baud: f64 = RTTY_BAUDS[b.min(RTTY_BAUDS.len() - 1)]
        .parse()
        .unwrap_or(45.45);
    // the generator plays the text and its 20 mark bits at each end again and again: once is one pass
    let len = (!form.repeat(v)).then(|| len_of(rtty_bits(&text) / baud + 0.05, rate));
    let g = RttyGen::new(b, shift, reverse, 2125.0, &text);
    Ok(Box::new(GenPayload::new(
        Box::new(g),
        rate,
        len,
        (AMP / 0.5) as f32,
        &format!("RTTY {baud} Bd"),
    )))
}

fn family(mode: &str) -> Family {
    match mode {
        "contestia" => Family::Contestia,
        "mfsk" => Family::Mfsk,
        "thor" => Family::Thor,
        "dominoex" => Family::Dominoex,
        "hellschreiber" => Family::Hell,
        _ => Family::Olivia,
    }
}

pub(super) fn kbd(form: &MsgForm, v: &Values, _rate: f64) -> Result<Box<dyn Payload>, String> {
    let text = need_text(form.text(v, "text"))?;
    let fam = family(form.mode);
    let mut c = TxConfig::new(KbdConfig::new(fam));
    c.text = format!("{text}\n");
    c.amp = AMP;
    let g = KbdGen::new(c);
    // the generators of these modes make their samples at the rate of the mode crate
    Ok(Box::new(GenPayload::new(
        Box::new(g),
        rusty_air_sdr_mode_fldigi::common::RATE,
        None,
        1.0,
        form.mode,
    )))
}
