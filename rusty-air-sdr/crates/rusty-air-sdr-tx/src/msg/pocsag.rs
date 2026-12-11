// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A POCSAG page (ITU-R M.584-2, after `core/src/pager/pager_gen.cpp`): the preamble, batches of a sync word and
//! 16 code words, 2FSK with 4.5 kHz deviation (a 1 is the lower frequency).

use super::{BufPayload, MsgForm, Values};
use crate::payload::Payload;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_pager::bch::encode_word;
use rusty_air_sdr_pager::pocsag::IDLE;
use rusty_air_sdr_pager::text::NUM_POCSAG;
use std::f64::consts::PI;
use std::sync::Arc;

const SYNC: u32 = 0x7CD2_15D8;
const PREAMBLE_BITS: usize = 576;
const DEVIATION_HZ: f64 = 4500.0;
const AMP: f32 = 0.7;

/// The kind of a page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PageKind {
    Alpha,
    Numeric,
    Tone,
}

/// The bits of one transmission with one page.
pub fn page_bits(ric: u32, func: u32, kind: PageKind, text: &str) -> Vec<u8> {
    let mut words: Vec<u32> = vec![IDLE; 2 * (ric & 7) as usize];
    words.push(encode_word((((ric >> 3) & 0x3FFFF) << 2) | (func & 3)));
    let mut bits: Vec<u8> = Vec::new();
    match kind {
        PageKind::Numeric => {
            for ch in text.bytes() {
                let d = NUM_POCSAG.iter().position(|&c| c == ch).unwrap_or(12);
                bits.extend((0..4).map(|k| ((d >> k) & 1) as u8));
            }
            while bits.is_empty() || !bits.len().is_multiple_of(20) {
                bits.extend((0..4).map(|k| ((12 >> k) & 1) as u8));
            }
        }
        PageKind::Alpha => {
            for ch in text
                .bytes()
                .filter(u8::is_ascii)
                .chain(std::iter::once(4u8))
            {
                bits.extend((0..7).map(|k| (ch >> k) & 1));
            }
            while !bits.len().is_multiple_of(20) {
                bits.push(0);
            }
        }
        PageKind::Tone => {}
    }
    for chunk in bits.chunks(20) {
        let mut d = 1u32 << 20;
        for (k, &b) in chunk.iter().enumerate() {
            d |= u32::from(b) << (19 - k);
        }
        words.push(encode_word(d));
    }
    // an idle word ends the message; then fill the last batch
    words.push(IDLE);
    while !words.len().is_multiple_of(16) {
        words.push(IDLE);
    }
    let mut out: Vec<u8> = (0..PREAMBLE_BITS).map(|i| ((i & 1) ^ 1) as u8).collect();
    let mut put32 = |w: u32| out.extend((0..32).rev().map(|i| ((w >> i) & 1) as u8));
    for batch in words.chunks(16) {
        put32(SYNC);
        batch.iter().for_each(|&w| put32(w));
    }
    out
}

/// 2FSK of the bits at `baud`, with silence before and after.
pub fn modulate(bits: &[u8], baud: f64, rate: f64) -> Vec<Complex32> {
    let lead = (0.1 * rate) as usize;
    let n = (bits.len() as f64 * rate / baud).ceil() as usize;
    let mut out = vec![Complex32::default(); lead];
    out.reserve(n + 2 * lead);
    let mut ph = 0.0f64;
    let ramp = (0.002 * rate).max(1.0);
    for i in 0..n {
        let k = ((i as f64 * baud / rate) as usize).min(bits.len() - 1);
        let f = if bits[k] != 0 {
            -DEVIATION_HZ
        } else {
            DEVIATION_HZ
        };
        ph = (ph + 2.0 * PI * f / rate) % (2.0 * PI);
        let env = ((i as f64 / ramp).min((n - i) as f64 / ramp)).clamp(0.0, 1.0) as f32;
        out.push(Complex32::new(ph.cos() as f32, ph.sin() as f32) * (AMP * env));
    }
    out.extend(std::iter::repeat_n(Complex32::default(), lead));
    out
}

pub(super) fn build(form: &MsgForm, v: &Values, rate: f64) -> Result<Box<dyn Payload>, String> {
    let ric = form.int(v, "capcode")? as u32;
    let func = form.int(v, "function")? as u32;
    let kind = [PageKind::Alpha, PageKind::Numeric, PageKind::Tone][form.choice(v, "kind").min(2)];
    let text = form.text(v, "text");
    if kind != PageKind::Tone && text.trim().is_empty() {
        return Err("type the text of the page first".into());
    }
    if kind == PageKind::Numeric
        && let Some(c) = text.bytes().find(|c| !NUM_POCSAG.contains(c))
    {
        return Err(format!("a numeric page cannot hold \"{}\"", c as char));
    }
    let baud = [512.0, 1200.0, 2400.0][form.choice(v, "baud").min(2)];
    let mut x = modulate(&page_bits(ric, func, kind, text), baud, rate);
    if form.repeat(v) {
        x.extend(std::iter::repeat_n(Complex32::default(), rate as usize));
    }
    let label = format!("POCSAG {baud:.0} to {ric}");
    Ok(Box::new(BufPayload::new(
        Arc::new(x),
        rate,
        form.repeat(v),
        &label,
    )))
}
