// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! An AX.25 UI frame (APRS and packet radio) as Bell 202 AFSK (1200 baud, 1200 / 2200 Hz) on FM with 3 kHz
//! deviation (after the APRS test signal of `rusty-air-sdr-modes`).

use super::{BufPayload, MsgForm, Values};
use crate::payload::Payload;
use rusty_air_sdr_ax25::frame::fcs;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;
use std::sync::Arc;

const BAUD: f64 = 1200.0;
const DEV_HZ: f64 = 3000.0;
const PREAMBLE_FLAGS: usize = 32;
const TAIL_FLAGS: usize = 3;
const AMP: f32 = 0.7;

/// A call sign with an optional SSID ("N0CALL-9"): Err when it cannot go in an address field.
fn split_call(s: &str) -> Result<(String, u8), String> {
    let s = s.trim().to_ascii_uppercase();
    let (c, ssid) = match s.split_once('-') {
        Some((c, x)) => (
            c.to_owned(),
            x.parse::<u8>()
                .map_err(|_| format!("\"{s}\": the SSID is not 0 to 15"))?,
        ),
        None => (s.clone(), 0),
    };
    if c.is_empty() || c.len() > 6 || !c.bytes().all(|b| b.is_ascii_alphanumeric()) || ssid > 15 {
        return Err(format!(
            "\"{s}\" is not a call sign of 1 to 6 letters and digits with an SSID of 0 to 15"
        ));
    }
    Ok((c, ssid))
}

fn put_addr(o: &mut Vec<u8>, call: &str, last: bool) -> Result<(), String> {
    let (c, ssid) = split_call(call)?;
    let b = c.as_bytes();
    for i in 0..6 {
        o.push(b.get(i).copied().unwrap_or(b' ') << 1);
    }
    o.push(0x60 | ((ssid & 0x0F) << 1) | u8::from(last));
    Ok(())
}

/// The bytes of a UI frame with its FCS. `path` are the digipeaters.
pub fn ax25_frame(from: &str, to: &str, path: &[&str], info: &str) -> Result<Vec<u8>, String> {
    if path.len() > 8 {
        return Err("at most 8 digipeaters".into());
    }
    let mut o = Vec::with_capacity(32 + info.len());
    put_addr(&mut o, to, false)?;
    put_addr(&mut o, from, path.is_empty())?;
    for (i, c) in path.iter().enumerate() {
        put_addr(&mut o, c, i + 1 == path.len())?;
    }
    o.extend_from_slice(&[0x03, 0xF0]);
    o.extend_from_slice(info.as_bytes());
    let c = fcs(&o);
    o.extend_from_slice(&c.to_le_bytes());
    Ok(o)
}

/// HDLC (flags, bit stuffing, least significant bit first) and NRZI: the line levels.
pub fn hdlc_nrzi(bytes: &[u8], pre: usize, post: usize) -> Vec<u8> {
    let flag = [0u8, 1, 1, 1, 1, 1, 1, 0];
    let mut v = Vec::with_capacity(bytes.len() * 10 + (pre + post) * 8);
    (0..pre).for_each(|_| v.extend_from_slice(&flag));
    let mut ones = 0;
    for &b in bytes {
        for k in 0..8 {
            let bit = (b >> k) & 1;
            v.push(bit);
            ones = if bit == 1 { ones + 1 } else { 0 };
            if ones == 5 {
                v.push(0);
                ones = 0;
            }
        }
    }
    (0..post).for_each(|_| v.extend_from_slice(&flag));
    let mut lv = 1u8;
    v.iter()
        .map(|&b| {
            if b == 0 {
                lv ^= 1;
            }
            lv
        })
        .collect()
}

/// AFSK on FM of the line levels, with silence before and after.
pub fn afsk_fm(levels: &[u8], rate: f64) -> Vec<Complex32> {
    let lead = (0.1 * rate) as usize;
    let n = (levels.len() as f64 * rate / BAUD).ceil() as usize;
    let mut out = vec![Complex32::default(); lead];
    let (mut theta, mut tone) = (0.0f64, 0.0f64);
    for i in 0..n {
        let k = ((i as f64 * BAUD / rate) as usize).min(levels.len() - 1);
        let f = if levels[k] != 0 { 1200.0 } else { 2200.0 };
        tone = (tone + 2.0 * PI * f / rate) % (2.0 * PI);
        theta = (theta + 2.0 * PI * DEV_HZ * tone.sin() / rate) % (2.0 * PI);
        out.push(Complex32::new(theta.cos() as f32, theta.sin() as f32) * AMP);
    }
    out.extend(std::iter::repeat_n(Complex32::default(), lead));
    out
}

pub(super) fn build(form: &MsgForm, v: &Values, rate: f64) -> Result<Box<dyn Payload>, String> {
    let info = form.text(v, "info");
    if info.is_empty() {
        return Err("type the information field first".into());
    }
    if !info.is_ascii() {
        return Err("the information field takes ASCII characters only".into());
    }
    let path: Vec<&str> = form
        .text(v, "path")
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .collect();
    let from = form.text(v, "from");
    let frame = ax25_frame(from, form.text(v, "to"), &path, info)?;
    let mut x = afsk_fm(&hdlc_nrzi(&frame, PREAMBLE_FLAGS, TAIL_FLAGS), rate);
    let repeat = form.repeat(v);
    if repeat {
        // a station that beacons waits; one frame every 10 s at most
        x.extend(std::iter::repeat_n(
            Complex32::default(),
            (10.0 * rate) as usize,
        ));
    }
    Ok(Box::new(BufPayload::new(
        Arc::new(x),
        rate,
        repeat,
        &format!("AX.25 from {}", from.trim()),
    )))
}
