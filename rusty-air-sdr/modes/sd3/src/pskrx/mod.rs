// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The PSK demodulator mode (experimental), a port of core/src/pskdsp/pskdsp_rx.cpp: a general BPSK / QPSK / OQPSK / 8PSK
//! demodulator with a blind analyser, for PSK signals of any symbol rate the channel holds.
//!
//! The last seconds of the span are kept, and while nothing is locked the analyser looks at them twice a second: the signal
//! nearest the dial, its symbol rate, order, pulse shape and carrier (a narrow signal in a wide span is zoomed in on and looked at
//! over a longer time). Once it locks, a channel is cut around the carrier at about six samples per symbol and demodulated
//! continuously, starting from the analysed block so a burst is not lost; the carrier is followed through the Doppler of a pass.
//! The bits go through the chosen differential decoding / descrambler and a sync-word hunt; with a sync word, the bits between
//! two sync words are listed as a frame. When the constellation stays bad for a few seconds the receiver searches again.
//! Checked only against generated signals, as the C++ was.

use crate::pskd::*;
use rusty_air_sdr_core::{
    Complex32 as Cf, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::f64::consts::PI;

mod analyse_now;
mod hist;
mod receiver_impl;

pub const ID: &str = "psk_demodulator_experimental";
/// The receiver's input rate (the span is 200 kHz of it).
pub const RATE: f64 = 250e3;

#[derive(Clone, Debug)]
pub struct Settings {
    pub order: Order,
    /// 0: found by the analyser.
    pub baud: f64,
    /// -2 automatic, -1 rectangular, 0..1 RRC.
    pub alpha: f64,
    /// 0: automatic (200 kHz or 80 % of the rate).
    pub span_hz: f64,
    pub snap: bool,
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: String,
    pub invert: bool,
    pub follow: bool,
}

/// A window of the newest samples.
#[derive(Default)]
struct Hist {
    v: Vec<Cf>,
    cap: usize,
}

pub struct PskReceiver {
    rate: f64,
    cfg: Settings,
    sync_bits: Bits,
    front: Option<Channeliser>,
    front_rate: f64,
    span: f64,
    hist_f: Hist,
    zoom_on: bool,
    zoom_misses: u32,
    zoom: Channeliser,
    zoom_rate: f64,
    zoom_offset: f64,
    zoom_pass: f64,
    hist_z: Hist,
    locked: bool,
    via_zoom: bool,
    chan: Channeliser,
    demod: Demod,
    bitdec: BitDecoder,
    order: Order,
    baud: f64,
    bad_checks: u32,
    n_in: u64,
    next_analyse: u64,
    next_track: u64,
    power: f64,
    n_power: u64,
    level_db: f32,
    next_tab: f64,
    // results
    state: u8,
    status: String,
    cfo_hz: f64,
    ebn0_db: f64,
    evm: f64,
    analyses: u64,
    last: Option<Analysis>,
    symbols: u64,
    bits_total: u64,
    syncs: u64,
    tail: Bits,
    frame: Option<Bits>,
    frames: u64,
    events: Vec<Decode>,
    budget: f64,
    budget_t: f64,
    s_f: Vec<Cf>,
    s_z: Vec<Cf>,
    s_c: Vec<Cf>,
}

// ------------------------------------------------------------------ test signal

#[derive(Clone, Debug)]
pub struct PskGenCfg {
    pub order: Order,
    pub baud: f64,
    /// <= 0: rectangular.
    pub alpha: f64,
    pub diff: Diff,
    pub scr: Scrambler,
    /// Es/N0 in the symbol rate's bandwidth.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Hz/s, a ramp from -60 s to +60 s and again.
    pub doppler: f64,
    pub clock_ppm: f64,
}

/// Frames with the sync word 1ACFFC1D and a 960-bit payload, looped (about 3 s), at the dial.
pub struct PskGen {
    fs: f64,
    looped: Vec<Cf>,
    pub payloads: Vec<Bits>,
    step: f64,
    pos: f64,
    cfo: f64,
    dopp: f64,
    ph: f64,
    time: f64,
    sigma: f32,
    rng: rusty_air_sdr_mode_wxsat::util::Rng,
}
