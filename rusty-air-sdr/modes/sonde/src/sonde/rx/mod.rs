// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radiosonde receiver. Every 0.5 s a spectrum of the input (256 bins, 32 blocks) gives the noise floor (its median) and the
//! strongest carrier; one channel follows it: mixer, decimation to 96 kHz through a 10 kHz filter (and a 4.5 kHz one for the
//! +-2.4 kHz types), carrier presence against the noise floor, FM discriminator with a slow AFC, and one symbol slicer per
//! (rate, slicer kind, filter) that feeds the decoders of every type until one locks. Above 1 GHz (LMS6-1680) the channel stays
//! at 192 kHz with an 85 kHz filter.
//! Outputs: one decode per good frame (with its position), a table of the sondes heard with their last position and ascent
//! rate, and the status.

use super::bits::{BitDecoder, Fix};
use super::dsp::{SymbolChain, kaiser_lowpass};
use super::geo::fmt_utc;
use super::{ID, Kind, RATE};
use crate::util::clean;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

mod channel;
mod sonde_rx;
mod sonde_rx_receiver;

const FFT_N: usize = 256;
const SEARCH_BLOCKS: usize = 32;
const SEARCH_PERIOD_S: f64 = 0.5;
const MAX_SONDES: usize = 16;
const CHAN_NOISE_BW: f64 = 20000.0;
const NARROW_CUT: f64 = 4500.0;
const NARROW_NOISE_BW: f64 = 2.0 * NARROW_CUT;

struct Dec {
    d: Box<dyn BitDecoder>,
    kind: Kind,
    chain: usize,
}

struct Channel {
    lband: bool,
    fs2: f64,
    freq: f64,
    freq0: f64,
    mixer: Mixer,
    dec_w: FirDecimator<Complex32>,
    dec_n: Option<FirDecimator<Complex32>>,
    b_mix: Vec<Complex32>,
    b_w: Vec<Complex32>,
    b_n: Vec<Complex32>,
    prev_y: Complex32,
    prev_yn: Complex32,
    p_avg: f32,
    p_avg_n: f32,
    pn: f64,
    pn_n: f64,
    present: bool,
    dc: f32,
    dc_cnt: f64,
    dcn: f32,
    dcn_cnt: f64,
    dc_tau: f64,
    a_p: f32,
    afc_sum: f64,
    afc_cnt: usize,
    afc_len: usize,
    last_present_t: f64,
    decs: Vec<Dec>,
    chains: Vec<SymbolChain>,
    chain_narrow: Vec<bool>,
    chain_soft: Vec<bool>,
    syms: Vec<Vec<u8>>,
    softs: Vec<Vec<f32>>,
    sym_t: Vec<f64>,
    locked: Option<Kind>,
    last_fix_t: f64,
    created_t: f64,
    key: String,
}

#[derive(Clone, Debug, Default)]
struct SondeRec {
    key: String,
    typ: String,
    subtype: String,
    serial: String,
    frames_ok: u64,
    frames_bad: u64,
    last_t: f64,
    pos: Option<(f64, f64, f64)>,
    max_alt: f64,
    ascent: Option<f64>,
    h_speed: Option<f64>,
    heading: Option<f64>,
    prev_alt: Option<(f64, f64)>,
    temp: Option<f64>,
    rh: Option<f64>,
    pressure: Option<f64>,
    batt: Option<f64>,
    sats: i32,
    freq_hz: f64,
    utc: Option<f64>,
    note: String,
}

pub struct SondeRx {
    center: f64,
    lband: bool,
    only: Option<Kind>,
    tones: bool,
    n: u64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    win_sq: f64,
    blk: Vec<Complex32>,
    fill: usize,
    acc: Vec<f64>,
    blocks_left: usize,
    capturing: bool,
    next_search_at: u64,
    noise_var: f64,
    snr_db: f32,
    level_db: f32,
    ch: Channel,
    sondes: Vec<SondeRec>,
    frames_ok: u64,
    frames_bad: u64,
    last_decode_t: f64,
    last_text: String,
    work: Vec<Complex32>,
    fixes: Vec<(Kind, Fix, f64)>,
    recent: VecDeque<String>,
}
