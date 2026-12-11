// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS receiver: both AIS channels from one 96 kHz stream centred between them.
//!
//! Port of the front end and burst detector of `core/src/ais/ais_rx.cpp`:
//! per channel, mix to 0 Hz, low-pass and decimate to 48 kHz (5 samples per
//! bit), channel filter; a power detector against a tracked noise floor finds
//! each burst, which is cut out of a ring of samples and decoded offline by
//! [`super::collide::decode_collided`] (bursts on top of each other, satellite
//! Doppler; `collide_rx.rs`). Good frames go through the message layer of
//! `rusty_air_sdr_proto` (FCS already checked by the HDLC layer, then the message
//! length and MMSI plausibility checks).

use super::phy::{self, WORK_RATE};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{ComplexFir, FirDecimator, Mixer};
use rusty_air_sdr_proto::mmsi::acceptable_ais;
use rusty_air_sdr_proto::msg::{Msg, decode_message};
use rusty_air_sdr_proto::nmea;
use std::collections::VecDeque;

mod collide_rx;
mod receiver;

#[cfg(test)]
pub(crate) use receiver::to_nmea;

const IN_RATE: f64 = 96_000.0;
const CHAN_HZ: f64 = 25_000.0;
const KW: usize = 24; // power smoothing: 0.5 ms
const RING: usize = 16_384;
const MAX_BURST: u64 = 7200; // 150 ms
const PRE: u64 = 480;
const POST: u64 = 120;
const BLOCK: usize = 960; // noise blocks of 20 ms
const BLOCKS: usize = 64;
const ON: f64 = 2.0; // burst starts 3 dB above the noise
const END_ABS: f64 = 1.5;
const END_REL: f64 = 0.08;
const LOCK_SAMPLES: u64 = 10 * 48_000;

#[derive(Clone, Copy)]
struct Pending {
    start: u64,
    end: u64,
    decode_at: u64,
}

struct Chan {
    letter: char,
    mixer: Mixer,
    dec: FirDecimator<Complex32>,
    filt: ComplexFir,
    ring: Vec<Complex32>,
    total: u64,
    delay: [f64; KW],
    sum_w: f64,
    blk_sum: f64,
    blk_n: usize,
    blk_taint: bool,
    blocks: VecDeque<f64>,
    nf: f64,
    nf_known: bool,
    active: bool,
    start: u64,
    peak: f64,
    low: u32,
    pend: VecDeque<Pending>,
    bursts: u64,
    good: u64,
}

/// The AIS receiver.
pub struct AisReceiver {
    ch: [Chan; 2],
    narrow: Vec<f32>,
    tmp: Vec<Complex32>,
    mixed: Vec<Complex32>,
    dec: Vec<Complex32>,
    level_db: f32,
    snr_ema: Option<f32>,
    decodes: u64,
    last_good: Option<u64>,
    nmea_seq: u32,
    /// Successive cancellation of bursts on top of each other (the C++ `collisionCancel`, on by default).
    pub collision_cancel: bool,
    /// Satellite mode (the C++ `setSatelliteMode`, off by default).
    satellite: bool,
    /// The channel filter at 48 kHz (the cancelled bursts go through it).
    chan_taps: Vec<f32>,
    /// Satellite mode: the frequencies of the bursts heard lately, per channel.
    dop: [super::collide::DopplerTracker; 2],
    /// Frames found only by the collision search.
    recovered: u64,
}

const NAV_STATUS: [&str; 16] = [
    "under way using engine",
    "at anchor",
    "not under command",
    "restricted manoeuvrability",
    "constrained by draught",
    "moored",
    "aground",
    "engaged in fishing",
    "under way sailing",
    "reserved (HSC)",
    "reserved (WIG)",
    "towing astern",
    "pushing ahead",
    "reserved",
    "AIS-SART",
    "not defined",
];
