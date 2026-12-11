// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generic PSK demodulator and analyser (BPSK / QPSK / OQPSK / 8PSK), a port of core/src/pskdsp (pskdsp_channel, pskdsp_dsp,
//! pskdsp_analyse, pskdsp_bits, pskdsp_gen) and the FFT / PSD / channelise helpers it took from Signal Lab.
//!
//! * channel: the strongest (or the nearest) narrow signal in a span, its carrier and widths, zooming in for narrow signals;
//! * analyse: blind symbol rate (the |x|^2 line, x^2 / x^4 side lines, the OQPSK line pairs, refined by the timing loop), modulation
//!   order (power-law lines, then a trial demodulation per order), pulse shape, carrier, Doppler, MER / Es/N0 / Eb/N0;
//! * demod: streaming channeliser (mixer, CIC, FIR), matched filter, Gardner timing with cubic interpolation, a decision-directed
//!   Costas loop with an FLL assist;
//! * bits: Gray demapping, differential decoding, G3RUH and CCSDS descramblers, a sync-word hunt that resolves the phase ambiguity;
//! * gen: test signals with a known payload.

use rusty_air_sdr_core::Complex32 as Cf;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex64 as Cd;
use std::f64::consts::PI;

mod analyse;
mod bit_decoder;
mod channeliser;
mod measure;
mod trial;

pub use analyse::*;
pub use bit_decoder::*;
pub use channeliser::*;
pub use measure::*;
pub use trial::*;

pub type Bits = Vec<u8>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Order {
    #[default]
    Auto,
    Bpsk,
    Qpsk,
    Oqpsk,
    Psk8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Diff {
    #[default]
    None,
    /// Symbol differential.
    Dpsk,
    /// 1 = change.
    NrzM,
    /// 0 = change (NRZI as AX.25 / HDLC).
    NrzS,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Scrambler {
    #[default]
    None,
    /// 1 + x^12 + x^17, self-synchronising.
    G3ruh,
    /// x^8 + x^7 + x^5 + x^3 + 1 from all ones, restarted after every sync word.
    Ccsds,
}

// ------------------------------------------------------------------ channeliser

/// Streaming channeliser: mixes the offset to 0, low-passes to `pass` (two-sided width) and changes the rate (CIC and FIR
/// decimation, or an integer interpolation) so the output holds the signal with 3 - 6 x oversampling.
#[derive(Clone, Debug, Default)]
pub struct Channeliser {
    fs_in: f64,
    fs_out: f64,
    off: f64,
    pass: f64,
    cic_d: usize,
    up: usize,
    fir_d: usize,
    phase: f64,
    dphi: f64,
    i: [Cd; 3],
    c: [Cd; 3],
    cic_n: usize,
    fir: Vec<f32>,
    hist: Vec<Cf>,
    hpos: usize,
    fir_n: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct DemodConfig {
    pub order: Order,
    pub sps: f64,
    /// <= 0: rectangular pulses.
    pub alpha: f64,
    pub timing_bn: f64,
    pub carrier_bn: f64,
    pub fll_gain: f64,
    /// Radians per sample.
    pub init_freq: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DemodStats {
    pub freq: f64,
    pub sps_now: f64,
    pub evm: f64,
    pub lock_metric: f64,
    pub symbols: u64,
}

/// Matched filter, Gardner timing loop, Costas loop with an FLL assist: one normalised symbol per symbol period.
#[derive(Clone, Debug, Default)]
pub struct Demod {
    c: DemodConfig,
    mf: Vec<f32>,
    mf_hist: Vec<Cf>,
    mf_pos: usize,
    buf: Vec<Cf>,
    buf_base: f64,
    next_t: f64,
    sps_adj: f64,
    t_kp: f64,
    t_ki: f64,
    c_kp: f64,
    c_ki: f64,
    phase: f64,
    freq: f64,
    agc: f64,
    prev_sym: Cf,
    prev_m: Cf,
    have_prev: bool,
    evm_acc: f64,
    ph_var: f64,
    n_sym: u64,
}

// ------------------------------------------------------------------ carrier search

#[derive(Clone, Copy, Debug, Default)]
pub struct Carrier {
    pub found: bool,
    pub offset_hz: f64,
    pub bw3_hz: f64,
    pub bw10_hz: f64,
    pub occ_hz: f64,
    pub snr_db: f64,
    pub peak_db: f64,
}

// ------------------------------------------------------------------ blind analysis

#[derive(Clone, Debug, Default)]
pub struct RateCandidate {
    pub baud: f64,
    pub conf: f64,
    pub how: &'static str,
}

#[derive(Clone, Debug)]
pub struct AnalyseOptions {
    pub force_order: Order,
    pub force_baud: f64,
    /// -2 automatic, -1 rectangular, 0..1 RRC roll-off.
    pub force_alpha: f64,
    pub snap_standard: bool,
    pub band_hz: f64,
    pub near_centre: bool,
    pub near_max_hz: f64,
    pub max_seconds: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub signal: bool,
    pub rate_found: bool,
    pub locked: bool,
    pub status: String,
    pub log: Vec<String>,
    pub carrier: Carrier,
    pub fs_chan: f64,
    pub rates: Vec<RateCandidate>,
    pub baud: f64,
    pub baud_conf: f64,
    pub baud_snapped: bool,
    pub baud_raw: f64,
    pub order: Order,
    pub order_conf: f64,
    pub line2: f64,
    pub line4: f64,
    pub line8: f64,
    pub line_env: f64,
    pub order_evm: Vec<(Order, f64)>,
    pub alpha: f64,
    pub rect: bool,
    pub shape: String,
    pub carrier_hz: f64,
    pub doppler_hz_per_sec: f64,
    pub evm: f64,
    pub mer_db: f64,
    pub esn0_db: f64,
    pub ebn0_db: f64,
    pub bit_rate: f64,
    pub symbols: Vec<Cf>,
}

#[derive(Clone, Debug, Default)]
struct Trial {
    evm: f64,
    sym: Vec<Cf>,
    st: DemodStats,
    slope: f64,
    used_odd: f64,
}

const STD_RATES: [f64; 94] = [
    50.0, 75.0, 100.0, 110.0, 125.0, 150.0, 200.0, 250.0, 300.0, 400.0, 500.0, 600.0, 625.0, 800.0,
    1000.0, 1200.0, 1250.0, 1500.0, 1600.0, 1800.0, 2000.0, 2400.0, 2500.0, 3000.0, 3200.0, 3600.0,
    4000.0, 4800.0, 5000.0, 6000.0, 6250.0, 7200.0, 8000.0, 9600.0, 10000.0, 12000.0, 12500.0,
    14400.0, 16000.0, 19200.0, 20000.0, 24000.0, 25000.0, 28800.0, 32000.0, 36000.0, 38400.0,
    40000.0, 48000.0, 50000.0, 57600.0, 64000.0, 72000.0, 76800.0, 80000.0, 96000.0, 100000.0,
    115200.0, 125000.0, 128000.0, 144000.0, 153600.0, 160000.0, 192000.0, 200000.0, 230400.0,
    250000.0, 256000.0, 288000.0, 307200.0, 320000.0, 384000.0, 400000.0, 460800.0, 500000.0,
    512000.0, 576000.0, 614400.0, 640000.0, 665400.0, 768000.0, 800000.0, 921600.0, 1000000.0,
    1024000.0, 1152000.0, 1200000.0, 1250000.0, 1500000.0, 1536000.0, 2000000.0, 2048000.0,
    2500000.0, 3000000.0,
];

#[derive(Clone, Debug, Default)]
pub struct BitOptions {
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: Bits,
    /// None: length / 12.
    pub sync_max_err: Option<usize>,
    pub auto_ambiguity: bool,
    pub rotation: usize,
    pub conj: bool,
    pub rail_shift: bool,
    pub invert: bool,
    /// CCSDS randomiser: bits after each sync word it covers (0: up to the next sync word).
    pub ccsds_frame_bits: usize,
}

/// Symbols to bits, symbol by symbol, with a sync hunt over a window to fix the phase ambiguity.
#[derive(Clone, Debug, Default)]
pub struct BitDecoder {
    pend: Bits,
    o: Order,
    b: BitOptions,
    rot: usize,
    conj: bool,
    resolved: bool,
    rail: bool,
    last_im: f32,
    have_rail: bool,
    hunt: Vec<Cf>,
    prev_idx: usize,
    prev_bit: u8,
    have_prev: bool,
    g3: u32,
    tail: std::collections::VecDeque<u8>,
    ccsds_pos: usize,
    ccsds_on: bool,
    ccsds_seq: Bits,
    syncs: u64,
    since_hit: u64,
    period: f64,
    hunt_rounds: u32,
}

// ------------------------------------------------------------------ test signals

#[derive(Clone, Debug)]
pub struct GenSpec {
    pub order: Order,
    pub fs: f64,
    pub baud: f64,
    pub offset_hz: f64,
    pub doppler_hz_per_sec: f64,
    pub clock_ppm: f64,
    /// Es/N0 in the symbol rate's bandwidth; 200 and up: no noise.
    pub esn0_db: f64,
    /// <= 0: rectangular pulses.
    pub alpha: f64,
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: Bits,
    pub payload_bits: usize,
    pub frames: usize,
    pub phase0: f64,
    pub seed: u64,
}

#[cfg(test)]
mod tests;
