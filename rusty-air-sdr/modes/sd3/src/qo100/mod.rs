// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! QO-100 (Es'hail-2) tools, a port of core/src/qo100 (qo100_dsp, qo100_plan, qo100_rx, qo100_gen): the geostationary amateur
//! satellite's downlink, 10489.5 - 10500 MHz, through a Ku-band LNB (IF 739.5 - 750 MHz with the usual 9750 MHz oscillator).
//!
//! * Beacon lock: the two CW beacons of the narrowband transponder (10489.500 and 10490.000 MHz) are found in a +-600 kHz search,
//!   then followed by a fine estimate (about 1.2 Hz bins, a new value every 0.42 s); a gated alpha-beta tracker turns them into one
//!   smooth LNB error and drift, which corrects every frequency shown ("held" keeps the last correction while the beacons are out).
//! * The narrowband transponder as a high-resolution spectrum (about 76 Hz bins) with its signals listed and checked against the
//!   band plan, and SSB listening: upper sideband, 300 - 3000 Hz, on the corrected dial, as 48 kHz audio.
//! * The wideband transponder: the radio's whole band, its DATV carriers measured (width, symbol rate, Es/N0) for the DVB-S2 mode.
//!
//! Frequencies: "apparent" RF is what the IF gives with the nominal LO. The LNB's oscillator is off by the LNB error (actual LO =
//! nominal + error), so apparent = true - error for both kinds of LNB; the beacons measure the error, and true = apparent + error.

use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{ComplexFir, FirDecimator, Mixer, Nco, Resampler};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

mod beacon_tracker;
mod publish;
mod receiver_impl;
mod ssb;
mod with_settings;

pub use beacon_tracker::*;

pub const ID: &str = "qo_100";

pub const LOW_BEACON_HZ: f64 = 10489.500e6;
pub const PSK_BEACON_HZ: f64 = 10489.750e6;
pub const HIGH_BEACON_HZ: f64 = 10490.000e6;
pub const NB_LO_HZ: f64 = 10489.500e6;
pub const NB_HI_HZ: f64 = 10490.000e6;
pub const NB_CENTRE_HZ: f64 = 10489.750e6;
pub const WB_LO_HZ: f64 = 10491.000e6;
pub const WB_HI_HZ: f64 = 10499.000e6;
pub const DATV_BEACON_HZ: f64 = 10491.500e6;
pub const DATV_BEACON_SYM: f64 = 1.5e6;
pub const DOWN_LO_HZ: f64 = 10489.500e6;
pub const DOWN_HI_HZ: f64 = 10500.000e6;
/// Radio centre for the whole downlink at 10 Msps.
pub const WHOLE_CENTRE_HZ: f64 = 10494.000e6;
/// Radio centre for the narrowband transponder alone (2 Msps and up).
pub const NARROW_CENTRE_HZ: f64 = 10490.100e6;

/// The LNB oscillators offered (MHz, name).
pub const LO_PRESETS: [(&str, f64); 4] = [
    ("9750", 9750e6),
    ("9739", 9739e6),
    ("10000", 10000e6),
    ("10600", 10600e6),
];

// ------------------------------------------------------------------ band plan

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanUse {
    Beacon,
    Cw,
    NarrowDigital,
    Digital,
    Ssb,
    Mixed,
}

pub struct PlanSegment {
    pub lo: f64,
    pub hi: f64,
    pub usage: PlanUse,
    pub name: &'static str,
    pub max_bw: f64,
}

/// The published band plan of the narrowband transponder (AMSAT-DL / BATC), lowest first.
pub const BAND_PLAN: [PlanSegment; 9] = [
    seg(
        10489.500e6,
        10489.505e6,
        PlanUse::Beacon,
        "lower CW beacon",
        0.0,
    ),
    seg(10489.505e6, 10489.540e6, PlanUse::Cw, "CW only", 500.0),
    seg(
        10489.540e6,
        10489.580e6,
        PlanUse::NarrowDigital,
        "narrow digital (up to 500 Hz)",
        500.0,
    ),
    seg(
        10489.580e6,
        10489.650e6,
        PlanUse::Digital,
        "digital (up to 2.7 kHz)",
        2700.0,
    ),
    seg(10489.650e6, 10489.745e6, PlanUse::Ssb, "SSB only", 2700.0),
    seg(
        10489.745e6,
        10489.755e6,
        PlanUse::Beacon,
        "middle beacon (400 bit/s BPSK)",
        0.0,
    ),
    seg(10489.755e6, 10489.850e6, PlanUse::Ssb, "SSB only", 2700.0),
    seg(
        10489.850e6,
        10489.995e6,
        PlanUse::Mixed,
        "mixed and special modes (up to 2.7 kHz)",
        2700.0,
    ),
    seg(
        10489.995e6,
        10490.000e6,
        PlanUse::Beacon,
        "experimental beacon",
        0.0,
    ),
];

pub const DATV_THRESHOLD_DB: f64 = 2.0;

// ------------------------------------------------------------------ DSP pieces

/// Decimation by 2 per stage, as many stages as keep the output at `min_out` or above; `pass` either side of 0 is kept.
struct Decimator {
    st: Vec<FirDecimator<Complex32>>,
    out_rate: f64,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
}

/// Hann-windowed power spectra of blocks of N, accumulated (shifted: bin N/2 = 0 Hz).
struct Spec {
    n: usize,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    wsum2: f64,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Peak {
    pub ok: bool,
    pub hz: f64,
    pub snr_db: f64,
    pub level_db: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BeaconFit {
    pub ok: bool,
    pub shift_hz: f64,
    pub low_db: f64,
    pub high_db: f64,
    pub floor_db: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BeaconMeas {
    pub ok: bool,
    pub err_hz: f64,
    pub snr_db: f64,
}

/// Two beacons 500 kHz apart agree to this when they measure one LNB error.
const BEACON_AGREE_HZ: f64 = 60.0;

/// The beacon tracker: raw fine estimates of the LNB error -> one steady, slew-limited correction (a gated alpha-beta filter;
/// a new level only when the beacons agree on it several epochs in a row; coasts on the drift when they fade).
#[derive(Clone, Debug, Default)]
pub struct BeaconTracker {
    locked: bool,
    init: bool,
    est: f64,
    rate: f64,
    t_est: f64,
    out: f64,
    t_out: f64,
    miss_run: i32,
    cand_n: i32,
    cand_two: bool,
    cand_sum: f64,
    inno: Vec<f64>,
    n_acc: i32,
}

// ------------------------------------------------------------------ SSB listening

/// Upper sideband, 300 .. 3000 Hz above the dial, to 48 kHz audio with a slow AGC.
struct Ssb {
    rate: f64,
    mix: Mixer,
    res: Resampler,
    lp: ComplexFir,
    up: Nco,
    env: f32,
    off: f64,
    pow: f64,
    cnt: u64,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
    c: Vec<Complex32>,
}

pub const AUDIO_RATE: f64 = 48_000.0;

// ------------------------------------------------------------------ receiver

const FINE_SNR_DB: f64 = 15.0;
const FINE_N: usize = 4096;
const DROP_MAX: i32 = 40;
const MISS_MAX: i32 = 6;

#[derive(Clone, Debug, Default)]
pub struct Beacon {
    pub nominal: f64,
    pub found: bool,
    /// Apparent RF (nominal LO, no correction).
    pub rf: f64,
    pub snr_db: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Signal {
    /// Top of the signal (CW: the carrier), corrected.
    pub rf: f64,
    pub width: f64,
    pub level_db: f32,
    pub snr_db: f32,
    /// 0 lower CW, 1 PSK, 2 upper CW.
    pub beacon: Option<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct Datv {
    pub rf: f64,
    pub iff: f64,
    pub bw3: f64,
    pub sym: f64,
    pub snr_db: f32,
    pub looks_dvbs: bool,
    pub beacon: bool,
}

#[derive(Clone, Debug)]
struct Settings {
    lo: f64,
    centre_if: f64,
    search: f64,
    dial: f64,
    detail: usize,
    auto_corr: bool,
    seed: f64,
    listen: bool,
    squelch: bool,
}

pub struct Qo100Receiver {
    rate: f64,
    set: Settings,
    lo: f64,
    inv: bool,
    centre_if: f64,
    rc: f64,
    // narrowband
    nb_ok: bool,
    nb_rate: f64,
    nb_use: f64,
    nb_nco: Nco,
    nb_dec: Decimator,
    nb_spec: Spec,
    nb_acc: Vec<f64>,
    nb_avg: Vec<f64>,
    sr_acc: Vec<f64>,
    nb_acc_n: usize,
    sr_n: usize,
    // fine beacon estimates
    fine_on: bool,
    fine_nco: [Nco; 2],
    fine_dec: [Decimator; 2],
    fine_buf: [Vec<Complex32>; 2],
    fine_rate: f64,
    fine_spec: Spec,
    fine_pw: Vec<f64>,
    last_pk: [Peak; 2],
    epoch_ready: [bool; 2],
    miss: i32,
    tr: BeaconTracker,
    // the lock
    state: u8,
    corr_valid: bool,
    lnb_err: f64,
    lock_start: f64,
    meas: u64,
    hist: Vec<(f64, f64)>,
    // wideband
    wb_n: usize,
    wb_hop: u64,
    wb_skip: u64,
    wb_spec: Spec,
    wb_acc: Vec<f64>,
    wb_avg: Vec<f64>,
    wb_acc_n: usize,
    // SSB
    ssb: Ssb,
    aud: Vec<f32>,
    aud_pow: f64,
    aud_n: u64,
    audio_db: f32,
    sq_floor: f64,
    sq_acc: f64,
    sq_n: usize,
    sq_open: bool,
    sq_hold: i32,
    // buffers and counters
    tmp: Vec<Complex32>,
    mixed: Vec<Complex32>,
    nb_s: Vec<Complex32>,
    fine_s: Vec<Complex32>,
    in_samples: u64,
    nb_count: u64,
    next_pub: u64,
    next_tab: f64,
    power: f64,
    n_power: u64,
    power_db: f64,
    // what was published
    beacons: [Beacon; 3],
    signals: Vec<Signal>,
    datv: Vec<Datv>,
    nb_floor_db: f32,
    wb_ok: bool,
    drift: Option<f64>,
    events: Vec<Decode>,
}

// ------------------------------------------------------------------ test signal

/// The LNB error the test signal starts with (actual LO - nominal) and its drift.
pub const SYNTH_ERR_HZ: f64 = 27000.0;
pub const SYNTH_DRIFT_HZ_PER_MIN: f64 = 120.0;
pub const TEST_CARRIER_HZ: f64 = 10489.650e6;
pub const SSB_DIALS_HZ: [f64; 4] = [10489.540e6, 10489.600e6, 10489.820e6, 10489.905e6];
pub const DATV2_HZ: f64 = 10494.750e6;
pub const DATV2_SYM: f64 = 333e3;

#[derive(Clone, Debug)]
pub struct Qo100GenCfg {
    /// Added to SYNTH_ERR_HZ.
    pub err_offset_hz: f64,
    pub drift_hz_per_min: f64,
    /// The radio's centre (RF); 0: the default for the rate.
    pub centre_rf: f64,
    pub lo: f64,
    /// Noise only.
    pub quiet: bool,
    pub jitter_hz: f64,
    pub step_hz: f64,
    pub step_at: f64,
    pub drop_at: f64,
    pub drop_sec: f64,
    pub sweep_hz_per_sec: f64,
    pub sweep_start_hz: f64,
}

const GL: usize = 65536;
const GG: usize = 8192;
const GSUB: usize = 1024;

/// What a Ku LNB hands the radio: the CW and PSK beacons, a test carrier, four SSB stations of three tones, the DATV beacon and a
/// 333 ksym/s carrier as flat-topped noise, white noise.
pub struct Qo100Gen {
    c: Qo100GenCfg,
    fs: f64,
    rc: f64,
    inv: bool,
    sigma: f64,
    ifft: Arc<dyn Fft<f32>>,
    gain: Vec<f32>,
    blk: Vec<Complex32>,
    gtab: Vec<f32>,
    pos: usize,
    sub: usize,
    n: u64,
    s: u64,
    rf: Vec<f64>,
    base: Vec<f32>,
    kind: Vec<i32>,
    rot: Vec<Complex32>,
    step: Vec<Complex32>,
    am: Vec<f32>,
    psk_idx: Option<usize>,
    psk_amp: f32,
    psk_gain: f32,
    psk_prev: f32,
    psk_cur: f32,
    psk_sym: u64,
    lfsr: u64,
    sweep_idx: Option<usize>,
}
