// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio clean-up for listening (port of the C++ `audio_cleanup`): CTCSS /
//! DCS remover, automatic and manual notch, noise reduction, neural voice
//! noise remover (RNNoise), voice EQ, de-esser, silence gate, leveller with
//! a soft limiter. [`AudioProfile::auto_for`] gives the preset of a mode.
//!
//! Order: sub-audible high-pass -> notch (auto + manual) -> noise reduction
//! -> neural noise remover -> voice EQ + de-esser -> silence gate ->
//! leveller + soft limiter.
//!
//! Own code from the published algorithms (as the C++):
//! * noise tracking: R. Martin, "Noise Power Spectral Density Estimation
//!   Based on Optimal Smoothing and Minimum Statistics", IEEE Trans. Speech
//!   Audio Process. 9(5), 2001;
//! * gain: Wiener rule with the decision-directed a priori SNR, Y. Ephraim,
//!   D. Malah, IEEE Trans. ASSP 32(6), 1984;
//! * notch and band filters: the trapezoidal state-variable filter of
//!   A. Simper (Cytomic);
//! * biquads: R. Bristow-Johnson, "Audio EQ Cookbook".
//!
//! `process` never allocates: everything is sized in `new`. Latency while
//! the chain is on: the noise reduction frame (256 samples at 48 kHz). Each
//! stage fades in and out (no clicks). NaN and infinities become silence.

use std::f32::consts::PI;

mod chain;
mod neural;
mod nr;
mod profile;
mod settings;

use neural::NeuralNr;
pub use profile::{CleanupBank, CleanupChoice};

use settings::{db_to_lin, one_pole, soft_lim};

const TINY: f32 = 1e-25;

/// The settings of the chain.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CleanupSettings {
    /// The chain is on (off: the input comes back untouched).
    pub master: bool,
    pub nr: bool,
    /// 0..1
    pub nr_strength: f32,
    /// Neural voice noise remover (RNNoise; speech only, about 20 ms of
    /// delay). Works at rates that divide 48 kHz; at other rates it does
    /// nothing.
    pub neural: bool,
    /// 0 (dry) .. 1 (fully cleaned).
    pub neural_strength: f32,
    /// Whistles, carriers, heterodynes.
    pub auto_notch: bool,
    pub notch: bool,
    pub notch_hz: f32,
    /// 0 (narrowest) .. 1 (widest).
    pub notch_width: f32,
    pub level: bool,
    /// RMS target, dBFS (-40..-6).
    pub level_target_db: f32,
    /// 0..1
    pub level_amount: f32,
    /// Do not boost the noise floor.
    pub level_hold: bool,
    /// Mute below the noise floor + offset.
    pub gate: bool,
    pub gate_offset_db: f32,
    /// Speech EQ.
    pub voice: bool,
    pub voice_amount: f32,
    pub deess: bool,
    pub deess_amount: f32,
    /// Remove CTCSS / DCS tones: 8th-order high-pass at 300 Hz.
    pub sub_hp: bool,
    /// "Record audio" saves the cleaned sound instead of the raw sound
    /// (the recorder reads it: `AudioRecOptions::cleanup`).
    pub rec_cleaned: bool,
    /// With `rec_cleaned`: nothing is recorded while the gate is closed.
    pub skip_silence: bool,
}

/// The kinds of sound, each with its preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum AudioProfile {
    Off,
    Generic,
    Am,
    Nfm,
    Wfm,
    Ssb,
    Cw,
    DigitalVoice,
}

/// Radix-2 in-place FFT (forward e^-j); the inverse is `run(im, re)` / n.
#[derive(Debug, Clone, Default)]
pub(crate) struct Fft {
    n: usize,
    wr: Vec<f32>,
    wi: Vec<f32>,
    rev: Vec<usize>,
}

/// Trapezoidal SVF: band-pass with unity peak; stable while it moves.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Svf {
    ic1: f32,
    ic2: f32,
    a1: f32,
    a2: f32,
    a3: f32,
    k: f32,
}

/// Transposed direct form II biquad (Audio EQ Cookbook designs).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

/// A 0..1 amount that moves smoothly toward its target.
#[derive(Debug, Clone, Copy, Default)]
struct Ramp {
    v: f32,
}

// ---------------------------------------------------------------- noise reduction

const NR_U: usize = 6; // sub-windows of the minimum search (about 1.5 s)
const NR_BIAS: f32 = 1.9; // the minimum of a smoothed periodogram is below the mean

#[derive(Debug, Clone, Default)]
struct SpecNr {
    n: usize,
    hop: usize,
    k: usize,
    v: usize,
    fft: Fft,
    win: Vec<f32>,
    in_ring: Vec<f32>,
    ola: Vec<f32>,
    dry: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    pbar: Vec<f32>,
    cur_min: Vec<f32>,
    hist_min: Vec<f32>,
    noise: Vec<f32>,
    gprev: Vec<f32>,
    aprev: Vec<f32>,
    gain: Vec<f32>,
    hist: Vec<f32>,
    wr: usize,
    rd: usize,
    dp: usize,
    cnt: usize,
    sub_count: usize,
    hpos: usize,
    primed: bool,
    mean_gain_db: f32,
}

// ---------------------------------------------------------------- automatic notch

const AN_S: usize = 4;

#[derive(Debug, Clone, Copy, Default)]
struct Track {
    used: bool,
    hz: f32,
    lvl_db: f32,
    dev: f32,
    age: u32,
    miss: u32,
    confirmed: bool,
}

#[derive(Debug, Clone, Default)]
struct AutoNotch {
    m: usize,
    hop: usize,
    fft: Fft,
    win: Vec<f32>,
    ring: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    mag: Vec<f32>,
    wr: usize,
    cnt: usize,
    rate: f32,
    tr: [Track; AN_S],
    svf: [Svf; AN_S],
    f: [f32; AN_S],
    g: [f32; AN_S],
    f_target: [f32; AN_S],
    g_target: [f32; AN_S],
    c_atk: f32,
    c_rel: f32,
}

/// Noise floor of a level in dB: the minimum over the last 4 s (4 buckets).
#[derive(Debug, Clone, Copy)]
struct FloorTracker {
    bucket: [f32; 4],
    cur: f32,
    n: usize,
    per: usize,
    warm: usize,
    primed: bool,
}

// ---------------------------------------------------------------- one channel

#[derive(Debug, Clone)]
struct Chan {
    rate: f32,
    nr: SpecNr,
    nn: Option<NeuralNr>,
    an: AutoNotch,
    manual: Svf,
    man_g: Ramp,
    man_hz: f32,
    man_q: f32,
    nr_w: Ramp,
    eq_w: Ramp,
    ds_w: Ramp,
    sub_w: Ramp,
    sub: [Biquad; 4],
    hp: Biquad,
    pres: Biquad,
    warm: Biquad,
    sib: Svf,
    sib_fc: f32,
    sib_env: f32,
    full_env: f32,
    ds_gain: f32,
    g_floor: FloorTracker,
    l_floor: FloorTracker,
    g_env_p: f32,
    g_gain: f32,
    g_hang: f32,
    g_open: bool,
    g_primed: bool,
    g_ctl: u32,
    l_p: f32,
    l_gain_db: f32,
    l_gain_lin: f32,
    l_primed: bool,
    nr_mean: f32,
    c_nr_w: f32,
    c_eq: f32,
    c_gate_a: f32,
    c_gate_r: f32,
    c_env: f32,
}

/// What the chain did in the last block (for the UI meters).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CleanupStats {
    /// The chain ran (it was on, or fading out).
    pub active: bool,
    /// Mean noise-reduction gain of the last frame, dB (0 when off).
    pub nr_gain_db: f32,
    /// False while the silence gate holds the sound off.
    pub gate_open: bool,
    /// The frequencies the automatic notch removes now (0 = idle slot).
    pub notch_hz: [f32; AN_S],
    /// Speech probability of the neural noise remover, 0..1 (0 when off).
    pub voice_prob: f32,
    /// The neural noise remover works at this rate.
    pub neural_ok: bool,
}

/// Most frames handled in one internal step.
pub const MAX_CHUNK: usize = 1024;

/// The clean-up chain for interleaved stereo at one rate.
#[derive(Debug, Clone)]
pub struct CleanupChain {
    rate: u32,
    s: CleanupSettings,
    ch: [Chan; 2],
    in_l: Vec<f32>,
    in_r: Vec<f32>,
    out_l: Vec<f32>,
    out_r: Vec<f32>,
    master: Ramp,
    c_master: f32,
    was_idle: bool,
    stats: CleanupStats,
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_more;
