// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pulse radar detection (marine and weather). One antenna sees the beam go past once per rotation: the crossings give the
//! rotation period and, with their width, the beamwidth. The pulses give the repetition frequency (single or dual) and the
//! width. The true bearing of the radar cannot be measured with one antenna (it needs direction finding with two coherent
//! channels). Weather radar: the peak of each sweep is kept, and a sweep whose peak steps up starts a new volume.

use super::{Dec, Facts, Sink};
use crate::util::{Noise, db};
use rusty_air_sdr_core::{Complex32, TableOut};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

mod radar_impl;

pub use radar_impl::*;

const ON: f32 = 20.0; // above the noise, in power
const OFF: f32 = 5.0;

/// One sweep of a weather radar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sweep {
    pub time_sec: f64,
    pub peak_db: f32,
    pub new_volume: bool,
}

/// The peak level of each sweep, for the sweep-peak chart.
#[derive(Default, Clone)]
pub struct SweepSeries {
    s: VecDeque<Sweep>,
    have: bool,
    last: f32,
}

#[derive(Clone, Copy)]
struct Cross {
    t: f64,
    peak_db: f32,
    width_sec: f32,
}

pub struct Radar {
    weather: bool,
    fs: f64,
    bucket: i64,
    n: i64,
    noise: f32,
    in_pulse: bool,
    p_start: i64,
    p_peak: f32,
    last_start: i64,
    bucket_at: i64,
    bucket_peak: f32,
    buckets: VecDeque<(f64, f32)>,
    in_cross: bool,
    ct: f64,
    cw: f64,
    cp: f32,
    c_from: f64,
    ct2: f64,
    gap: i32,
    crossings: VecDeque<Cross>,
    pris: VecDeque<f32>,
    widths: VecDeque<f32>,
    prf_text: String,
    prf_now: f32,
    width_now: f32,
    beam_deg: f32,
    last_rotation: f32,
    last_row: f64,
    volumes: i32,
    vol_sweeps: i32,
    sweep_n: i32,
    last_volume_sec: f32,
    volume_start: f64,
    series: SweepSeries,
    pulses: u64,
}

// ---------------------------------------------------------------- test signal

/// A rotating beam: Gaussian main lobe plus a flat sidelobe level.
#[derive(Clone, Copy)]
pub struct Beam {
    pub rpm: f64,
    pub beam_deg: f64,
    pub width_us: f64,
    pub peak_db: f32,
    pub side_db: f32,
}

/// A streaming radar scene: noise of unit power, pulses at `pri(k)`, the beam from `beam(t)`.
pub struct RadarScene {
    fs: f64,
    t_next: f64,
    k: u64,
    az: f64,
    last_t: f64,
    n: u64,
    pulse_left: usize,
    pulse_val: Complex32,
    noise: Noise,
    beam: fn(f64) -> Beam,
    pri: fn(u64) -> f64,
}

/// The generator of the radar modes.
pub struct RadarGen {
    id: rusty_air_sdr_core::ModeId,
    scene: RadarScene,
}
