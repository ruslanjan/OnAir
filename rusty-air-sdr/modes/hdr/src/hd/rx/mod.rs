// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HD Radio receiver. Port of `core/src/hdr/hdr_rx.cpp`: the FM and AM Layer 1 receivers, Layer 2 and the data services, and what the
//! screen shows. FM or AM is found by itself: both receivers search until one of them has block sync. A mirrored spectrum (I and Q
//! swapped) is found and turned round. The sample clock error that the AM receiver measures is taken out by an interpolator (FM copes
//! with its pilots). The analog host is demodulated for the sound (FM with 75 us de-emphasis, AM by its envelope): the digital audio is
//! HDC, a patented codec that is not decoded; its packets are counted.

use super::ID;
use super::fec::RATE_FM;
use super::l2::*;
use super::phy::{AmRx, FmRx, L1Sink, L1Stats};
use crate::util::{clean, push_audio};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use rusty_air_sdr_dsp::demod::{AmDemod, Deemphasis, FmDemod};
use rusty_air_sdr_dsp::resample::{AudioResampler, Resampler};

type C = Complex32;

/// Input rate of the receiver.
pub const RATE: f64 = RATE_FM;
/// Samples handed to the receivers at a time (10 ms): fixed, so that any block size of the caller gives the same result.
const PIECE: usize = 7442;
const REPORT_SEC: f64 = 0.25;
const MIRROR_WAIT: f64 = 12.0;

struct Sink<'a> {
    l2: &'a mut L2Decoder,
    now: f64,
    last_p1: &'a mut f64,
    bad_p1: &'a mut u32,
}

impl L1Sink for Sink<'_> {
    fn pids(&mut self, bits80: &[u8]) {
        self.l2.push_pids(bits80);
    }
    fn transfer(&mut self, bits: &[u8], channel: usize) -> bool {
        let ok = self.l2.push_transfer(bits, channel);
        if channel == 0 {
            if ok {
                *self.last_p1 = self.now;
            } else {
                *self.bad_p1 += 1;
            }
        }
        ok
    }
    fn block_sync(&mut self) {
        self.l2.reset_transport();
    }
}

/// Cubic (Catmull-Rom) interpolator with an adjustable step, for the AM sample clock.
struct Interp {
    step: f64,
    mu: f64,
    hist: [C; 4],
}

impl Interp {
    fn new() -> Self {
        Interp {
            step: 1.0,
            mu: 0.0,
            hist: [C::new(0.0, 0.0); 4],
        }
    }
    fn process(&mut self, x: &[C], out: &mut Vec<C>) {
        for &v in x {
            self.hist = [self.hist[1], self.hist[2], self.hist[3], v];
            while self.mu < 1.0 {
                let t = self.mu as f32;
                let [p0, p1, p2, p3] = self.hist;
                let a = (p3 - p0) * 0.5 + (p1 - p2) * 1.5;
                let b = p0 - p1 * 2.5 + p2 * 2.0 - p3 * 0.5;
                let c = (p2 - p0) * 0.5;
                out.push(((a * t + b) * t + c) * t + p1);
                self.mu += self.step;
            }
            self.mu -= 1.0;
        }
    }
}

/// The analog host for the sound.
struct Analog {
    fm_rs: Resampler,
    fm: FmDemod,
    deemph: Deemphasis,
    fm_out: AudioResampler,
    am_rs: Resampler,
    am: AmDemod,
    bb: Vec<C>,
    a: Vec<f32>,
    b: Vec<f32>,
}

impl Analog {
    fn new() -> Self {
        Analog {
            fm_rs: Resampler::new(RATE, 192_000.0),
            fm: FmDemod::new(192_000.0, 75_000.0),
            deemph: Deemphasis::new(192_000.0, 75e-6),
            fm_out: AudioResampler::new(192_000.0, 48_000.0),
            am_rs: Resampler::with_passband(RATE, 48_000.0, 0.25),
            am: AmDemod::new(48_000.0),
            bb: Vec::new(),
            a: Vec::new(),
            b: Vec::new(),
        }
    }
    fn process(&mut self, x: &[C], am: bool, pcm: &mut Vec<f32>) {
        if am {
            self.am_rs.process(x, &mut self.bb);
            self.am.process(&self.bb, &mut self.a);
            pcm.extend(self.a.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        } else {
            self.fm_rs.process(x, &mut self.bb);
            self.fm.process(&self.bb, &mut self.a);
            self.deemph.process_in_place(&mut self.a);
            self.fm_out.process(&self.a, &mut self.b);
            pcm.extend(self.b.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        }
    }
}

/// The receiver's view of the signal (the C++ HdrTelemetry, the L1 half; the station half is `L2View`).
#[derive(Debug, Clone, Default)]
pub struct HdrTelemetry {
    /// 0 searching, 1 signal found, 2 locked (block sync), 3 decoding (L1 frames).
    pub state: i32,
    pub band: i32,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub mer_lower: f32,
    pub mer_upper: f32,
    pub ber: f64,
    pub mode: i32,
    pub mode_name: String,
    pub block_count: i32,
    pub syncs: u64,
    pub p1_ok: u64,
    pub p1_bad: u64,
    pub p3_ok: u64,
    pub p3_bad: u64,
    pub mirrored: bool,
    pub time_sec: f64,
}

pub fn summary(t: &HdrTelemetry, v: &L2View) -> String {
    if t.state < 2 {
        return format!("HD Radio: searching, level {:.1} dBFS", t.level_db);
    }
    let n = v.programs.len();
    format!(
        "HD Radio {} {}, MER {:.1} dB, {} program{}{}{}",
        if t.band == 2 { "AM" } else { "FM" },
        t.mode_name,
        t.snr_db,
        n,
        if n == 1 { "" } else { "s" },
        if v.call_sign.is_empty() { "" } else { ", " },
        v.call_sign
    )
}

pub struct HdrReceiver {
    inbuf: Vec<C>,
    l2: L2Decoder,
    fm: FmRx,
    am: AmRx,
    l2m: L2Decoder,
    am_m: AmRx,
    interp: Interp,
    analog: Analog,
    analog_on: bool,
    center_hz: f64,
    band: i32,
    mirror: bool,
    mirror_since: f64,
    lost_for: f64,
    fm_last_p1: f64,
    am_last_p1: f64,
    m_last_p1: f64,
    fm_bad_p1: u32,
    am_bad_p1: u32,
    m_bad_p1: u32,
    now: f64,
    next_report: f64,
    power: f64,
    n_power: u64,
    tel: HdrTelemetry,
    view: L2View,
    decodes: u64,
    // what was reported already
    station_sig: String,
    call_first: Option<f64>,
    slogan: String,
    message: String,
    psd_sig: Vec<(i32, String)>,
    alerts: Vec<String>,
    tables_sig: String,
    next_constel: f64,
    work: Vec<C>,
    mirror_buf: Vec<C>,
    pcm: Vec<f32>,
}

impl Default for HdrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod hdr_receiver;
mod hdr_receiver_tables;

use hdr_receiver_tables::*;
