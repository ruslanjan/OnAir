// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa demodulator of one spreading factor on one channel: preamble search on de-chirped FFTs, sync word and SFD alignment,
//! fractional carrier and timing estimates from the preamble and the down-chirps, symbol demodulation with a timing loop for clock
//! drift, soft-decision decoding, and a second pass with the measured drift when the CRC fails. The method follows gr-lora_sdr's
//! frame_sync_impl.cc and fft_demod_impl.cc (Tapparel et al.); port of core/src/mesh/mesh_lora_demod.cpp (the satellite Doppler
//! loop and the sample-jump recovery are not ported).

use super::code::{FrameDecoder, Header, Params, SoftSym, sfd_extra_symbols, sync_symbol};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use rusty_air_sdr_dsp::{Fir, FirDecimator, Mixer};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type Cd = rustfft::num_complex::Complex<f64>;

fn kaiser_beta(a: f64) -> f64 {
    if a > 50.0 {
        0.1102 * (a - 8.7)
    } else if a > 21.0 {
        0.5842 * (a - 21.0).powf(0.4) + 0.07886 * (a - 21.0)
    } else {
        0.0
    }
}

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    let y = x * x / 4.0;
    for k in 1..60 {
        t *= y / (k * k) as f64;
        s += t;
        if t < s * 1e-17 {
            break;
        }
    }
    s
}

/// ln I0(x): the log-likelihood of a noncoherently detected bin (Abramowitz & Stegun 9.8.1, 9.8.2).
fn ln_i0(x: f32) -> f32 {
    if x < 3.75 {
        let t = x / 3.75;
        let t2 = t * t;
        return (1.0
            + t2 * (3.5156229
                + t2 * (3.0899424
                    + t2 * (1.2067492 + t2 * (0.2659732 + t2 * (0.0360768 + t2 * 0.0045813))))))
            .ln();
    }
    x - 0.5 * (std::f32::consts::TAU * x).ln() + 0.125 / x
}

// ------------------------------------------------------------------ channel buffer and channelizer

/// History of a channel's samples with absolute indices.
#[derive(Default)]
pub struct ChanBuf {
    x: Vec<Complex32>,
    base: i64,
}

impl ChanBuf {
    pub fn clear(&mut self) {
        self.x.clear();
        self.base = 0;
    }
    pub fn begin(&self) -> i64 {
        self.base
    }
    pub fn end(&self) -> i64 {
        self.base + self.x.len() as i64
    }
    pub fn at(&self, i: i64) -> &[Complex32] {
        &self.x[(i - self.base) as usize..]
    }
    pub fn append(&mut self, x: &[Complex32]) {
        self.x.extend_from_slice(x);
    }
    /// Forgets the samples before `keep` (moves only when the dead part is large).
    pub fn trim(&mut self, keep: i64) {
        if keep <= self.base {
            return;
        }
        let drop = (keep - self.base).min(self.x.len() as i64);
        if drop < (1 << 15) && drop * 4 < self.x.len() as i64 {
            return;
        }
        self.x.drain(..drop as usize);
        self.base += drop;
    }
}

/// Mixes a channel to 0 Hz and decimates it (two FIR stages) to `in_rate / decim`, at least twice the bandwidth.
pub struct Channelizer {
    mix: Mixer,
    st1: Option<FirDecimator<Complex32>>,
    st2: Fir<Complex32>,
    decim: usize,
    out_rate: f64,
    delay_in: f64,
    t1: Vec<Complex32>,
    t2: Vec<Complex32>,
    t3: Vec<Complex32>,
}

impl Channelizer {
    pub fn decim_for(in_rate: f64, bw: f64) -> usize {
        ((in_rate / (2.0 * bw) + 1e-9).floor() as usize).max(1)
    }

    pub fn new(in_rate: f64, offset_hz: f64, bw: f64) -> Self {
        let decim = Self::decim_for(in_rate, bw);
        let out_rate = in_rate / decim as f64;
        // the second stage passes the LoRa band plus room for a carrier error; the first only keeps the decimation from folding
        // anything onto the second's band
        let margin = (25e3f64).min(0.4 * bw);
        let fp = 0.5 * bw + margin;
        let fs2 = (fp + 0.3 * bw).min(0.499 * out_rate);
        let design = |fp: f64, fs: f64, rate: f64, att: f32| {
            let fs = fs.min(0.499 * rate).max(fp + 1e-4 * rate);
            lowpass_taps_with(
                (0.5 * (fp + fs) / rate) as f32,
                ((fs - fp) / rate) as f32,
                Window::Kaiser { atten_db: att },
            )
        };
        let taps2 = design(fp, fs2, out_rate, 50.0);
        let st1 = if decim > 1 {
            let taps1 = design(fp, fs2.max(out_rate - fs2), in_rate, 60.0);
            Some(FirDecimator::with_taps(decim, taps1))
        } else {
            None
        };
        let d1 = st1
            .as_ref()
            .map(|s| 0.5 * (s.len() as f64 - 1.0))
            .unwrap_or(0.0);
        let delay_in = d1 + 0.5 * (taps2.len() as f64 - 1.0) * decim as f64;
        Channelizer {
            mix: Mixer::new(in_rate, -offset_hz),
            st1,
            st2: Fir::new(taps2),
            decim,
            out_rate,
            delay_in,
            t1: Vec::new(),
            t2: Vec::new(),
            t3: Vec::new(),
        }
    }
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    pub fn decim(&self) -> usize {
        self.decim
    }
    /// Filter delay, input samples.
    pub fn delay_in(&self) -> f64 {
        self.delay_in
    }
    pub fn process(&mut self, x: &[Complex32], buf: &mut ChanBuf) {
        self.mix.process(x, &mut self.t1);
        let s = match &mut self.st1 {
            Some(d) => {
                d.process(&self.t1, &mut self.t2);
                &self.t2
            }
            None => &self.t1,
        };
        self.st2.process(s, &mut self.t3);
        buf.append(&self.t3);
    }
}

// ------------------------------------------------------------------ chip stream

fn cubic_weights(f: f32) -> [f32; 4] {
    [
        -f * (f - 1.0) * (f - 2.0) / 6.0,
        (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0,
        -(f + 1.0) * f * (f - 2.0) / 2.0,
        (f + 1.0) * f * (f - 1.0) / 6.0,
    ]
}

/// The channel resampled at the chip rate (chip m at channel sample m x rho; cubic interpolation), read by the preamble search.
struct ChipStream {
    rho: f64,
    base: i64,
    x: Vec<Complex32>,
}

impl ChipStream {
    fn end(&self) -> i64 {
        self.base + self.x.len() as i64
    }
    fn extend(&mut self, b: &ChanBuf) {
        let mut m = self.end();
        if self.x.is_empty() {
            let first = ((b.begin() as f64 + 2.0) / self.rho).ceil() as i64;
            if first > m {
                self.base = first;
                m = first;
            }
        } else if (m as f64) * self.rho - 2.0 < b.begin() as f64 {
            self.x.clear();
            m = ((b.begin() as f64 + 2.0) / self.rho).ceil() as i64;
            self.base = m;
        }
        let last = b.end() as f64 - 4.0;
        if m as f64 * self.rho > last {
            return;
        }
        let m_end = (last / self.rho).floor() as i64;
        for mm in m..=m_end {
            let p = mm as f64 * self.rho;
            let n0 = p as i64;
            let w = cubic_weights((p - n0 as f64) as f32);
            let x = b.at(n0 - 1);
            self.x
                .push(x[0] * w[0] + x[1] * w[1] + x[2] * w[2] + x[3] * w[3]);
        }
    }
    fn trim_to_sample(&mut self, keep: i64) {
        let keep_chip = (keep as f64 / self.rho).floor() as i64;
        if keep_chip <= self.base {
            return;
        }
        let drop = (keep_chip - self.base).min(self.x.len() as i64);
        if drop < (1 << 14) && drop * 4 < self.x.len() as i64 {
            return;
        }
        self.x.drain(..drop as usize);
        self.base += drop;
    }
}

// ------------------------------------------------------------------ demodulator

/// A demodulated frame.
#[derive(Clone, Debug, Default)]
pub struct RxFrame {
    pub payload: Vec<u8>,
    pub hdr: Header,
    pub crc_ok: bool,
    pub corrected: u32,
    /// Carrier offset from the channel centre, Hz; clock offset, ppm; SNR in the LoRa bandwidth, dB; level, dBFS of the channel.
    pub cfo_hz: f64,
    pub sfo_ppm: f64,
    pub snr_db: f64,
    pub level_db: f64,
    pub soft_fixed: bool,
    /// The preamble's first sample and the frame's end, channel samples.
    pub start_sample: f64,
    pub end_sample: f64,
    pub sync_word: u8,
}

/// Events of the demodulator.
#[derive(Clone, Copy, Debug, Default)]
pub struct DemodStats {
    pub preambles: u64,
    pub sync_bad: u64,
    pub header_bad: u64,
    pub frames: u64,
    pub crc_bad: u64,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    Search,
    Preamble,
    Data,
}

const KP: usize = 64;
const MIN_PRE_WINS: i64 = 4;

/// Demodulator of one spreading factor on one channel (channel samples at `fs` >= 2 x bandwidth, the channel at 0 Hz).
pub struct Demod {
    p: Params,
    sf: u32,
    n: usize,
    rho: f64,
    dn: Vec<Complex32>,
    buf: Vec<Complex32>,
    pw: Vec<f32>,
    y: Vec<Complex32>,
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    k: usize,
    sinc: Vec<f32>,
    mixed: Vec<Complex32>,
    cs: ChipStream,
    ochip: i64,
    st: DemodStats,
    state: State,
    origin: f64,
    win: i64,
    hist: [Vec<f32>; 3],
    s3: Vec<f32>,
    pre_acc: Vec<f32>,
    hist_n: i64,
    k_up: usize,
    pre_level: f32,
    pre_first: i64,
    pre_end: i64,
    pos_s: f64,
    per_s: f64,
    chip_s: f64,
    cfo_bins: f64,
    drift: f64,
    loop_int: f64,
    pos_s0: f64,
    retried: u32,
    snr_lin: f64,
    level_lin: f64,
    sig_pw: f64,
    frame_start: f64,
    sync_seen: u8,
    fd: FrameDecoder,
}

mod data;
mod search;
mod sfd;
