// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes: "DVB" (DVB-T2 and DVB-T, whichever the channel carries) and "TV (auto)" (the same, plus a measurement
//! of the occupied bandwidth that also picks the channel bandwidth, and a "not recognised" report when neither
//! standard is found). Both hand their transport stream to the TV front end of `rusty-air-sdr-mode-tvcore` (services, guide,
//! player, recording).
use crate::dvbt::core::{Params as TParams, guard_name, mod_name, mode_name, rate_name};
use crate::dvbt::fec::FecOut;
use crate::dvbt::modulator::DvbtModulator;
use crate::dvbt::rx::DvbtDemod;
use crate::fft::Fft;
use crate::t2::fec::{mod_name as t2_mod_name, rate_name as t2_rate_name};
use crate::t2::modulator::{T2Modulator, T2TxParams};
use crate::t2::ofdm::{guard_name as t2_guard_name, native_rate};
use crate::t2::rx::T2Demod;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::resample::Resampler;
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

/// The input rate of both modes: the native rate of an 8 MHz channel.
pub const RATE: f64 = 64e6 / 7.0;

pub const DVB: ModeId = ModeId("dvb");
pub const TV_AUTO: ModeId = ModeId("tv_auto");

const STANDARDS: [&str; 3] = ["auto", "DVB-T2", "DVB-T"];
const BANDWIDTHS: [&str; 3] = ["8 MHz", "7 MHz", "6 MHz"];

fn level_db(x: &[Complex32]) -> f32 {
    if x.is_empty() {
        return -120.0;
    }
    let p: f64 = x
        .iter()
        .filter(|v| v.re.is_finite() && v.im.is_finite())
        .map(|v| v.norm_sqr() as f64)
        .sum::<f64>()
        / x.len() as f64;
    (10.0 * p.max(1e-12).log10()) as f32
}

/// DVB-T2 and DVB-T demodulators side by side, the channel bandwidth, and the TV front end.
pub struct DvbCore {
    mode: ModeId,
    standard: usize,
    bw: usize,
    lp: bool,
    plp: i64,
    rs: Option<Resampler>,
    rbuf: Vec<Complex32>,
    t: DvbtDemod,
    t2: T2Demod,
    fe: TvFrontEnd,
    out: Vec<FecOut>,
    which: Option<bool>,
    level: f32,
    announced: String,
    clean: Vec<Complex32>,
    /// Seconds since the last lock.
    pub unlocked_for: f64,
    /// Decodes made here (not by the front end).
    pub own_decodes: u64,
    /// The input's spectrum, to see whether the radio passes the whole channel.
    probe: BandMeter,
    /// The band the radio passes (Hz, low and high) when it is narrower than the channel.
    narrow: Option<(f64, f64)>,
    /// The last passband measurement and how many in a row agreed with it.
    narrow_vote: (Option<(f64, f64)>, u8),
    probe_since: f64,
    /// Width within 6 dB of the band the radio passes (Hz).
    narrow_seen: f64,
    /// The first passband measurement is in: whole channel or partial band is known.
    band_known: bool,
    /// Partial band: the running mean taken out of the input (the radio's DC spike).
    dc: Complex32,
}

impl T2Demod {
    /// How far the T2 demodulator got (for the status line while both run).
    pub fn level_hint(&self) -> u8 {
        self.status().level
    }
}

/// The DVB-T parameters as one line.
pub fn dvbt_name(p: &TParams) -> String {
    let mut s = format!(
        "DVB-T {} GI {} {} {}",
        mode_name(p.mode),
        guard_name(p.guard),
        mod_name(p.modulation),
        rate_name(p.cr_hp)
    );
    if p.hier != 0 {
        s += &format!(
            " hierarchical (alpha {}, LP {})",
            [0, 1, 2, 4][p.hier as usize & 3],
            rate_name(p.cr_lp)
        );
    }
    s
}

/// The "DVB" mode.
pub struct DvbReceiver {
    core: DvbCore,
}

impl DvbReceiver {
    pub fn new() -> Self {
        DvbReceiver {
            core: DvbCore::new(DVB),
        }
    }
}

impl Default for DvbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver for DvbReceiver {
    fn mode(&self) -> ModeId {
        DVB
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.core.process(iq, out);
    }
    fn status(&self) -> RxStatus {
        self.core.status()
    }
    fn reset(&mut self) {
        self.core.reset();
    }
    fn params(&self) -> Vec<Param> {
        self.core.params()
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.core.set_param(key, value)
    }
}

// ---------------------------------------------------------------------- TV (auto)
const SPEC_N: usize = 1024;

/// Averaged power spectrum and the occupied bandwidth.
pub struct BandMeter {
    fft: Fft,
    acc: Vec<f64>,
    count: usize,
    pending: Vec<Complex32>,
    skip: usize,
}

impl Default for BandMeter {
    fn default() -> Self {
        BandMeter {
            fft: Fft::new(SPEC_N),
            acc: vec![0.0; SPEC_N],
            count: 0,
            pending: Vec::new(),
            skip: 0,
        }
    }
}

impl BandMeter {
    pub fn push(&mut self, x: &[Complex32]) {
        // one transform in eight blocks is plenty for an average
        for &v in x {
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.pending.push(if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::new(0.0, 0.0)
            });
            if self.pending.len() == SPEC_N {
                let mut b = std::mem::take(&mut self.pending);
                for (i, s) in b.iter_mut().enumerate() {
                    let w =
                        0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / SPEC_N as f64).cos();
                    *s *= w as f32;
                }
                self.fft.forward(&mut b);
                for (a, s) in self.acc.iter_mut().zip(b.iter()) {
                    *a += s.norm_sqr() as f64;
                }
                self.count += 1;
                if self.count >= 512 {
                    // a running average: the older half fades
                    self.acc.iter_mut().for_each(|a| *a *= 0.5);
                    self.count /= 2;
                }
                b.clear();
                self.pending = b;
                self.skip = 7 * SPEC_N;
            }
        }
    }

    pub fn reset(&mut self) {
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.count = 0;
        self.pending.clear();
    }

    /// The occupied bandwidth (Hz at `fs`): the span holding 99 % of the power above the noise floor, or None.
    pub fn occupied(&self, fs: f64) -> Option<f64> {
        if self.count < 4 {
            return None;
        }
        // centred spectrum
        let p: Vec<f64> = (0..SPEC_N)
            .map(|i| self.acc[(i + SPEC_N / 2) % SPEC_N] / self.count as f64)
            .collect();
        let mut sorted = p.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let floor = sorted[SPEC_N / 10];
        let peak = sorted[SPEC_N - SPEC_N / 20];
        if !(peak > floor * 4.0) {
            return None;
        }
        let above: Vec<f64> = p.iter().map(|&v| (v - floor).max(0.0)).collect();
        let total: f64 = above.iter().sum();
        if total <= 0.0 {
            return None;
        }
        let mut c = 0.0;
        let mut lo = 0;
        for (i, &v) in above.iter().enumerate() {
            c += v;
            if c >= 0.005 * total {
                lo = i;
                break;
            }
        }
        c = 0.0;
        let mut hi = SPEC_N - 1;
        for (i, &v) in above.iter().enumerate().rev() {
            c += v;
            if c >= 0.005 * total {
                hi = i;
                break;
            }
        }
        Some((hi.saturating_sub(lo) + 1) as f64 * fs / SPEC_N as f64)
    }
}

/// The "TV (auto)" mode.
pub struct TvAutoReceiver {
    core: DvbCore,
    meter: BandMeter,
    measured: Option<f64>,
    /// Bandwidths still to try (the spectrum's guess first).
    plan: Option<Vec<usize>>,
    reported: bool,
    since: f64,
    /// On a partial band the other channel widths were put in the plan.
    narrow_plan: bool,
}

/// Seconds of spectrum before the first guess of the channel bandwidth.
const MEASURE_SECONDS: f64 = 0.1;
/// Seconds without a lock before the next bandwidth is tried or the channel reported as not recognised.
const TRY_SECONDS: f64 = 1.0;

impl TvAutoReceiver {
    pub fn new() -> Self {
        TvAutoReceiver {
            core: DvbCore::new(TV_AUTO),
            meter: BandMeter::default(),
            measured: None,
            plan: None,
            reported: false,
            since: 0.0,
            narrow_plan: false,
        }
    }

    /// The channel bandwidth (0 8 MHz, 1 7 MHz, 2 6 MHz) whose DVB-T / T2 spectrum fits an occupied bandwidth.
    fn guess_bw(occ: f64) -> Option<usize> {
        // normal carriers: 7.61 MHz in 8, 6.66 in 7, 5.71 in 6 (extended carriers a little wider)
        if !(5.2e6..=8.2e6).contains(&occ) {
            None
        } else if occ > 7.1e6 {
            Some(0)
        } else if occ > 6.2e6 {
            Some(1)
        } else {
            Some(2)
        }
    }

    fn report(&mut self, out: &mut RxOutput) {
        if self.reported {
            return;
        }
        self.reported = true;
        self.core.own_decodes += 1;
        let mut bw = self
            .measured
            .map_or("no signal above the noise".to_owned(), |b| {
                format!("occupied bandwidth {:.2} MHz", b / 1e6)
            });
        if self.core.narrow().is_some() {
            bw += &format!(
                " (the radio passes only {:.1} MHz: a TV channel is 6 to 8 MHz wide)",
                self.core.seen_mhz()
            );
        }
        out.decodes.push(
            Decode::new(TV_AUTO, format!("Not recognised as DVB-T or DVB-T2: {bw}"))
                .field("recognised", false)
                .field(
                    "occupied_bandwidth_hz",
                    self.measured.map_or(0.0, |b| b.round()),
                ),
        );
    }
}

impl Default for TvAutoReceiver {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------- generators
fn ts_source() -> Box<dyn FnMut() -> [u8; 188] + Send> {
    let mut g = TsGen::new(TsGenConfig::default());
    Box::new(move || g.next_packet())
}

/// Frame-at-a-time sources as a sample stream.
struct Frames<F: FnMut(&mut Vec<Complex32>) + Send> {
    mode: ModeId,
    next: F,
    buf: Vec<Complex32>,
    pos: usize,
}

impl<F: FnMut(&mut Vec<Complex32>) + Send> Generator for Frames<F> {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.buf.len() {
                self.buf.clear();
                self.pos = 0;
                (self.next)(&mut self.buf);
                if self.buf.is_empty() {
                    out[i..].fill(Complex32::new(0.0, 0.0));
                    return;
                }
            }
            let n = (out.len() - i).min(self.buf.len() - self.pos);
            out[i..i + n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            i += n;
            self.pos += n;
        }
    }
}

/// Test signal of "DVB": DVB-T2, 8K FFT, GI 1/8, PP2, 64-QAM 2/3 rotated, the test transport stream.
pub fn dvb_generator() -> Box<dyn Generator> {
    let m = T2Modulator::new(T2TxParams::default(), ts_source());
    match m {
        Some(mut m) => Box::new(Frames {
            mode: DVB,
            next: move |b: &mut Vec<Complex32>| m.next_frame(b),
            buf: Vec::new(),
            pos: 0,
        }),
        None => Box::new(Frames {
            mode: DVB,
            next: |_: &mut Vec<Complex32>| {},
            buf: Vec::new(),
            pos: 0,
        }),
    }
}

/// Test signal of "TV (auto)": DVB-T, 2K FFT, GI 1/8, 16-QAM 2/3, the test transport stream.
pub fn tv_auto_generator() -> Box<dyn Generator> {
    let p = TParams {
        mode: 0,
        guard: 2,
        modulation: 1,
        cr_hp: 1,
        cr_lp: 1,
        ..Default::default()
    };
    let mut m = DvbtModulator::new(p, ts_source());
    Box::new(Frames {
        mode: TV_AUTO,
        next: move |b: &mut Vec<Complex32>| m.next_symbol(b),
        buf: Vec::new(),
        pos: 0,
    })
}

mod dvb_core;
mod narrow;
