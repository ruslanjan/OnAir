// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The modes: "DVB" (DVB-T2 and DVB-T, whichever the channel carries) and "TV (auto)" (the same, plus a measurement
//! of the occupied bandwidth that also picks the channel bandwidth, and a "not recognised" report when neither
//! standard is found). Both hand their transport stream to the TV front end of `onair-mode-tvcore` (services, guide,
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
use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use onair_dsp::resample::Resampler;
use onair_mode_tvcore::frontend::TvFrontEnd;
use onair_mode_tvcore::ts::TsSink;
use onair_mode_tvcore::tsgen::{TsGen, TsGenConfig};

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
}

impl DvbCore {
    pub fn new(mode: ModeId) -> Self {
        let fs = native_rate(8.0);
        DvbCore {
            mode,
            standard: 0,
            bw: 0,
            lp: false,
            plp: -1,
            rs: None,
            rbuf: Vec::new(),
            t: DvbtDemod::new(fs),
            t2: T2Demod::new(fs),
            fe: TvFrontEnd::new(mode),
            out: Vec::new(),
            which: None,
            level: -120.0,
            announced: String::new(),
            clean: Vec::new(),
            unlocked_for: 0.0,
            own_decodes: 0,
        }
    }

    fn bw_mhz(&self) -> f64 {
        [8.0, 7.0, 6.0][self.bw.min(2)]
    }

    /// Change the channel bandwidth (0 8 MHz, 1 7 MHz, 2 6 MHz).
    pub fn set_bandwidth(&mut self, bw: usize) {
        self.bw = bw.min(2);
        let fs = native_rate(self.bw_mhz());
        self.rs = if self.bw == 0 {
            None
        } else {
            Some(Resampler::with_passband(RATE, fs, 0.95))
        };
        self.t = DvbtDemod::new(fs);
        self.t.set_low_priority(self.lp);
        self.t2 = T2Demod::new(fs);
        self.t2.set_plp((self.plp >= 0).then_some(self.plp as u32));
        self.which = None;
    }

    pub fn bandwidth(&self) -> usize {
        self.bw
    }

    pub fn reset(&mut self) {
        let bw = self.bw;
        self.set_bandwidth(bw);
        self.fe.reset();
        self.out.clear();
        self.announced.clear();
        self.unlocked_for = 0.0;
    }

    /// True while a standard is locked (its signalling decodes).
    pub fn locked(&self) -> bool {
        self.t.locked() || self.t2.locked()
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e12 && v.im.abs() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let db = level_db(&self.clean);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let mut x = std::mem::take(&mut self.clean);
        if let Some(rs) = self.rs.as_mut() {
            rs.process(&x, &mut self.rbuf);
            std::mem::swap(&mut x, &mut self.rbuf);
        }
        let run_t2 = self.standard != 2 && self.which != Some(false);
        let run_t = self.standard != 1 && self.which != Some(true);
        if run_t2 {
            self.t2.feed(&x, &mut self.out);
        }
        if run_t {
            self.t.feed(&x, &mut self.out);
        }
        self.clean = x;
        // follow the one that locked; both again when it is lost
        if self.which.is_none() {
            if self.t2.locked() {
                self.which = Some(true);
                self.t.reset();
            } else if self.t.locked() {
                self.which = Some(false);
                self.t2.reset();
            }
        } else if !self.locked() {
            self.which = None;
        }
        if self.locked() {
            self.unlocked_for = 0.0;
        } else {
            self.unlocked_for += iq.len() as f64 / RATE;
        }
        for o in self.out.drain(..) {
            match o {
                FecOut::Packet(p) => self.fe.push_packet(&p),
                FecOut::Loss => self.fe.mark_loss(),
            }
        }
        let d = self.describe();
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            out.decodes.push(self.signal_decode(&d));
            self.own_decodes += 1;
        }
        self.fe.advance(iq.len() as f64 / RATE);
        self.fe.output(out);
    }

    /// One line on the signal's parameters (empty until a standard is locked).
    pub fn describe(&self) -> String {
        if self.which == Some(true) || (self.which.is_none() && self.t2.locked()) {
            let s = self.t2.status();
            let mut d = format!("DVB-T2 {}", s.fft_name);
            if let Some(p) = &s.pre {
                d += &format!(
                    " GI {} PP{}{}",
                    t2_guard_name(p.guard_interval as u8),
                    p.pilot_pattern + 1,
                    if p.bwt_ext != 0 { " ext" } else { "" }
                );
            }
            if let Some(f) = s.plp {
                d += &format!(
                    ", PLP {} {} {}{}{}",
                    s.plp_id.unwrap_or(0),
                    t2_mod_name(f.modulation),
                    t2_rate_name(f.rate),
                    if f.rotation { " rotated" } else { "" },
                    if f.short { " 16K" } else { "" }
                );
            }
            return d;
        }
        if self.which == Some(false) || self.t.locked() {
            let s = self.t.status();
            if let Some(p) = s.params {
                return dvbt_name(&p);
            }
        }
        String::new()
    }

    fn signal_decode(&self, d: &str) -> Decode {
        let mut dec =
            Decode::new(self.mode, format!("Signal: {d}")).field("bandwidth_mhz", self.bw_mhz());
        if self.which == Some(true) {
            let s = self.t2.status();
            dec = dec.field("standard", "DVB-T2").field("fft", s.fft_name);
            if let Some(p) = &s.pre {
                dec = dec
                    .field("guard", t2_guard_name(p.guard_interval as u8))
                    .field("pilot_pattern", format!("PP{}", p.pilot_pattern + 1))
                    .field("cell_id", p.cell_id)
                    .field("network_id", p.network_id)
                    .field("t2_system_id", p.system_id);
            }
            if let Some(post) = &s.post {
                dec = dec.field("plps", post.num_plp);
            }
        } else {
            let s = self.t.status();
            dec = dec.field("standard", "DVB-T");
            if let Some(p) = s.params {
                dec = dec
                    .field("fft", mode_name(p.mode))
                    .field("guard", guard_name(p.guard))
                    .field("modulation", mod_name(p.modulation))
                    .field("code_rate", rate_name(p.cr_hp));
            }
            if let Some(c) = s.cell_id {
                dec = dec.field("cell_id", c);
            }
        }
        dec
    }

    pub fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let mut text = String::new();
        let (locked_sig, snr) = if self.which == Some(true)
            || (self.which.is_none() && self.t2.level_hint() > self.t.status().level)
        {
            let s = self.t2.status();
            match s.level {
                0 => text += "searching for DVB-T2 / DVB-T",
                1 => {
                    text += &format!(
                        "DVB-T2 P1 found{}",
                        if s.note.is_empty() {
                            String::new()
                        } else {
                            format!(" ({})", s.note)
                        }
                    )
                }
                _ => {
                    text += &format!(
                        "{} | LDPC {}/{} blocks",
                        self.describe(),
                        s.blocks_ok,
                        s.blocks_ok + s.blocks_failed
                    )
                }
            }
            (s.level >= 3, (s.level >= 2).then_some(s.snr_db))
        } else {
            let s = self.t.status();
            match s.level {
                0 => {
                    text += if self.standard == 1 {
                        "searching for DVB-T2"
                    } else {
                        "searching for DVB-T2 / DVB-T"
                    }
                }
                1 => text += "DVB-T: guard interval found, reading TPS",
                _ => {
                    text += &format!(
                        "{} | RS {} ok, {} failed",
                        self.describe(),
                        s.packets,
                        s.rs_failed
                    );
                }
            }
            (s.level >= 3, (s.level >= 2).then_some(s.snr_db))
        };
        if locked_sig {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: locked_sig && fe.locked,
            level_db: self.level,
            snr_db: snr,
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    pub fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice("standard", "Standard", STANDARDS[self.standard], &STANDARDS),
            Param::choice(
                "bandwidth",
                "Channel bandwidth",
                BANDWIDTHS[self.bw],
                &BANDWIDTHS,
            ),
            Param::int("plp", "DVB-T2 PLP id (-1: the first)", self.plp, -1, 255),
            Param::bool(
                "low_priority",
                "DVB-T hierarchical: low-priority stream",
                self.lp,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    pub fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "standard" => {
                self.standard = STANDARDS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a standard")))?;
                self.reset();
            }
            "bandwidth" => {
                let b = BANDWIDTHS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a bandwidth")))?;
                self.set_bandwidth(b);
                self.fe.reset();
            }
            "plp" => {
                let n: i64 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a PLP id")))?;
                if !(-1..=255).contains(&n) {
                    return Err(Error::Format(format!("\"{v}\": PLP id out of range")));
                }
                self.plp = n;
                self.t2.set_plp((n >= 0).then_some(n as u32));
            }
            "low_priority" => {
                self.lp = match v {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{v}\": not true / false"))),
                };
                self.t.set_low_priority(self.lp);
            }
            _ => return self.fe.set_param(key, value),
        }
        Ok(())
    }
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
        let bw = self
            .measured
            .map_or("no signal above the noise".to_owned(), |b| {
                format!("occupied bandwidth {:.2} MHz", b / 1e6)
            });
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

impl Receiver for TvAutoReceiver {
    fn mode(&self) -> ModeId {
        TV_AUTO
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.meter.push(iq);
        self.core.process(iq, out);
        if self.core.locked() {
            self.since = 0.0;
            self.plan = Some(Vec::new());
            self.reported = false;
            return;
        }
        self.since += iq.len() as f64 / RATE;
        if self.since < MEASURE_SECONDS {
            return;
        }
        self.measured = self.meter.occupied(RATE);
        let guess = self.measured.and_then(Self::guess_bw);
        if self.plan.is_none() {
            // the spectrum's bandwidth first, then the others
            let cur = self.core.bandwidth();
            let mut plan: Vec<usize> = match guess {
                Some(g) => [g, 0, 1, 2].into_iter().filter(|&b| b != cur).collect(),
                None => Vec::new(),
            };
            plan.dedup();
            if let Some(g) = guess
                && g != cur
            {
                plan.remove(0);
                self.core.set_bandwidth(g);
                self.since = MEASURE_SECONDS;
            }
            self.plan = Some(plan);
            return;
        }
        if self.since < TRY_SECONDS {
            return;
        }
        self.since = MEASURE_SECONDS;
        let next = match (&mut self.plan, guess) {
            (Some(p), Some(_)) if !p.is_empty() => Some(p.remove(0)),
            _ => None,
        };
        match next {
            Some(b) => self.core.set_bandwidth(b),
            None => self.report(out),
        }
    }

    fn status(&self) -> RxStatus {
        let mut s = self.core.status();
        if !self.core.locked() {
            if let Some(b) = self.measured {
                s.text += &format!(" | occupied bandwidth {:.2} MHz", b / 1e6);
            }
            if self.reported {
                s.text = format!(
                    "not recognised (DVB-T / DVB-T2 not found){}",
                    self.measured.map_or(String::new(), |b| format!(
                        ", occupied bandwidth {:.2} MHz",
                        b / 1e6
                    ))
                );
            }
        }
        s
    }

    fn reset(&mut self) {
        self.core.reset();
        self.meter.reset();
        self.measured = None;
        self.plan = None;
        self.reported = false;
        self.since = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        self.core.params()
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.core.set_param(key, value)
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
