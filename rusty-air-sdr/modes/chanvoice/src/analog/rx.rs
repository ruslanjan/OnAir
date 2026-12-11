// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The span receiver of the channelised voice services (a port of `ChanVoiceReceiver` in `chv_rx.cpp`).
//!
//! The whole input span is watched at once: an FFT measures the power of every cell (a plan channel for CB and HF, a raster
//! cell of the service for the others); a cell that stays above the noise floor gets a channel receiver (a mixer, a resampler
//! to 48 kHz and [`ChannelRx`], or [`MicRx`] for the microphone finder), with the last 0.25 s of the span replayed into it so
//! the first syllable and a data burst at the start are kept. Each finished transmission is one decode; MDC-1200 and
//! FleetSync bursts are decodes too. The strongest open channel (or the one picked) is played.

use super::chan::{ChanEvent, ChannelRx, MIC_RATE, MicRx, RATE};
use super::plan::{
    Channel, Demod, Service, channels, mic_band_at, plan_centre_mhz, raster_hz, regions,
};
use super::tones::tone_label;
use crate::common::{clean, db};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_dsp::{Mixer, Resampler};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

/// Most carriers followed at once.
const MAX_SLOTS: usize = 24;
/// Most cells watched.
const MAX_CELLS: usize = 4096;

/// One watched frequency.
#[derive(Clone, Debug)]
struct Cell {
    /// Offset from the span centre (Hz).
    off: f64,
    /// Bins summed (inclusive range, FFT order with DC at 0 shifted to the middle).
    lo: usize,
    hi: usize,
    /// Plan channel index.
    key: Option<usize>,
    on_run: u32,
    active: bool,
    snr_db: f64,
    level_db: f64,
}

struct Slot {
    cell: usize,
    key: Option<usize>,
    label: String,
    mhz: f64,
    born_s: f64,
    last_active_s: f64,
    mix: Mixer,
    rs: Resampler,
    tmp: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    rx: Option<ChannelRx>,
    mic: Option<MicRx>,
    mic_reported: bool,
    active: bool,
}

#[derive(Default, Clone)]
struct Stat {
    calls: u32,
    total_s: f64,
    peak_db: f64,
    last_tone: String,
}

/// The receiver of one service.
pub struct ChvRx {
    id: ModeId,
    svc: Service,
    region: usize,
    rate: f64,
    centre_hz: f64,
    plan: Vec<Channel>,
    n: usize,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    fbuf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    acc: Vec<f64>,
    acc_frames: usize,
    avg_frames: usize,
    pend: Vec<Complex32>,
    cells: Vec<Cell>,
    slots: Vec<Slot>,
    hist: VecDeque<Complex32>,
    hist_cap: usize,
    samples: u64,
    // settings
    squelch: i32,
    deemph: bool,
    demod_override: Option<Demod>,
    carrier_limit: usize,
    listen: Option<usize>,
    // playing
    auto_key: Option<usize>,
    last_auto_open: f64,
    audio_frac: f64,
    audio: Vec<f32>,
    // results
    stats: Vec<Stat>,
    decodes: u64,
    last_table_s: f64,
    pending_decodes: Vec<Decode>,
}

fn label_mhz(m: f64) -> String {
    format!("{m:.4}")
}

mod cells;

mod play;

impl ChvRx {
    pub fn new(id: ModeId, svc: Service, rate: f64) -> ChvRx {
        let rate = if rate.is_finite() && rate >= 8000.0 {
            rate
        } else {
            48_000.0
        };
        let mut r = ChvRx {
            id,
            svc,
            region: 0,
            rate,
            centre_hz: plan_centre_mhz(svc, 0) * 1e6,
            plan: Vec::new(),
            n: 256,
            fft: FftPlanner::new().plan_fft_forward(256),
            win: Vec::new(),
            fbuf: Vec::new(),
            scratch: Vec::new(),
            acc: Vec::new(),
            acc_frames: 0,
            avg_frames: 1,
            pend: Vec::new(),
            cells: Vec::new(),
            slots: Vec::new(),
            hist: VecDeque::new(),
            hist_cap: (rate * 0.25) as usize,
            samples: 0,
            squelch: 50,
            deemph: true,
            demod_override: None,
            carrier_limit: 10,
            listen: None,
            auto_key: None,
            last_auto_open: 0.0,
            audio_frac: 0.0,
            audio: Vec::new(),
            stats: Vec::new(),
            decodes: 0,
            last_table_s: -1.0,
            pending_decodes: Vec::new(),
        };
        r.rebuild();
        r
    }

    fn is_mic(&self) -> bool {
        self.svc == Service::Mic
    }
    fn fixed_cells(&self) -> bool {
        matches!(self.svc, Service::Cb | Service::HfVoice)
    }
    fn step_hz(&self) -> f64 {
        if self.is_mic() {
            mic_band_at(self.centre_hz / 1e6, self.region)
                .map(|b| b.step_khz * 1e3)
                .unwrap_or(100e3)
        } else {
            raster_hz(self.svc, self.region)
        }
    }
    /// The width of a channel's energy (Hz), for the cell power and the channel filter.
    fn chan_bw(&self) -> f64 {
        match self.svc {
            Service::Cb => 4500.0,
            Service::Frs | Service::Pmr => 5500.0,
            Service::Ham => 6000.0,
            Service::HfVoice => 4000.0,
            _ => 6000.0,
        }
    }
    fn match_tol(&self) -> f64 {
        match self.svc {
            Service::Cb => 6000.0,
            Service::HfVoice => 3600.0,
            Service::Ham if self.region == 1 => 7500.0,
            _ => 6250.0,
        }
    }
    fn on_db(&self) -> f64 {
        5.0 + 0.08 * self.squelch as f64
    }
    fn plan_demod(&self, key: Option<usize>) -> Demod {
        match self.svc {
            Service::Mdc | Service::Fsync => Demod::Nfm,
            Service::HfVoice => Demod::Usb,
            _ => key
                .and_then(|k| self.plan.get(k))
                .map(|c| c.demod)
                .unwrap_or(Demod::Nfm),
        }
    }
}

fn feed_slot(s: &mut Slot, x: &[Complex32]) {
    s.tmp.clear();
    s.tmp.extend_from_slice(x);
    s.mix.process_in_place(&mut s.tmp);
    s.rs.process(&s.tmp, &mut s.tmp2);
    if let Some(rx) = &mut s.rx {
        rx.feed(&s.tmp2);
    } else if let Some(m) = &mut s.mic {
        m.feed(&s.tmp2);
    }
}

impl Receiver for ChvRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            self.pend.push(clean(v));
            if self.pend.len() == self.n {
                self.chunk();
                self.pend.clear();
            }
        }
        out.decodes.append(&mut self.pending_decodes);
        if !self.audio.is_empty() {
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: std::mem::take(&mut self.audio),
            });
        }
        let now = self.samples as f64 / self.rate;
        if now - self.last_table_s >= 0.5 {
            self.last_table_s = now;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let open = self
            .slots
            .iter()
            .filter(|s| s.rx.as_ref().is_some_and(|r| r.open))
            .count();
        let lvl = self
            .slots
            .iter()
            .map(|s| self.cells[s.cell].level_db)
            .fold(-200.0f64, f64::max);
        let snr = self
            .slots
            .iter()
            .map(|s| self.cells[s.cell].snr_db)
            .fold(f64::NEG_INFINITY, f64::max);
        let playing = self
            .auto_key
            .and_then(|c| self.slots.iter().find(|s| s.cell == c))
            .map(|s| format!(", playing {}", s.label))
            .unwrap_or_default();
        RxStatus {
            locked: open > 0 || (self.is_mic() && self.slots.iter().any(|s| s.active)),
            level_db: lvl as f32,
            snr_db: snr.is_finite().then_some(snr as f32),
            text: format!(
                "{}: {} carriers, {} open{}",
                self.svc.name(),
                self.slots.len(),
                open,
                playing
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
        self.samples = 0;
        self.audio.clear();
        self.pending_decodes.clear();
        self.last_table_s = -1.0;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![];
        let regs = regions(self.svc);
        if regs.len() > 1 {
            v.push(Param::choice(
                "region",
                "Region / plan",
                regs[self.region.min(regs.len() - 1)],
                regs,
            ));
        }
        if !self.is_mic() {
            v.push(Param::int(
                "squelch",
                "Squelch",
                self.squelch as i64,
                0,
                100,
            ));
            v.push(Param::bool("deemph", "FM de-emphasis", self.deemph));
        }
        if self.svc == Service::Cb {
            let cur = self
                .demod_override
                .map(|d| if d == Demod::Auto { "auto" } else { d.name() })
                .unwrap_or("auto");
            v.push(Param::choice(
                "demod",
                "Demodulation",
                cur,
                &["auto", "FM", "AM", "USB", "LSB"],
            ));
        }
        v.push(Param::int(
            "carriers",
            "Carriers followed",
            self.carrier_limit as i64,
            1,
            MAX_SLOTS as i64,
        ));
        if !self.is_mic() && !self.svc.is_id() {
            let cur = self
                .listen
                .and_then(|k| self.plan.get(k))
                .map(|c| c.label.clone())
                .unwrap_or_else(|| "auto".into());
            v.push(Param::text(
                "listen",
                "Listen to channel (auto: strongest)",
                &cur,
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = |w: &str| Err(Error::Format(format!("\"{value}\": {w}")));
        match key {
            "region" => {
                let Some(i) = regions(self.svc).iter().position(|r| *r == value) else {
                    return bad("unknown region");
                };
                if i != self.region {
                    self.region = i;
                    self.stats.clear();
                    self.centre_hz = plan_centre_mhz(self.svc, i) * 1e6;
                    self.listen = None;
                    self.rebuild();
                }
                Ok(())
            }
            "squelch" => match value.trim().parse::<i32>() {
                Ok(v) if (0..=100).contains(&v) => {
                    self.squelch = v;
                    Ok(())
                }
                _ => bad("not in 0..=100"),
            },
            "deemph" => match value {
                "true" | "false" => {
                    self.deemph = value == "true";
                    Ok(())
                }
                _ => bad("not true or false"),
            },
            "demod" if self.svc == Service::Cb => match Demod::from_name(value) {
                Some(d) => {
                    self.demod_override = (d != Demod::Auto).then_some(d);
                    Ok(())
                }
                None => bad("not auto, FM, AM, USB or LSB"),
            },
            "carriers" => match value.trim().parse::<usize>() {
                Ok(v) if (1..=MAX_SLOTS).contains(&v) => {
                    self.carrier_limit = v;
                    Ok(())
                }
                _ => bad("not in 1..=24"),
            },
            "listen" if !self.is_mic() && !self.svc.is_id() => {
                if value.trim().is_empty() || value.trim().eq_ignore_ascii_case("auto") {
                    self.listen = None;
                    return Ok(());
                }
                match super::plan::find_label(&self.plan, value) {
                    Some(c) => {
                        self.listen = self.plan.iter().position(|x| std::ptr::eq(x, c));
                        Ok(())
                    }
                    None => bad("no such channel"),
                }
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 && (c - self.centre_hz).abs() > 1.0 {
            self.centre_hz = c;
            self.rebuild();
        }
    }
}
