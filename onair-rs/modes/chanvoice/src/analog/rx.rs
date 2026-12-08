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
use onair_core::{
    AudioBlock, Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use onair_dsp::{Mixer, Resampler};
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

    /// Recomputes the FFT and the cells (after a change of service region, centre or rate). The carriers are dropped.
    fn rebuild(&mut self) {
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                rx.close();
            }
        }
        self.drain_events();
        self.slots.clear();
        self.plan = channels(self.svc, self.region);
        if self.stats.len() != self.plan.len() {
            self.stats = vec![Stat::default(); self.plan.len()];
        }
        let step = self.step_hz();
        let want = (self.rate / (step / 8.0)).clamp(256.0, 8192.0) as usize;
        self.n = want.next_power_of_two().min(8192);
        let n = self.n;
        self.fft = FftPlanner::new().plan_fft_forward(n);
        self.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        self.fbuf = vec![Complex32::new(0.0, 0.0); n];
        self.scratch = vec![Complex32::new(0.0, 0.0); self.fft.get_inplace_scratch_len()];
        self.acc = vec![0.0; n];
        self.acc_frames = 0;
        let avg_s = if self.is_mic() { 0.1 } else { 0.05 };
        self.avg_frames = ((avg_s * self.rate / n as f64).round() as usize).max(1);
        self.pend.clear();
        self.hist.clear();
        self.hist_cap = (self.rate * 0.25) as usize;
        // the cells
        let bin = self.rate / n as f64;
        let edge = 0.45 * self.rate;
        let ctr = self.centre_hz;
        let to_bin = |f: f64| -> usize {
            ((f / bin).round() as i64 + n as i64 / 2).clamp(0, n as i64 - 1) as usize
        };
        let mut cells = Vec::new();
        let half = if self.is_mic() {
            (step * 0.5).min(60e3)
        } else {
            (step * 0.5).min(self.chan_bw())
        };
        if self.fixed_cells() {
            let mut seen: Vec<f64> = Vec::new();
            for (k, c) in self.plan.iter().enumerate() {
                let off = c.mhz * 1e6 - ctr;
                if off.abs() > edge - 5000.0 || seen.iter().any(|&s| (s - off).abs() < 1.0) {
                    continue;
                }
                seen.push(off);
                let (a, b) = if self.svc == Service::HfVoice {
                    (off + 300.0, off + 2800.0)
                } else {
                    (off - 4000.0, off + 4000.0)
                };
                cells.push(Cell {
                    off,
                    lo: to_bin(a),
                    hi: to_bin(b),
                    key: Some(k),
                    on_run: 0,
                    active: false,
                    snr_db: 0.0,
                    level_db: -200.0,
                });
            }
        } else {
            // the raster passes through the first channel of the plan (or the multiples of the step)
            let refhz = self.plan.first().map(|c| c.mhz * 1e6).unwrap_or(0.0);
            let first = ((ctr - edge - refhz) / step).ceil();
            let last = ((ctr + edge - refhz) / step).floor();
            let mut i = first;
            while i <= last && cells.len() < MAX_CELLS {
                let abs = refhz + i * step;
                let off = abs - ctr;
                let key = if self.is_mic() || self.svc.is_id() {
                    None
                } else {
                    let tol = self.match_tol();
                    self.plan
                        .iter()
                        .enumerate()
                        .map(|(k, c)| (k, (c.mhz * 1e6 - abs).abs()))
                        .filter(|&(_, d)| d <= tol.min(step * 0.5 + 1.0))
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|x| x.0)
                };
                cells.push(Cell {
                    off,
                    lo: to_bin(off - half),
                    hi: to_bin(off + half),
                    key,
                    on_run: 0,
                    active: false,
                    snr_db: 0.0,
                    level_db: -200.0,
                });
                i += 1.0;
            }
        }
        self.cells = cells;
        self.auto_key = None;
    }

    fn cell_label(&self, ci: usize) -> (Option<usize>, String, f64) {
        let c = &self.cells[ci];
        match c.key {
            Some(k) => (Some(k), self.plan[k].label.clone(), self.plan[k].mhz),
            None => {
                let m = (self.centre_hz + c.off) / 1e6;
                (None, label_mhz(m), m)
            }
        }
    }

    fn make_slot(&mut self, ci: usize) -> Option<Slot> {
        let (key, label, mhz) = self.cell_label(ci);
        let off = self.cells[ci].off;
        let out_rate = if self.is_mic() { MIC_RATE } else { RATE };
        let mut s = Slot {
            cell: ci,
            key,
            label,
            mhz,
            born_s: self.samples as f64 / self.rate - self.hist.len() as f64 / self.rate,
            last_active_s: self.samples as f64 / self.rate,
            mix: Mixer::new(self.rate, -off),
            rs: Resampler::new(self.rate, out_rate),
            tmp: Vec::new(),
            tmp2: Vec::new(),
            rx: None,
            mic: None,
            mic_reported: false,
            active: true,
        };
        if self.is_mic() {
            s.mic = Some(MicRx::new(self.step_hz() < 50e3));
        } else {
            let mut rx = ChannelRx::new(self.svc, self.chan_bw(), self.plan_demod(key));
            rx.squelch = self.squelch;
            rx.deemph = self.deemph;
            rx.demod_override = self.demod_override;
            s.rx = Some(rx);
        }
        // the start of the transmission that made the carrier noticed
        let h: Vec<Complex32> = self.hist.iter().copied().collect();
        feed_slot(&mut s, &h);
        Some(s)
    }

    /// One averaged spectrum: the cells' levels, the carriers found and lost.
    fn update_cells(&mut self) {
        let n = self.n;
        let norm = 1.0 / (self.acc_frames.max(1) as f64 * n as f64 * n as f64 * 0.375);
        // the noise floor: the median bin
        let mut v: Vec<f64> = self.acc.iter().map(|&p| p * norm).collect();
        let lo_b = (n as f64 * 0.05) as usize;
        let hi_b = n - lo_b;
        let mut mid: Vec<f64> = v[lo_b..hi_b].to_vec();
        mid.sort_by(|a, b| a.total_cmp(b));
        let floor = mid.get(mid.len() / 3).copied().unwrap_or(0.0).max(1e-20);
        // fftshift
        v.rotate_left(n / 2);
        let on = self.on_db();
        let off = on - 4.0;
        let deb = 3;
        for c in &mut self.cells {
            let (a, b) = (c.lo.min(n - 1), c.hi.min(n - 1));
            let p: f64 = v[a..=b].iter().sum();
            let nb = (b - a + 1) as f64;
            c.level_db = db(p);
            c.snr_db = db(p / (floor * nb));
        }
        // a carrier fills more than one raster cell: only the strongest cell of a group counts
        let sep = if self.is_mic() {
            150e3
        } else {
            self.step_hz().max(self.chan_bw() * 1.6) * 0.99
        };
        let mut order: Vec<usize> = (0..self.cells.len()).collect();
        order.sort_by(|&a, &b| self.cells[b].snr_db.total_cmp(&self.cells[a].snr_db));
        let mut taken: Vec<f64> = Vec::new();
        let fixed = self.fixed_cells();
        for &i in &order {
            let c = &self.cells[i];
            let thr = if c.active { off } else { on };
            let above = c.snr_db > thr && (self.svc != Service::Mic || c.snr_db > 6.0);
            let free = fixed || !taken.iter().any(|&t| (t - c.off).abs() < sep);
            let hit = above && free;
            if hit {
                taken.push(c.off);
            }
            let c = &mut self.cells[i];
            if hit {
                c.on_run += 1;
                if c.on_run >= deb {
                    c.active = true;
                }
            } else {
                c.on_run = 0;
                c.active = false;
            }
        }
        let now = self.samples as f64 / self.rate;
        let hold = if self.is_mic() { 8.0 } else { 5.0 };
        // the carriers that went
        let mut i = 0;
        while i < self.slots.len() {
            let act = self.cells[self.slots[i].cell].active;
            let s = &mut self.slots[i];
            s.active = act;
            if act {
                s.last_active_s = now;
            }
            let open = s.rx.as_ref().is_some_and(|r| r.open);
            if !act && !open && now - s.last_active_s > hold {
                let mut s = self.slots.remove(i);
                if let Some(rx) = &mut s.rx {
                    rx.close();
                    let evs: Vec<ChanEvent> = rx.events.drain(..).collect();
                    for e in evs {
                        self.event_decode(s.key, &s.label, s.mhz, s.born_s, e);
                    }
                }
                continue;
            }
            i += 1;
        }
        // new carriers
        let limit = self.carrier_limit.clamp(1, MAX_SLOTS);
        let mut new: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&ci| self.cells[ci].active && !self.slots.iter().any(|s| s.cell == ci))
            .collect();
        new.truncate(limit.saturating_sub(self.slots.len()));
        for ci in new {
            if let Some(s) = self.make_slot(ci) {
                self.slots.push(s);
            }
        }
    }

    fn event_decode(
        &mut self,
        key: Option<usize>,
        label: &str,
        mhz: f64,
        born_s: f64,
        e: ChanEvent,
    ) {
        let sname = self.svc.name();
        let d = match e {
            ChanEvent::Call {
                start_s,
                dur_s,
                peak_db,
                mean_db,
                demod,
                tone,
            } => {
                if dur_s < 0.2 {
                    return;
                }
                let tl = tone_label(&tone);
                if let Some(st) = key.and_then(|k| self.stats.get_mut(k)) {
                    st.calls += 1;
                    st.total_s += dur_s;
                    st.peak_db = if st.calls == 1 {
                        peak_db
                    } else {
                        st.peak_db.max(peak_db)
                    };
                    if !tl.is_empty() {
                        st.last_tone = tl.clone();
                    }
                }
                let summary = format!(
                    "{sname} {label} ({mhz:.4} MHz, {}{}{}): {dur_s:.1} s, peak {peak_db:.0} dB",
                    demod.name(),
                    if tl.is_empty() { "" } else { ", tone " },
                    tl
                );
                Decode::new(self.id, summary)
                    .field("type", "call")
                    .field("channel", label)
                    .field("mhz", format!("{mhz:.5}"))
                    .field("demod", demod.name())
                    .field("start_s", format!("{:.2}", born_s + start_s))
                    .field("duration_s", format!("{dur_s:.2}"))
                    .field("peak_db", format!("{peak_db:.1}"))
                    .field("mean_db", format!("{mean_db:.1}"))
                    .field("tone", tl)
            }
            ChanEvent::Mdc(p) => Decode::new(
                self.id,
                format!(
                    "MDC-1200 {mhz:.4} MHz: unit {:04X}, {}",
                    p.unit,
                    p.op_text()
                ),
            )
            .field("type", "mdc1200")
            .field("mhz", format!("{mhz:.5}"))
            .field("unit", format!("{:04X}", p.unit))
            .field("op", format!("{:02X}", p.op))
            .field("arg", format!("{:02X}", p.arg))
            .field("double", p.dbl)
            .field(
                "extra",
                format!(
                    "{:02X}{:02X}{:02X}{:02X}",
                    p.extra[0], p.extra[1], p.extra[2], p.extra[3]
                ),
            ),
            ChanEvent::Fsync(m) => Decode::new(
                self.id,
                format!(
                    "FleetSync {mhz:.4} MHz: fleet {} unit {}{}",
                    m.fleet,
                    m.unit,
                    if m.fs2 { " (FleetSync II)" } else { "" }
                ),
            )
            .field("type", "fleetsync")
            .field("mhz", format!("{mhz:.5}"))
            .field("fleet", m.fleet)
            .field("unit", m.unit)
            .field("fleetsync2", m.fs2)
            .field("word1", format!("{:08X}", m.word1))
            .field("word2", format!("{:08X}", m.word2)),
        };
        self.decodes += 1;
        self.pending_decodes.push(d);
    }

    fn drain_events(&mut self) {
        let mut evs = Vec::new();
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                for e in rx.events.drain(..) {
                    evs.push((s.key, s.label.clone(), s.mhz, s.born_s, e));
                }
            }
        }
        for (k, l, m, b, e) in evs {
            self.event_decode(k, &l, m, b, e);
        }
    }

    /// The key of the channel to play: the one picked, else the strongest open one (sticky).
    fn decide_play(&mut self) -> Option<usize> {
        if self.is_mic() {
            return self
                .slots
                .iter()
                .enumerate()
                .filter(|(_, s)| s.active)
                .map(|(i, _)| i)
                .next();
        }
        let now = self.samples as f64 / self.rate;
        let open: Vec<(usize, f64)> = self
            .slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.rx.as_ref().filter(|r| r.open).map(|r| (i, r.level_db)))
            .collect();
        if let Some(k) = self.listen {
            return self.slots.iter().position(|s| s.key == Some(k));
        }
        let best = open.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1));
        let cell_of = |i: usize| self.slots[i].cell;
        let cur = self
            .auto_key
            .and_then(|c| self.slots.iter().position(|s| s.cell == c));
        let cur_open = cur.and_then(|i| open.iter().find(|o| o.0 == i).copied());
        if let Some((ci, lvl)) = cur_open {
            self.last_auto_open = now;
            if let Some((bi, bl)) = best
                && bl > lvl + 6.0
            {
                self.auto_key = Some(cell_of(bi));
                return Some(bi);
            }
            return Some(ci);
        }
        if cur.is_none() || now - self.last_auto_open >= 1.0 {
            self.auto_key = best.map(|b| cell_of(b.0));
            if best.is_some() {
                self.last_auto_open = now;
            }
            return best.map(|b| b.0);
        }
        cur
    }

    fn chunk(&mut self) {
        let n = self.n;
        // the spectrum
        for i in 0..n {
            self.fbuf[i] = self.pend[i] * self.win[i];
        }
        self.fft
            .process_with_scratch(&mut self.fbuf, &mut self.scratch);
        for (a, x) in self.acc.iter_mut().zip(&self.fbuf) {
            *a += x.norm_sqr() as f64;
        }
        self.acc_frames += 1;
        if self.acc_frames >= self.avg_frames {
            self.update_cells();
            self.acc.iter_mut().for_each(|a| *a = 0.0);
            self.acc_frames = 0;
        }
        // the carriers
        let x: Vec<Complex32> = self.pend[..n].to_vec();
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                rx.set_finder(s.active);
                rx.squelch = self.squelch;
                rx.deemph = self.deemph;
                rx.demod_override = self.demod_override;
            }
            if let Some(m) = &mut s.mic {
                m.active = s.active;
                m.snr_db = self.cells[s.cell].snr_db;
            }
            feed_slot(s, &x);
        }
        self.samples += n as u64;
        // the history for the pre-roll
        for &v in &x {
            if self.hist.len() >= self.hist_cap {
                self.hist.pop_front();
            }
            self.hist.push_back(v);
        }
        self.drain_events();
        // microphones: one decode per candidate once it was measured
        for i in 0..self.slots.len() {
            let s = &self.slots[i];
            if let Some(m) = &s.mic
                && !s.mic_reported
                && m.dev_khz > 0.0
            {
                let mhz = (self.centre_hz + self.cells[s.cell].off + m.mean_hz) / 1e6;
                let band = mic_band_at(mhz, self.region)
                    .map(|b| b.name)
                    .unwrap_or("outside the microphone bands");
                let d = Decode::new(
                    self.id,
                    format!(
                        "Wireless mic candidate {mhz:.4} MHz: {}, deviation {:.0} kHz, {band}",
                        if m.fm_like {
                            "analog FM"
                        } else {
                            "not analog FM"
                        },
                        m.dev_khz
                    ),
                )
                .field("type", "mic")
                .field("mhz", format!("{mhz:.4}"))
                .field("fm", m.fm_like)
                .field("deviation_khz", format!("{:.1}", m.dev_khz))
                .field("snr_db", format!("{:.1}", self.cells[s.cell].snr_db))
                .field("band", band);
                self.pending_decodes.push(d);
                self.decodes += 1;
                self.slots[i].mic_reported = true;
            }
        }
        // the sound
        let play = self.decide_play();
        let mut got = false;
        for (i, s) in self.slots.iter_mut().enumerate() {
            let a: &mut Vec<f32> = match (&mut s.rx, &mut s.mic) {
                (Some(r), _) => &mut r.audio,
                (_, Some(m)) => &mut m.audio,
                _ => continue,
            };
            if Some(i) == play {
                self.audio.extend_from_slice(a);
                got = true;
            }
            a.clear();
        }
        self.audio_frac += n as f64 * RATE / self.rate;
        let due = self.audio_frac.floor();
        self.audio_frac -= due;
        if !got {
            self.audio.extend(std::iter::repeat_n(0.0, due as usize));
        }
        if self.audio.len() > 48_000 * 2 {
            let cut = self.audio.len() - 48_000;
            self.audio.drain(..cut);
        }
    }

    fn table(&self) -> TableOut {
        if self.is_mic() {
            let mut rows: Vec<(f64, Vec<String>)> = self
                .slots
                .iter()
                .filter_map(|s| {
                    let m = s.mic.as_ref()?;
                    let mhz = (self.centre_hz + self.cells[s.cell].off + m.mean_hz) / 1e6;
                    let c = &self.cells[s.cell];
                    Some((
                        mhz,
                        vec![
                            format!("{mhz:.4}"),
                            mic_band_at(mhz, self.region)
                                .map(|b| b.name)
                                .unwrap_or("")
                                .to_owned(),
                            format!("{:.0}", c.level_db),
                            format!("{:.0}", c.snr_db),
                            format!("{:.0}", m.dev_khz),
                            if m.fm_like { "FM" } else { "-" }.to_owned(),
                            if s.active { "on" } else { "gone" }.to_owned(),
                        ],
                    ))
                })
                .collect();
            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
            return TableOut {
                key: "mics".into(),
                title: "Wireless microphone candidates".into(),
                columns: [
                    "MHz",
                    "Band",
                    "Level dB",
                    "SNR dB",
                    "Deviation kHz",
                    "Analog FM",
                    "State",
                ]
                .map(String::from)
                .to_vec(),
                rows: rows.into_iter().map(|r| r.1).collect(),
            };
        }
        let mut rows = Vec::new();
        let row = |label: &str, mhz: f64, s: Option<&Slot>, st: Option<&Stat>| -> Vec<String> {
            let rx = s.and_then(|s| s.rx.as_ref());
            let open = rx.is_some_and(|r| r.open);
            vec![
                label.to_owned(),
                format!("{mhz:.5}"),
                rx.map(|r| r.cur.name()).unwrap_or("").to_owned(),
                if open {
                    "open".into()
                } else if s.is_some_and(|s| s.active) {
                    "carrier".into()
                } else {
                    String::new()
                },
                s.map(|s| format!("{:.0}", self.cells[s.cell].level_db))
                    .unwrap_or_default(),
                rx.map(|r| tone_label(&r.tone()))
                    .filter(|t| !t.is_empty())
                    .or_else(|| st.map(|s| s.last_tone.clone()))
                    .unwrap_or_default(),
                st.map(|s| s.calls.to_string()).unwrap_or_default(),
                st.map(|s| format!("{:.1}", s.total_s)).unwrap_or_default(),
            ]
        };
        if !self.svc.is_id() {
            for (k, c) in self.plan.iter().enumerate() {
                let s = self.slots.iter().find(|s| s.key == Some(k));
                rows.push(row(&c.label, c.mhz, s, self.stats.get(k)));
            }
        }
        for s in self.slots.iter().filter(|s| s.key.is_none()) {
            rows.push(row(&s.label, s.mhz, Some(s), None));
        }
        TableOut {
            key: "channels".into(),
            title: format!("{} channels", self.svc.name()),
            columns: [
                "Channel", "MHz", "Demod", "State", "Level dB", "Tone", "Calls", "Time s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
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
