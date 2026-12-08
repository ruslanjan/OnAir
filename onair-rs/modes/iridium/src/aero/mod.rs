// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero: a band search finds the P-channel carriers (up to 12), each gets a front end (mixer + CIC decimator to about
//! 48 kHz) and demodulators for 600, 1200 and 10500 bit/s until one of them holds frame sync; the frames go to the SU layer for
//! logons, the system table and ACARS messages. Port of `core/src/aero` (aero_rx.cpp and the files it uses).
//!
//! The C++ runs the channel bookkeeping at whatever block the caller hands it; here the input is cut at the band-search and report
//! boundaries, so channels start, merge and drop at the same sample whatever the block size.

pub mod demod;
pub mod phy;
pub mod su;
pub mod synth;

#[cfg(test)]
mod tests;

use crate::acarspos::{decode_text, label_text, parse_text_position};
use crate::util::{FftF, clean, cut};
use demod::{Demod, FrameEvent, Front};
use onair_core::{
    Complex32 as C, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;
use su::{Acars, Logon, SuDecoder, block_bytes, parse_system_su, split_sus};

pub const ID: ModeId = ModeId("inmarsat_aero");
pub const RATE: f64 = 1.2e6;
/// between the 600 / 1200 bit/s group (about 1545.1 MHz) and 10500 bit/s (about 1546.0 MHz)
pub const DEFAULT_HZ: f64 = 1545.57e6;
const RATES: [u32; 3] = [600, 1200, 10500];
const MAX_CHANNELS: usize = 12;
const MAX_MESSAGES: usize = 300;
const MAX_LOGONS: usize = 200;
const MAX_AIRCRAFT: usize = 200;
const SLICES: u32 = 16;
const FAST_PERIODS: i64 = 4;

/// A carrier the band search found: centre (input coordinates), width, peak over the floor.
#[derive(Clone, Copy, Debug)]
pub struct Region {
    pub freq: f64,
    pub width: f64,
    pub peak_db: f64,
}

struct Channel {
    id: u32,
    freq: f64,
    front: Front,
    dem: [Option<Demod>; 3],
    active: Option<usize>,
    last_seen: i64,
    last_sync: f64,
    last_good: f64,
    level_db: f32,
    ebn0: f32,
    frames: u64,
    uw_misses: u64,
    sus_ok: u64,
    sus_bad: u64,
    ber: f32,
    announced: bool,
    su_dec: SuDecoder,
}

impl Channel {
    fn synced(&self) -> bool {
        self.dem.iter().flatten().any(|d| d.synced())
    }
    /// carrier frequency, input coordinates
    fn freq_now(&self) -> f64 {
        if let Some(d) = self.active.and_then(|k| self.dem[k].as_ref()) {
            return self.freq + d.freq_hz();
        }
        for d in self.dem.iter().flatten() {
            if d.acquired() {
                return self.freq + d.freq_hz();
            }
        }
        self.freq
    }
    fn best(&self) -> Option<&Demod> {
        if let Some(d) = self.active.and_then(|k| self.dem[k].as_ref()) {
            return Some(d);
        }
        self.dem
            .iter()
            .flatten()
            .find(|d| d.synced())
            .or_else(|| self.dem.iter().flatten().find(|d| d.acquired()))
    }
}

struct MsgEntry {
    time: f64,
    offset_hz: f64,
    msg: Acars,
    bit_rate: u32,
    pos: Option<(f64, f64)>,
}

#[derive(Default, Clone)]
struct Aircraft {
    aes: u32,
    reg: String,
    flight: String,
    logged_on: Option<bool>,
    messages: u64,
    positions: u64,
    pos: Option<(f64, f64)>,
    alt_ft: Option<i32>,
    track: Option<f64>,
    last_label: String,
    last_heard: f64,
    bit_rate: u32,
}

struct SysEntry {
    kind: u8,
    sat_id: i32,
    lon: f64,
    ges: i32,
    bit_rate: u32,
    p_mhz: f64,
    spot: bool,
    count: u64,
}

/// The Aero machinery on one complex input: also used by the all-carriers mode.
pub struct AeroCore {
    id: ModeId,
    prefix: &'static str,
    rate: f64,
    samples: u64,
    /// where the radio's DC spike sits in the input (Hz), when the channel is tuned away from it
    pub dc_hz: Option<f64>,
    /// 0 = whole input; else the band search only looks within +-hz of 0
    pub search_limit_hz: f64,
    /// most channels at once
    pub max_channels: usize,
    /// carriers that another decoder holds (input coordinates): no Aero channel is started within 3 kHz of them
    pub exclude: Vec<f64>,
    // band search
    nfft: usize,
    fft: FftF,
    win: Vec<f32>,
    acc: Vec<f32>,
    acc_prev: Vec<f32>,
    fbuf: Vec<C>,
    fpos: usize,
    slices_done: u32,
    period_len: u64,
    period_pos: u64,
    slice_gap: u64,
    period: i64,
    pending: Vec<(f64, i64)>,
    /// the regions of the last search (for the all-carriers mode)
    pub regions: Vec<Region>,
    pub floor_db: f32,
    chans: Vec<Channel>,
    next_id: u32,
    tmp: Vec<C>,
    // tables
    types: BTreeMap<u8, u64>,
    logons: VecDeque<(f64, Logon, usize)>,
    messages: VecDeque<MsgEntry>,
    aircraft: Vec<Aircraft>,
    sys: Vec<SysEntry>,
    pub messages_total: u64,
    pub logons_total: u64,
    pub positions_total: u64,
    pub frames_total: u64,
    pub sus_ok: u64,
    pub sus_bad: u64,
    pub decodes: u64,
    /// the same message heard on two channels (or again within two minutes): counted, decoded once
    pub repeats: u64,
}

impl AeroCore {
    pub fn new(id: ModeId, prefix: &'static str, rate: f64) -> AeroCore {
        let rate = if rate.is_finite() && rate >= 240e3 {
            rate
        } else {
            RATE
        };
        let mut nfft = 1024usize;
        while nfft < 131072 && rate / nfft as f64 > 250.0 {
            nfft <<= 1;
        }
        let win = (0..nfft)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos()) as f32)
            .collect();
        let mut a = AeroCore {
            id,
            prefix,
            rate,
            samples: 0,
            dc_hz: None,
            search_limit_hz: 0.0,
            max_channels: MAX_CHANNELS,
            exclude: Vec::new(),
            nfft,
            fft: FftF::new(nfft),
            win,
            acc: vec![0.0; nfft],
            acc_prev: vec![0.0; nfft],
            fbuf: vec![C::new(0.0, 0.0); nfft],
            fpos: 0,
            slices_done: 0,
            period_len: 0,
            period_pos: 0,
            slice_gap: 0,
            period: 0,
            pending: Vec::new(),
            regions: Vec::new(),
            floor_db: 0.0,
            chans: Vec::new(),
            next_id: 1,
            tmp: Vec::new(),
            types: BTreeMap::new(),
            logons: VecDeque::new(),
            messages: VecDeque::new(),
            aircraft: Vec::new(),
            sys: Vec::new(),
            messages_total: 0,
            logons_total: 0,
            positions_total: 0,
            frames_total: 0,
            sus_ok: 0,
            sus_bad: 0,
            decodes: 0,
            repeats: 0,
        };
        a.set_period();
        a
    }

    pub fn now(&self) -> f64 {
        self.samples as f64 / self.rate
    }

    /// band searches done so far
    pub fn searches(&self) -> i64 {
        self.period
    }

    /// samples until the end of the current band-search period
    pub fn samples_to_boundary(&self) -> usize {
        (self.period_len.saturating_sub(self.period_pos)).max(1) as usize
    }

    /// forget the signal (after a retune); the decoded tables stay
    pub fn reset_signal(&mut self) {
        self.chans.clear();
        self.pending.clear();
        self.regions.clear();
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_prev.iter_mut().for_each(|v| *v = 0.0);
        self.fpos = 0;
        self.slices_done = 0;
        self.period_pos = 0;
        self.period = 0;
        self.set_period();
    }

    fn set_period(&mut self) {
        self.period_len = if self.period < FAST_PERIODS {
            (self.rate / 4.0) as u64
        } else {
            self.rate as u64
        };
        self.slice_gap = (self.period_len / SLICES as u64).max(self.nfft as u64);
    }

    /// Feed samples (already cleaned). Decodes go to `out`.
    pub fn process(&mut self, x: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < x.len() {
            let m = ((self.period_len - self.period_pos).max(1) as usize).min(x.len() - i);
            let piece = &x[i..i + m];
            self.channels_feed(piece, out);
            self.search_feed(piece);
            self.samples += m as u64;
            if self.period_pos >= self.period_len {
                if self.slices_done == SLICES {
                    self.search_evaluate();
                }
                self.housekeeping();
                self.period_pos = 0;
                self.fpos = 0;
                self.slices_done = 0;
                self.set_period();
            }
            i += m;
        }
    }

    fn search_feed(&mut self, x: &[C]) {
        let mut i = 0;
        let n = x.len();
        while i < n {
            let in_slice = self.period_pos % self.slice_gap;
            if self.slices_done < SLICES && in_slice < self.nfft as u64 {
                let take = ((self.nfft as u64 - in_slice) as usize).min(n - i);
                for k in 0..take {
                    self.fbuf[self.fpos + k] = x[i + k] * self.win[self.fpos + k];
                }
                self.fpos += take;
                i += take;
                self.period_pos += take as u64;
                if self.fpos == self.nfft {
                    self.fft.forward(&mut self.fbuf);
                    for k in 0..self.nfft {
                        let p = self.fbuf[k].norm_sqr();
                        self.acc[k] += if p.is_finite() { p } else { 0.0 };
                    }
                    self.fpos = 0;
                    self.slices_done += 1;
                }
            } else {
                let to_next = if self.slices_done < SLICES {
                    self.slice_gap - in_slice
                } else {
                    self.period_len.saturating_sub(self.period_pos).max(1)
                };
                let skip = (to_next as usize).min(n - i);
                i += skip;
                self.period_pos += skip as u64;
            }
        }
    }

    fn search_evaluate(&mut self) {
        self.period += 1;
        let n = self.nfft;
        let p: Vec<f32> = (0..n).map(|k| self.acc[k] + self.acc_prev[k]).collect();
        std::mem::swap(&mut self.acc, &mut self.acc_prev);
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        let bin = self.rate / n as f64;
        let s: Vec<f32> = (0..n)
            .map(|j| {
                let k = (j + n / 2) % n;
                (p[(k + n - 1) % n] + p[k] + p[(k + 1) % n]) / 3.0
            })
            .collect();
        let f_of = |j: usize| (j as f64 - (n / 2) as f64) * bin;
        let mut ok = vec![false; n];
        let mut used = Vec::new();
        for j in 0..n {
            let f = f_of(j);
            if f.abs() > 0.45 * self.rate
                || (self.search_limit_hz > 0.0 && f.abs() > self.search_limit_hz)
                || self.dc_hz.is_some_and(|dc| (f - dc).abs() < 2000.0)
            {
                continue;
            }
            ok[j] = true;
            used.push(s[j]);
        }
        if used.len() < 16 {
            return;
        }
        let mid = used.len() / 2;
        used.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let floor = used[mid].max(1e-30);
        self.floor_db = 10.0 * floor.log10();
        let thr = floor * 2.0;
        let mut regs = Vec::new();
        let mut j = 0;
        while j < n {
            if !ok[j] || s[j] <= thr {
                j += 1;
                continue;
            }
            let (a, mut b, mut gap) = (j, j, 0);
            let mut k = j + 1;
            while k < n && ok[k] && (s[k] > thr || gap < 2) {
                if s[k] > thr {
                    b = k;
                    gap = 0;
                } else {
                    gap += 1;
                }
                k += 1;
            }
            let (mut ws, mut fs, mut peak) = (0f64, 0f64, 0f64);
            for q in a..=b {
                let w = (s[q] as f64 - floor as f64).max(0.0);
                ws += w;
                fs += w * f_of(q);
                peak = peak.max(s[q] as f64);
            }
            let width = (b - a + 1) as f64 * bin;
            if ws > 0.0 && width < 40000.0 {
                regs.push(Region {
                    freq: fs / ws,
                    width,
                    peak_db: 10.0 * (peak / floor as f64).log10(),
                });
            }
            j = b + 1;
        }
        let score = |r: &Region| r.peak_db + if r.width >= 6000.0 { 8.0 } else { 0.0 };
        regs.sort_by(|x, y| score(y).total_cmp(&score(x)));
        let now = self.now();
        let mut new_pending = Vec::new();
        for r in &regs {
            let hit = self.chans.iter().position(|c| {
                let cf = c.freq_now();
                let reach = if c.active.map(|k| RATES[k]) == Some(10500) {
                    7000.0
                } else {
                    (r.width / 2.0).max(1500.0)
                };
                (r.freq - cf).abs() < reach
            });
            if let Some(i) = hit {
                let c = &mut self.chans[i];
                c.last_seen = self.period;
                c.level_db = r.peak_db as f32;
                if !c.synced() && now - c.last_sync > 3.0 && (r.freq - c.freq).abs() > 400.0 {
                    let f = r.freq;
                    self.retune(i, f);
                }
            } else if (self.chans.len() < self.max_channels || r.width >= 6000.0)
                && !self.exclude.iter().any(|&f| (f - r.freq).abs() < 3000.0)
            {
                let reach = (r.width / 2.0).max(1500.0);
                let seen = self
                    .pending
                    .iter()
                    .any(|q| q.1 == self.period - 1 && (q.0 - r.freq).abs() < reach);
                new_pending.push((r.freq, self.period));
                if !seen {
                    continue;
                }
                if self.chans.len() >= self.max_channels && !self.free_slot() {
                    continue;
                }
                let id = self.next_id;
                self.next_id += 1;
                self.chans.push(Channel {
                    id,
                    freq: r.freq,
                    front: Front::new(self.rate, r.freq, 1),
                    dem: [None, None, None],
                    active: None,
                    last_seen: self.period,
                    last_sync: now,
                    last_good: 0.0,
                    level_db: r.peak_db as f32,
                    ebn0: 0.0,
                    frames: 0,
                    uw_misses: 0,
                    sus_ok: 0,
                    sus_bad: 0,
                    ber: 0.0,
                    announced: false,
                    su_dec: SuDecoder::default(),
                });
                let i = self.chans.len() - 1;
                self.retune(i, r.freq);
            }
        }
        self.pending = new_pending;
        self.regions = regs;
        let period = self.period;
        let exclude = std::mem::take(&mut self.exclude);
        self.chans
            .retain(|c| !(!c.synced() && exclude.iter().any(|&f| (f - c.freq).abs() < 3000.0)));
        self.exclude = exclude;
        self.chans.retain(|c| {
            let gone = period - c.last_seen > 8 && !c.synced();
            let useless = !c.synced() && now - c.last_sync > 40.0;
            !(gone || useless)
        });
    }

    /// table full: a new wide carrier takes the place of the weakest channel that holds no sync
    fn free_slot(&mut self) -> bool {
        let now = self.now();
        let mut worst: Option<usize> = None;
        for (i, c) in self.chans.iter().enumerate() {
            if c.synced() || now - c.last_sync < 10.0 {
                continue;
            }
            if worst.is_none_or(|w| c.level_db < self.chans[w].level_db) {
                worst = Some(i);
            }
        }
        match worst {
            Some(w) => {
                self.chans.remove(w);
                true
            }
            None => false,
        }
    }

    fn retune(&mut self, i: usize, f: f64) {
        let d = (self.rate / 48000.0).floor().max(1.0);
        let fs_ch = self.rate / d;
        let c = &mut self.chans[i];
        c.freq = f;
        c.front = Front::new(self.rate, f, d as u32);
        c.active = None;
        for k in 0..3 {
            c.dem[k] = Some(Demod::new(
                RATES[k],
                fs_ch,
                if RATES[k] == 10500 { 1500.0 } else { 700.0 },
            ));
        }
    }

    /// at each search boundary: duplicate channels on one carrier, and a rate that lost sync for long
    fn housekeeping(&mut self) {
        let now = self.now();
        let mut drop = Vec::new();
        for c in &self.chans {
            if !c.synced() {
                continue;
            }
            if self
                .chans
                .iter()
                .any(|o| o.id < c.id && o.synced() && (o.freq_now() - c.freq_now()).abs() < 1500.0)
            {
                drop.push(c.id);
            }
        }
        self.chans.retain(|c| !drop.contains(&c.id));
        let d = (self.rate / 48000.0).floor().max(1.0);
        let fs_ch = self.rate / d;
        for c in self.chans.iter_mut() {
            if c.active.is_some() && !c.synced() && now - c.last_sync > 20.0 {
                c.active = None;
                for k in 0..3 {
                    if c.dem[k].is_none() {
                        c.dem[k] = Some(Demod::new(
                            RATES[k],
                            fs_ch,
                            if RATES[k] == 10500 { 1500.0 } else { 700.0 },
                        ));
                    }
                }
            }
        }
    }

    fn channels_feed(&mut self, x: &[C], out: &mut RxOutput) {
        let mut tmp = std::mem::take(&mut self.tmp);
        let mut evs: Vec<FrameEvent> = Vec::new();
        for ci in 0..self.chans.len() {
            tmp.clear();
            self.chans[ci].front.process(x, &mut tmp);
            if tmp.is_empty() {
                continue;
            }
            for k in 0..3 {
                if let Some(d) = self.chans[ci].dem[k].as_mut() {
                    d.feed(&tmp, &mut evs);
                }
                for e in evs.drain(..) {
                    self.on_frame(ci, k, e, out);
                }
            }
        }
        self.tmp = tmp;
    }

    fn on_frame(&mut self, ci: usize, k: usize, e: FrameEvent, out: &mut RxOutput) {
        let now = self.now();
        let c = &mut self.chans[ci];
        c.frames += 1;
        if e.uw_errors < 0 {
            c.uw_misses += 1;
        }
        c.sus_ok += e.sus_ok as u64;
        c.sus_bad += e.sus_bad as u64;
        c.ber = e.channel_ber;
        c.ebn0 = e.ebn0_db;
        c.last_sync = now;
        if e.sus_ok > 0 {
            c.last_good = now;
        }
        self.sus_ok += e.sus_ok as u64;
        self.sus_bad += e.sus_bad as u64;
        self.frames_total += 1;
        if c.active != Some(k) && e.sus_ok >= e.bytes.len() / 24 {
            c.active = Some(k);
            for q in 0..3 {
                if q != k {
                    c.dem[q] = None;
                }
            }
            c.announced = true;
        }
        let bb = block_bytes(e.bit_rate);
        if bb == 0 || !e.bytes.len().is_multiple_of(bb) {
            return;
        }
        let offset = c.freq_now();
        let mut acars = Vec::new();
        let mut lgs = Vec::new();
        for blk in e.bytes.chunks_exact(bb) {
            for s in split_sus(blk) {
                *self
                    .types
                    .entry(if s.crc_ok { s.kind() } else { 0xff })
                    .or_insert(0) += 1;
                if !s.crc_ok || s.bytes[..10].iter().all(|&b| b == 0) {
                    continue;
                }
                self.chans[ci].su_dec.feed(&s, now, &mut acars, &mut lgs);
                self.note_system(&s, out);
            }
        }
        for l in lgs {
            self.logon(l, ci, out);
        }
        for m in acars {
            self.message(m, offset, e.bit_rate, out);
        }
    }

    fn push(&mut self, out: &mut RxOutput, d: Decode) {
        self.decodes += 1;
        out.decodes.push(d);
    }

    fn plane(&mut self, aes: u32, reg: &str) -> &mut Aircraft {
        let i = self.aircraft.iter().position(|a| {
            (aes != 0 && a.aes == aes) || (aes == 0 && !reg.is_empty() && a.reg == reg)
        });
        let i = match i {
            Some(i) => i,
            None => {
                if self.aircraft.len() >= MAX_AIRCRAFT
                    && let Some((o, _)) = self
                        .aircraft
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_heard.total_cmp(&b.1.last_heard))
                {
                    self.aircraft.remove(o);
                }
                self.aircraft.push(Aircraft {
                    aes,
                    reg: reg.to_string(),
                    ..Default::default()
                });
                self.aircraft.len() - 1
            }
        };
        &mut self.aircraft[i]
    }

    fn logon(&mut self, l: Logon, ci: usize, out: &mut RxOutput) {
        let now = self.now();
        if self
            .logons
            .iter()
            .rev()
            .take_while(|e| now - e.0 <= 30.0)
            .any(|e| e.1 == l)
        {
            self.repeats += 1;
            return;
        }
        self.logons.push_back((now, l, ci));
        while self.logons.len() > MAX_LOGONS {
            self.logons.pop_front();
        }
        self.logons_total += 1;
        let a = self.plane(l.aes_id, "");
        a.logged_on = Some(l.logon);
        a.last_heard = now;
        let reg = a.reg.clone();
        let what = if l.logon { "logon" } else { "logoff" };
        let d = Decode::new(
            self.id,
            format!(
                "Aero {what}: AES {:06X}{} GES {}",
                l.aes_id,
                if reg.is_empty() {
                    String::new()
                } else {
                    format!(" ({reg})")
                },
                l.ges_id
            ),
        )
        .field("type", what)
        .field("aes", format!("{:06X}", l.aes_id))
        .field("ges", l.ges_id);
        self.push(out, d);
    }

    fn note_system(&mut self, s: &su::Su, out: &mut RxOutput) {
        let si = parse_system_su(s);
        if si.kind != 2 && si.kind != 3 {
            return;
        }
        if let Some(e) = self.sys.iter_mut().find(|e| {
            e.kind == si.kind
                && e.sat_id == si.sat_id
                && e.ges == si.ges_id
                && (e.p_mhz - si.freq_mhz[0]).abs() < 1e-6
        }) {
            e.count += 1;
            return;
        }
        if self.sys.len() >= 24 {
            return;
        }
        self.sys.push(SysEntry {
            kind: si.kind,
            sat_id: si.sat_id,
            lon: si.lon_deg,
            ges: si.ges_id,
            bit_rate: si.bit_rate,
            p_mhz: si.freq_mhz[0],
            spot: si.spot_beam,
            count: 1,
        });
        let summary = if si.kind == 2 {
            format!(
                "Aero system table: satellite {} at {:.1}{}, P channel {:.4} MHz",
                si.sat_id,
                si.lon_deg.abs(),
                if si.lon_deg < 0.0 { 'W' } else { 'E' },
                si.freq_mhz[0]
            )
        } else {
            format!(
                "Aero system table: GES {} P channel {:.4} MHz at {} bit/s",
                si.ges_id, si.freq_mhz[0], si.bit_rate
            )
        };
        let d = Decode::new(self.id, summary)
            .field(
                "type",
                if si.kind == 2 {
                    "satellite"
                } else {
                    "P/R channel control"
                },
            )
            .field("p_mhz", format!("{:.4}", si.freq_mhz[0]));
        self.push(out, d);
    }

    fn message(&mut self, m: Acars, offset: f64, bit_rate: u32, out: &mut RxOutput) {
        let now = self.now();
        if self
            .messages
            .iter()
            .rev()
            .take_while(|e| now - e.time <= 120.0)
            .any(|e| {
                e.msg.aes_id == m.aes_id
                    && e.msg.uplink == m.uplink
                    && e.msg.label == m.label
                    && e.msg.text == m.text
            })
        {
            self.repeats += 1;
            return;
        }
        let pos = if m.crc_ok && !m.non_acars {
            parse_text_position(&m.label, &m.text)
        } else {
            None
        };
        let lt = if m.non_acars {
            "Non-ACARS user data".to_string()
        } else {
            label_text(&m.label)
        };
        let dec = if m.crc_ok && !m.non_acars {
            decode_text(&m.label, &m.text)
        } else {
            String::new()
        };
        self.messages_total += 1;
        let a = self.plane(m.aes_id, &m.registration);
        if !m.registration.is_empty() {
            a.reg = m.registration.clone();
        }
        if !m.flight.is_empty() {
            a.flight = m.flight.clone();
        }
        a.last_label = m.label.clone();
        a.messages += 1;
        a.last_heard = now;
        a.bit_rate = bit_rate;
        if let Some(p) = &pos {
            if let Some((la, lo)) = a.pos
                && ((p.lat - la).powi(2) + ((p.lon - lo) * p.lat.to_radians().cos()).powi(2)).sqrt()
                    > 0.01
            {
                let (p1, p2, dl) = (
                    la.to_radians(),
                    p.lat.to_radians(),
                    (p.lon - lo).to_radians(),
                );
                let y = dl.sin() * p2.cos();
                let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
                a.track = Some((y.atan2(x).to_degrees() + 360.0) % 360.0);
            }
            a.pos = Some((p.lat, p.lon));
            a.alt_ft = p.alt_ft;
            a.positions += 1;
        }
        if pos.is_some() {
            self.positions_total += 1;
        }
        let who = if m.registration.is_empty() {
            format!("AES {:06X}", m.aes_id)
        } else {
            m.registration.clone()
        };
        let dir = if m.uplink { "to" } else { "from" };
        let mut summary = format!("Aero ACARS {dir} {who} {}", m.label);
        if !m.flight.is_empty() {
            summary += &format!(" {}", m.flight);
        }
        if !m.text.is_empty() {
            summary += &format!(": {}", cut(&m.text, 100));
        }
        if !m.crc_ok {
            summary += " (CRC failed)";
        }
        let mut d = Decode::new(self.id, summary)
            .field("type", "ACARS")
            .field("dir", if m.uplink { "uplink" } else { "downlink" })
            .field("aes", format!("{:06X}", m.aes_id))
            .field("ges", m.ges_id)
            .field("registration", &m.registration)
            .field("flight", &m.flight)
            .field("label", &m.label)
            .field("label_text", &lt)
            .field("block", &m.block_id)
            .field("bit_rate", bit_rate)
            .field("crc_ok", m.crc_ok)
            .field("text", &m.text);
        if !m.msg_no.is_empty() {
            d = d.field("msg_no", &m.msg_no);
        }
        if !dec.is_empty() {
            d = d.field("decoded", &dec);
        }
        if let Some(p) = &pos {
            d = d.field("position", &p.kind).at(p.lat, p.lon);
            if let Some(alt) = p.alt_ft {
                d = d.field("alt_ft", alt);
            }
        }
        self.push(out, d);
        self.messages.push_back(MsgEntry {
            time: now,
            offset_hz: offset,
            msg: m,
            bit_rate,
            pos: pos.map(|p| (p.lat, p.lon)),
        });
        while self.messages.len() > MAX_MESSAGES {
            self.messages.pop_front();
        }
    }

    pub fn locked(&self) -> bool {
        self.chans
            .iter()
            .any(|c| c.best().is_some_and(|d| d.data_lock()))
    }

    pub fn best_ebn0(&self) -> Option<f32> {
        self.chans
            .iter()
            .filter_map(|c| c.best().filter(|d| d.data_lock()).map(|d| d.ebn0_db()))
            .reduce(f32::max)
    }

    /// (offset Hz, rate, state 0..3, Eb/N0, frames) of each channel
    pub fn channel_list(&self) -> Vec<(f64, u32, u8, f32, u64)> {
        self.chans
            .iter()
            .map(|c| {
                let d = c.best();
                let state = match d {
                    Some(d) if d.data_lock() => 3,
                    Some(d) if d.synced() => 2,
                    Some(d) if d.acquired() => 1,
                    _ => 0,
                };
                let rate = c.active.map(|k| RATES[k]).unwrap_or(if state >= 2 {
                    d.map(|d| d.bit_rate()).unwrap_or(0)
                } else {
                    0
                });
                (
                    c.freq_now(),
                    rate,
                    state,
                    d.map(|d| d.ebn0_db()).unwrap_or(0.0),
                    c.frames,
                )
            })
            .collect()
    }

    pub fn status_text(&self) -> String {
        let synced = self.chans.iter().filter(|c| c.synced()).count();
        format!(
            "{} channels ({} in sync), {} frames, {} ACARS, {} logons, {} aircraft",
            self.chans.len(),
            synced,
            self.frames_total,
            self.messages_total,
            self.logons_total,
            self.aircraft.len()
        )
    }

    pub fn tables(&self, out: &mut RxOutput) {
        let p = self.prefix;
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let f2 = |v: Option<f64>| v.map(|x| format!("{x:.4}")).unwrap_or_default();
        out.tables.push(TableOut {
            key: format!("{p}_messages"),
            title: "Aero ACARS messages".into(),
            columns: cols(&[
                "time s",
                "kHz",
                "bit/s",
                "dir",
                "AES",
                "GES",
                "registration",
                "flight",
                "label",
                "label text",
                "block",
                "msg no",
                "CRC",
                "lat",
                "lon",
                "text",
            ]),
            rows: self
                .messages
                .iter()
                .rev()
                .map(|e| {
                    let m = &e.msg;
                    vec![
                        format!("{:.1}", e.time),
                        format!("{:+.3}", e.offset_hz / 1000.0),
                        e.bit_rate.to_string(),
                        if m.uplink { "up" } else { "down" }.into(),
                        format!("{:06X}", m.aes_id),
                        m.ges_id.to_string(),
                        m.registration.clone(),
                        m.flight.clone(),
                        m.label.clone(),
                        if m.non_acars {
                            "Non-ACARS user data".into()
                        } else {
                            label_text(&m.label)
                        },
                        m.block_id.clone(),
                        m.msg_no.clone(),
                        if m.crc_ok { "ok" } else { "bad" }.into(),
                        f2(e.pos.map(|p| p.0)),
                        f2(e.pos.map(|p| p.1)),
                        cut(&m.text, 240),
                    ]
                })
                .collect(),
        });
        let mut air = self.aircraft.clone();
        air.sort_by(|a, b| b.last_heard.total_cmp(&a.last_heard));
        out.tables.push(TableOut {
            key: format!("{p}_aircraft"),
            title: "Aero aircraft".into(),
            columns: cols(&[
                "AES",
                "registration",
                "flight",
                "logged on",
                "messages",
                "positions",
                "lat",
                "lon",
                "alt ft",
                "track",
                "last label",
                "bit/s",
                "last heard s",
            ]),
            rows: air
                .iter()
                .map(|a| {
                    vec![
                        format!("{:06X}", a.aes),
                        a.reg.clone(),
                        a.flight.clone(),
                        a.logged_on
                            .map(|b| if b { "yes" } else { "no" })
                            .unwrap_or("")
                            .into(),
                        a.messages.to_string(),
                        a.positions.to_string(),
                        f2(a.pos.map(|p| p.0)),
                        f2(a.pos.map(|p| p.1)),
                        a.alt_ft.map(|v| v.to_string()).unwrap_or_default(),
                        a.track.map(|v| format!("{v:.0}")).unwrap_or_default(),
                        a.last_label.clone(),
                        if a.bit_rate > 0 {
                            a.bit_rate.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", a.last_heard),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_logons"),
            title: "Aero logons".into(),
            columns: cols(&["time s", "AES", "GES", "event", "channel"]),
            rows: self
                .logons
                .iter()
                .rev()
                .map(|(t, l, c)| {
                    vec![
                        format!("{t:.1}"),
                        format!("{:06X}", l.aes_id),
                        l.ges_id.to_string(),
                        if l.logon { "logon" } else { "logoff" }.into(),
                        c.to_string(),
                    ]
                })
                .collect(),
        });
        let now = self.now();
        out.tables.push(TableOut {
            key: format!("{p}_channels"),
            title: "Aero P channels".into(),
            columns: cols(&[
                "kHz",
                "bit/s",
                "state",
                "Eb/N0 dB",
                "level dB",
                "frames",
                "UW misses",
                "SUs ok",
                "SUs bad",
                "BER",
                "idle s",
            ]),
            rows: self
                .chans
                .iter()
                .zip(self.channel_list())
                .map(|(c, (off, rate, st, eb, fr))| {
                    vec![
                        format!("{:+.3}", off / 1000.0),
                        if rate > 0 {
                            rate.to_string()
                        } else {
                            String::new()
                        },
                        ["searching", "carrier", "frame sync", "data"][st as usize].into(),
                        format!("{eb:.1}"),
                        format!("{:.1}", c.level_db),
                        fr.to_string(),
                        c.uw_misses.to_string(),
                        c.sus_ok.to_string(),
                        c.sus_bad.to_string(),
                        format!("{:.3}", c.ber),
                        if c.last_good > 0.0 {
                            format!("{:.1}", now - c.last_good)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_system"),
            title: "Aero system table".into(),
            columns: cols(&[
                "kind",
                "satellite",
                "longitude",
                "GES",
                "bit/s",
                "P MHz",
                "spot beam",
                "count",
            ]),
            rows: self
                .sys
                .iter()
                .map(|e| {
                    vec![
                        if e.kind == 2 {
                            "satellite"
                        } else {
                            "P/R channel control"
                        }
                        .into(),
                        if e.sat_id >= 0 {
                            e.sat_id.to_string()
                        } else {
                            String::new()
                        },
                        if e.kind == 2 {
                            format!("{:.1}", e.lon)
                        } else {
                            String::new()
                        },
                        if e.ges >= 0 {
                            e.ges.to_string()
                        } else {
                            String::new()
                        },
                        if e.bit_rate > 0 {
                            e.bit_rate.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.4}", e.p_mhz),
                        if e.spot { "yes" } else { "" }.into(),
                        e.count.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_su_types"),
            title: "Aero signal units".into(),
            columns: cols(&["type", "name", "count"]),
            rows: self
                .types
                .iter()
                .map(|(t, n)| {
                    vec![
                        if *t == 0xff {
                            "-".into()
                        } else {
                            format!("{t:02X}")
                        },
                        if *t == 0xff {
                            "Bad CRC"
                        } else {
                            su::type_name(*t)
                        }
                        .into(),
                        n.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

/// The Inmarsat Aero receiver.
pub struct AeroRx {
    core: AeroCore,
    next_report: u64,
    written: u64,
    level_db: f32,
    buf: Vec<C>,
}

impl Default for AeroRx {
    fn default() -> Self {
        Self::new()
    }
}

impl AeroRx {
    pub fn new() -> AeroRx {
        AeroRx {
            core: AeroCore::new(ID, "aero", RATE),
            next_report: RATE as u64,
            written: 0,
            level_db: -100.0,
            buf: Vec::new(),
        }
    }
    pub fn core(&self) -> &AeroCore {
        &self.core
    }
}

impl Receiver for AeroRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let m = ((self.next_report - self.written) as usize).min(iq.len() - i);
            self.buf.clear();
            self.buf.extend(iq[i..i + m].iter().map(|&x| clean(x)));
            let p: f64 =
                self.buf.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / m.max(1) as f64;
            if m > 0 {
                self.level_db = 0.9 * self.level_db + 0.1 * (10.0 * p.max(1e-12).log10()) as f32;
            }
            let buf = std::mem::take(&mut self.buf);
            self.core.process(&buf, out);
            self.buf = buf;
            self.written += m as u64;
            i += m;
            if self.written >= self.next_report {
                self.next_report += RATE as u64;
                self.core.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.core.locked(),
            level_db: self.level_db,
            snr_db: self.core.best_ebn0(),
            text: self.core.status_text(),
            decodes: self.core.decodes,
        }
    }

    fn reset(&mut self) {
        self.core.reset_signal();
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(onair_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }

    fn set_tuning(&mut self, _center: f64, offset: f64) {
        self.core.dc_hz =
            (offset.is_finite() && offset != 0.0 && offset.abs() < 0.45 * RATE).then_some(-offset);
    }
}
