// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receiver of every mode of the crate: complex baseband at 12 kHz -> USB audio -> slots of the UTC grid -> the slot
//! decoder (on a worker thread) -> one `Decode` per message and a table of the stations heard.
//!
//! Port of the slot part of core/src/hfdig/hfdig_ftx.cpp (`HfdigFtx::Impl::feed`, `schedule`, `worker`): the audio is
//! kept in a bounded buffer with the UTC time of its first sample; a slot is cut out once the audio has passed its window
//! (start offsets searched, the transmission, a guard of two symbols) and queued for the worker. The scheduler never
//! loops more than [`MAX_JOBS`] times per block, however far the clock jumps (the C++ fix "bound the FT8 slot
//! scheduler"), the queue holds at most [`MAX_JOBS`] slots (a slow computer gives up the oldest) and the buffer at most
//! the longest of five minutes and one period and a minute.
//!
//! The slot clock is the computer's clock by default, followed as the audio comes in (a jump of more than 2 s moves the
//! anchor at once, a smaller error is followed slowly). [`SlotClock`] lets a test or a file put sample 0 at a known UTC
//! time, or give its own clock function.

use crate::common::{AUDIO_RATE, DecState, FtxDecode, Slot, decode_slot};
use crate::msg77::grid_to_lat_lon;
use crate::wave::{FST4_PERIODS, Mode, Q65_PERIODS, dt_low, dt_range, spec_cfg};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use onair_dsp::{Sideband, SsbDemod};
use std::collections::VecDeque;
use std::fmt;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Most slots waiting for the decoder, and most slots queued from one block of audio.
pub const MAX_JOBS: usize = 6;
/// Most decodes waiting to be collected from the worker.
const MAX_DONE: usize = 1000;
/// Most rows of the table of stations heard.
pub const MAX_STATIONS: usize = 300;
/// The USB audio band kept, Hz.
const AUDIO_LO: f32 = 100.0;
const AUDIO_HI: f32 = 4000.0;

/// Where the slot clock comes from.
#[derive(Clone, Default)]
pub enum SlotClock {
    /// The computer's clock (UTC), followed as the audio comes in.
    #[default]
    System,
    /// Sample 0 of the stream is at this UTC time (s); no clock is read (a recording, a test).
    StreamStart(f64),
    /// A clock function giving UTC seconds, followed like the system clock.
    Func(Arc<dyn Fn() -> f64 + Send + Sync>),
}

impl fmt::Debug for SlotClock {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SlotClock::System => f.write_str("System"),
            SlotClock::StreamStart(t) => write!(f, "StreamStart({t})"),
            SlotClock::Func(_) => f.write_str("Func"),
        }
    }
}

fn system_utc() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// The settings of one receiver: mode, sub-mode, period.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Cfg {
    mode: Mode,
    sub: usize,
    period: f64,
    mirrored: bool,
}

impl Cfg {
    fn period(&self) -> f64 {
        spec_cfg(self.mode, self.sub, self.period).period
    }

    /// The window of a slot against its start (s), and the start offsets searched.
    fn window(&self) -> (f64, f64, f64, f64) {
        let s = spec_cfg(self.mode, self.sub, self.period);
        let len = s.nn as f64 * s.sym_sec;
        let dt_max = dt_range(self.mode, s.period);
        let dt_min = -dt_low(self.mode, s.period);
        let guard = 2.0 * s.sym_sec;
        (
            s.t0 + dt_min - guard,
            s.t0 + len + dt_max + guard,
            dt_min,
            dt_max,
        )
    }

    fn label(&self) -> String {
        let s = spec_cfg(self.mode, self.sub, self.period);
        let letter = (b'A' + self.sub.min(25) as u8) as char;
        match self.mode {
            Mode::Jt65 | Mode::Jt4 => format!("{}{letter}", self.mode.name()),
            Mode::Q65 => format!("Q65-{}{letter}", s.period),
            Mode::Fst4 | Mode::Fst4w => format!("{}-{}", self.mode.name(), s.period),
            Mode::Msk144 if s.period > 20.0 => "MSK144 30 s".to_owned(),
            m => m.name().to_owned(),
        }
    }
}

/// What the worker thread and the receiver share.
#[derive(Default)]
struct Shared {
    jobs: VecDeque<Slot>,
    done: VecDeque<FtxDecode>,
    busy: bool,
    quit: bool,
    clear: bool,
}

type SharedRef = Arc<(Mutex<Shared>, Condvar)>;

fn lock(sh: &SharedRef) -> MutexGuard<'_, Shared> {
    sh.0.lock().unwrap_or_else(|e| e.into_inner())
}

/// Decodes one slot, never letting a panic out (a decoder bug loses the slot and the hash tables, not the receiver).
fn decode_guarded(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| decode_slot(s, st))) {
        Ok(d) => d,
        Err(_) => {
            log::warn!(
                "wsjt: the {:?} decoder failed on a slot; slot dropped",
                s.mode
            );
            *st = DecState::default();
            Vec::new()
        }
    }
}

fn worker(sh: SharedRef) {
    let mut st = DecState::default();
    loop {
        let job = {
            let mut g = lock(&sh);
            g.busy = false;
            sh.1.notify_all();
            while !g.quit && g.jobs.is_empty() {
                g = sh.1.wait(g).unwrap_or_else(|e| e.into_inner());
            }
            if g.quit {
                return;
            }
            if g.clear {
                g.clear = false;
                st = DecState::default();
            }
            g.busy = true;
            match g.jobs.pop_front() {
                Some(j) => j,
                None => continue,
            }
        };
        let res = decode_guarded(&job, &mut st);
        let mut g = lock(&sh);
        if g.clear {
            continue;
        }
        for d in res {
            if g.done.len() >= MAX_DONE {
                g.done.pop_front();
            }
            g.done.push_back(d);
        }
    }
}

/// The decoder: on a worker thread, or (tests, or when no thread can be started) in `process` itself.
enum Engine {
    Thread(SharedRef),
    Inline(Box<DecState>, VecDeque<FtxDecode>),
}

impl Drop for Engine {
    fn drop(&mut self) {
        if let Engine::Thread(sh) = self {
            lock(sh).quit = true;
            sh.1.notify_all();
        }
    }
}

/// One row of the table of stations heard.
#[derive(Clone, Debug)]
struct StationRow {
    call: String,
    grid: String,
    snr: f32,
    hz: f32,
    slot_utc: f64,
    count: u32,
    msg: String,
    seq: u64,
}

/// The receiver of one mode of the crate.
pub struct WsjtRx {
    id: ModeId,
    cfg: Cfg,
    clock: SlotClock,
    threaded: bool,
    demod: SsbDemod,
    /// Output samples of the demodulator lag its input by this many samples.
    delay: f64,
    tmp: Vec<Complex32>,
    audio: Vec<f32>,
    /// Audio (12 kHz); `base` is the stream index of buf[0].
    buf: Vec<f32>,
    base: i64,
    n_audio: i64,
    first: bool,
    follow: bool,
    anchor_utc: f64,
    err_ema: f64,
    /// Start (UTC) of the next slot to decode; NaN until the clock is known.
    next_slot: f64,
    engine: Option<Engine>,
    stations: Vec<StationRow>,
    seq: u64,
    tuned: Option<Hz>,
    decodes: u64,
    dropped: u64,
    last_snr: Option<f32>,
    last_decode_utc: f64,
    level_db: f32,
}

impl WsjtRx {
    /// The receiver of `id` (ft8 ft4 ft2 wspr jt65 jt9 q65 fst4 msk144 jt4): system clock, worker thread.
    pub fn new(id: ModeId) -> WsjtRx {
        let mode = match id.as_str() {
            "ft4" => Mode::Ft4,
            "ft2" => Mode::Ft2,
            "wspr" => Mode::Wspr,
            "jt65" => Mode::Jt65,
            "jt9" => Mode::Jt9,
            "q65" => Mode::Q65,
            "fst4" => Mode::Fst4,
            "msk144" => Mode::Msk144,
            "jt4" => Mode::Jt4,
            _ => Mode::Ft8,
        };
        let period = spec_cfg(mode, 0, 0.0).period;
        let demod = SsbDemod::new(AUDIO_RATE as f32, Sideband::Upper, AUDIO_LO, AUDIO_HI);
        // the demodulator's low-pass (same design as SsbDemod::new) delays the audio by half its length
        let fs = AUDIO_RATE as f32;
        let half = (AUDIO_HI - AUDIO_LO) / 2.0;
        let taps = onair_dsp::fir::lowpass_taps(half / fs, (250.0 / fs).max(0.002)).len();
        WsjtRx {
            id,
            cfg: Cfg {
                mode,
                sub: 0,
                period,
                mirrored: mode.is_ftx() && mode != Mode::Wspr,
            },
            clock: SlotClock::System,
            threaded: true,
            demod,
            delay: (taps.saturating_sub(1)) as f64 / 2.0,
            tmp: Vec::new(),
            audio: Vec::new(),
            buf: Vec::new(),
            base: 0,
            n_audio: 0,
            first: true,
            follow: true,
            anchor_utc: 0.0,
            err_ema: 0.0,
            next_slot: f64::NAN,
            engine: None,
            stations: Vec::new(),
            seq: 0,
            tuned: None,
            decodes: 0,
            dropped: 0,
            last_snr: None,
            last_decode_utc: f64::NEG_INFINITY,
            level_db: -120.0,
        }
    }

    /// Uses this slot clock (from the next sample on: the receiver is reset).
    pub fn with_clock(mut self, clock: SlotClock) -> WsjtRx {
        self.clock = clock;
        self.reset();
        self
    }

    /// Decodes in `process` itself instead of on a worker thread (tests: the decodes of a slot come out of the call
    /// that completes it). `process` then takes as long as the decoder.
    pub fn inline(mut self) -> WsjtRx {
        self.threaded = false;
        self.engine = None;
        self
    }

    /// Slots waiting for the decoder or being decoded.
    pub fn pending(&self) -> usize {
        match &self.engine {
            Some(Engine::Thread(sh)) => {
                let g = lock(sh);
                g.jobs.len() + usize::from(g.busy)
            }
            _ => 0,
        }
    }

    /// Waits until the worker has decoded every queued slot, at most `timeout` (tests and tools; never called by
    /// `process`). True when idle.
    pub fn wait_idle(&self, timeout: Duration) -> bool {
        let Some(Engine::Thread(sh)) = &self.engine else {
            return true;
        };
        let t_end = std::time::Instant::now() + timeout;
        let mut g = lock(sh);
        while g.busy || !g.jobs.is_empty() {
            let now = std::time::Instant::now();
            if now >= t_end {
                return false;
            }
            g = match sh.1.wait_timeout(g, t_end - now) {
                Ok((g, _)) => g,
                Err(e) => e.into_inner().0,
            };
        }
        true
    }

    fn utc_of(&self, k: f64) -> f64 {
        self.anchor_utc + (k - self.delay) / AUDIO_RATE
    }

    fn now(&self) -> f64 {
        match &self.clock {
            SlotClock::Func(f) => f(),
            _ => system_utc(),
        }
    }

    fn engine(&mut self) -> &mut Engine {
        if self.engine.is_none() {
            let mut e = None;
            if self.threaded {
                let sh: SharedRef = Arc::new((Mutex::new(Shared::default()), Condvar::new()));
                let s2 = sh.clone();
                match std::thread::Builder::new()
                    .name(format!("onair-{}", self.id.as_str()))
                    .spawn(move || worker(s2))
                {
                    Ok(_) => e = Some(Engine::Thread(sh)),
                    Err(err) => log::warn!("wsjt: no decoder thread ({err}); decoding inline"),
                }
            }
            self.engine =
                Some(e.unwrap_or_else(|| Engine::Inline(Box::default(), VecDeque::new())));
        }
        self.engine
            .get_or_insert_with(|| Engine::Inline(Box::default(), VecDeque::new()))
    }

    fn submit(&mut self, s: Slot) {
        let mut dropped = 0;
        match self.engine() {
            Engine::Thread(sh) => {
                let mut g = lock(sh);
                // a slow computer: never more than a few slots waiting; the oldest are given up
                while g.jobs.len() >= MAX_JOBS {
                    g.jobs.pop_front();
                    dropped += 1;
                }
                g.jobs.push_back(s);
                sh.1.notify_one();
            }
            Engine::Inline(st, done) => {
                for d in decode_guarded(&s, st) {
                    if done.len() >= MAX_DONE {
                        done.pop_front();
                    }
                    done.push_back(d);
                }
            }
        }
        self.dropped += dropped;
    }

    fn take_done(&mut self) -> Vec<FtxDecode> {
        match &mut self.engine {
            Some(Engine::Thread(sh)) => lock(sh).done.drain(..).collect(),
            Some(Engine::Inline(_, done)) => done.drain(..).collect(),
            None => Vec::new(),
        }
    }

    /// Queues every slot whose window the audio has passed, and trims the buffer.
    fn schedule(&mut self) {
        let p = self.cfg.period();
        if self.buf.is_empty() || !(p > 0.0) {
            return;
        }
        let (a, b, dt_min, dt_max) = self.cfg.window();
        let u_start = self.utc_of(self.base as f64);
        let u_end = self.utc_of((self.base + self.buf.len() as i64) as f64);
        if !u_start.is_finite() || !u_end.is_finite() {
            return;
        }
        if self.next_slot.is_nan() {
            // start mid-slot: a transmission missing more than its first second waits for the next slot
            let mut s = (u_start / p).floor() * p;
            let over =
                u_start - s - spec_cfg(self.cfg.mode, self.cfg.sub, self.cfg.period).t0 - 1.0;
            if over > 0.0 {
                s += p * (over / p).ceil();
            }
            self.next_slot = s;
        }
        // the clock jumped far ahead: skip straight to the last slots, never slot by slot
        let complete = ((u_end - b - self.next_slot) / p).floor() + 1.0;
        if complete > MAX_JOBS as f64 {
            self.next_slot += (complete - MAX_JOBS as f64) * p;
            if !self.next_slot.is_finite() {
                self.next_slot = f64::NAN;
                return;
            }
        }
        for _ in 0..MAX_JOBS {
            let s = self.next_slot;
            if u_end < s + b {
                break;
            }
            self.next_slot = s + p;
            let ja = (s + a - self.anchor_utc) * AUDIO_RATE + self.delay;
            let i0 = ja.floor();
            let nwin = ((b - a) * AUDIO_RATE).ceil().max(0.0) as usize;
            let x0 = a + (i0 - ja) / AUDIO_RATE;
            let i0 = i0 as i64;
            let mut x = vec![0f32; nwin];
            for (i, v) in x.iter_mut().enumerate() {
                let k = i0 + i as i64 - self.base;
                if k >= 0 && (k as usize) < self.buf.len() {
                    *v = self.buf[k as usize];
                }
            }
            let mut sl = Slot::new(self.cfg.mode, x, x0);
            sl.sub = self.cfg.sub;
            sl.period = p;
            sl.dt_min = dt_min;
            sl.dt_max = dt_max;
            sl.slot_utc = s;
            sl.mirrored = self.cfg.mirrored;
            self.submit(sl);
        }
        // keep what the next slot needs, never more than five minutes (or a period and a minute)
        if self.next_slot.is_finite() {
            let keep =
                ((self.next_slot + a - 1.0 - self.anchor_utc) * AUDIO_RATE + self.delay).floor();
            if keep.is_finite() {
                let drop = (keep as i64 - self.base).clamp(0, self.buf.len() as i64) as usize;
                self.buf.drain(..drop);
                self.base += drop as i64;
            }
        }
        let cap = (300f64.max(p + 60.0) * AUDIO_RATE) as usize;
        if self.buf.len() > cap {
            let d = self.buf.len() - cap;
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    fn emit(&mut self, d: FtxDecode, out: &mut RxOutput) {
        self.decodes += 1;
        self.last_snr = Some(d.snr_db);
        self.last_decode_utc = d.slot_utc;
        let utc = hms(d.slot_utc);
        let mut summary = format!(
            "{utc} {:+3} dB {:+.1} s {:>4.0} Hz  {}",
            d.snr_db, d.dt, d.hz, d.msg
        );
        if d.mirrored {
            summary.push_str("  (mirrored)");
        }
        let mut dec = Decode::new(self.id, summary)
            .field("mode", self.cfg.label())
            .field("message", &d.msg)
            .field("snr_db", d.snr_db)
            .field("dt_s", format!("{:.2}", d.dt))
            .field("audio_hz", format!("{:.1}", d.hz))
            .field("slot_utc", &utc);
        if let Some(c) = self.tuned {
            dec = dec.field("rf_hz", format!("{:.0}", c + f64::from(d.hz)));
        }
        if !d.call.is_empty() {
            dec = dec.field("call", &d.call);
        }
        if !d.grid.is_empty() {
            dec = dec.field("grid", &d.grid);
        }
        if let Some(p) = d.dbm {
            dec = dec.field("dbm", p);
        }
        if d.cq {
            dec = dec.field("cq", true);
        }
        if d.mirrored {
            dec = dec.field("mirrored", true);
        }
        if self.follow && d.slot_utc.is_finite() && d.slot_utc > 0.0 {
            dec.time = UNIX_EPOCH + Duration::from_secs_f64(d.slot_utc);
        }
        if let Some((lat, lon)) = grid_to_lat_lon(&d.grid) {
            dec = dec.at(lat, lon);
        }
        out.decodes.push(dec);
        out.text.push(TextOut {
            channel: "decodes".to_owned(),
            text: format!(
                "{utc} {:+3} {:+.1} {:>4.0} {}\n",
                d.snr_db, d.dt, d.hz, d.msg
            ),
        });
        self.note_station(&d);
    }

    fn note_station(&mut self, d: &FtxDecode) {
        if d.call.is_empty() || d.call.starts_with('<') {
            return;
        }
        self.seq += 1;
        if let Some(r) = self.stations.iter_mut().find(|r| r.call == d.call) {
            if !d.grid.is_empty() {
                r.grid = d.grid.clone();
            }
            r.snr = d.snr_db;
            r.hz = d.hz;
            r.slot_utc = d.slot_utc;
            r.count = r.count.saturating_add(1);
            r.msg = d.msg.clone();
            r.seq = self.seq;
            return;
        }
        if self.stations.len() >= MAX_STATIONS
            && let Some(i) = self
                .stations
                .iter()
                .enumerate()
                .min_by_key(|(_, r)| r.seq)
                .map(|(i, _)| i)
        {
            self.stations.swap_remove(i);
        }
        self.stations.push(StationRow {
            call: d.call.clone(),
            grid: d.grid.clone(),
            snr: d.snr_db,
            hz: d.hz,
            slot_utc: d.slot_utc,
            count: 1,
            msg: d.msg.clone(),
            seq: self.seq,
        });
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<&StationRow> = self.stations.iter().collect();
        rows.sort_by_key(|r| std::cmp::Reverse(r.seq));
        TableOut {
            key: format!("{}-stations", self.id.as_str()),
            title: format!("{} stations heard", self.cfg.mode.name()),
            columns: [
                "Call",
                "Grid",
                "SNR dB",
                "Audio Hz",
                "Last UTC",
                "Heard",
                "Last message",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: rows
                .iter()
                .map(|r| {
                    vec![
                        r.call.clone(),
                        r.grid.clone(),
                        format!("{:+}", r.snr),
                        format!("{:.0}", r.hz),
                        hms(r.slot_utc),
                        r.count.to_string(),
                        r.msg.clone(),
                    ]
                })
                .collect(),
        }
    }

    /// The stations heard, newest first, as (call, grid).
    pub fn stations(&self) -> Vec<(String, String)> {
        self.table()
            .rows
            .into_iter()
            .map(|r| (r[0].clone(), r[1].clone()))
            .collect()
    }

    fn clear_stream(&mut self) {
        self.demod.reset();
        self.buf.clear();
        self.base = 0;
        self.n_audio = 0;
        self.first = true;
        self.err_ema = 0.0;
        self.next_slot = f64::NAN;
        match &mut self.engine {
            Some(Engine::Thread(sh)) => {
                let mut g = lock(sh);
                g.jobs.clear();
                g.done.clear();
                g.clear = true;
            }
            Some(Engine::Inline(st, done)) => {
                **st = DecState::default();
                done.clear();
            }
            None => {}
        }
    }
}

/// "HHMMSS" of a UTC time in seconds.
fn hms(t: f64) -> String {
    if !t.is_finite() {
        return "------".to_owned();
    }
    let s = t.rem_euclid(86_400.0).floor() as u32;
    format!("{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

const SUBS_JT65: [&str; 3] = ["A", "B", "C"];
const SUBS_Q65: [&str; 5] = ["A", "B", "C", "D", "E"];
const SUBS_JT4: [&str; 7] = ["A", "B", "C", "D", "E", "F", "G"];

fn period_text(p: f64) -> String {
    format!("{}", p.round() as i64)
}

impl Receiver for WsjtRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            if self.first {
                self.first = false;
                match self.clock {
                    SlotClock::StreamStart(t) if t.is_finite() => {
                        self.follow = false;
                        self.anchor_utc = t;
                    }
                    _ => {
                        self.follow = true;
                        // the clock is the time of the last sample of this block
                        self.anchor_utc = self.now() - iq.len() as f64 / AUDIO_RATE;
                    }
                }
            }
            // NaN or infinite samples (a broken file, a driver fault) become silence
            self.tmp.clear();
            self.tmp.extend(iq.iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Complex32::default()
                }
            }));
            let mut audio = std::mem::take(&mut self.audio);
            self.demod.process(&self.tmp, &mut audio);
            let pw = audio
                .iter()
                .map(|v| f64::from(*v) * f64::from(*v))
                .sum::<f64>()
                / audio.len().max(1) as f64;
            self.level_db = (10.0 * pw.max(1e-12).log10()) as f32;
            self.buf.extend_from_slice(&audio);
            self.audio = audio;
            self.n_audio += iq.len() as i64;
            if self.follow {
                // follow the clock; a jump (a stall, the clock set) moves the anchor at once
                let err = self.now() - self.utc_of(self.n_audio as f64 + self.delay);
                if err.is_finite() {
                    self.err_ema += 0.05 * (err - self.err_ema);
                    if err.abs() > 2.0 {
                        self.anchor_utc += err;
                        self.err_ema = 0.0;
                    } else if self.err_ema.abs() > 0.2 {
                        self.anchor_utc += self.err_ema;
                        self.err_ema = 0.0;
                    }
                }
            }
            self.schedule();
        }
        let done = self.take_done();
        if !done.is_empty() {
            for d in done {
                self.emit(d, out);
            }
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let p = self.cfg.period();
        let now = self.utc_of(self.n_audio as f64 + self.delay);
        let mut text = format!(
            "{} {}",
            self.cfg.label(),
            if self.follow {
                "system clock"
            } else {
                "stream clock"
            }
        );
        if self.next_slot.is_finite() {
            text.push_str(&format!(", next slot {}", hms(self.next_slot)));
        }
        let pending = self.pending();
        if pending > 0 {
            text.push_str(&format!(", decoding {pending}"));
        }
        let dropped = self.dropped;
        if dropped > 0 {
            text.push_str(&format!(", {dropped} slots dropped (slow computer)"));
        }
        RxStatus {
            locked: now - self.last_decode_utc < 3.0 * p,
            level_db: self.level_db,
            snr_db: self.last_snr,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear_stream();
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        let mut v = Vec::new();
        let clock = if matches!(self.clock, SlotClock::StreamStart(_)) {
            "stream"
        } else {
            "system"
        };
        v.push(Param::choice(
            "clock",
            "Slot clock",
            clock,
            &["system", "stream"],
        ));
        match c.mode {
            Mode::Ft8 | Mode::Ft4 | Mode::Ft2 => {
                v.push(Param::bool(
                    "mirrored",
                    "Also decode mirrored (LSB) signals",
                    c.mirrored,
                ));
            }
            Mode::Jt65 => v.push(Param::choice(
                "submode",
                "Sub-mode",
                SUBS_JT65[c.sub.min(2)],
                &SUBS_JT65,
            )),
            Mode::Jt4 => v.push(Param::choice(
                "submode",
                "Sub-mode",
                SUBS_JT4[c.sub.min(6)],
                &SUBS_JT4,
            )),
            Mode::Q65 => {
                v.push(Param::choice(
                    "submode",
                    "Sub-mode",
                    SUBS_Q65[c.sub.min(4)],
                    &SUBS_Q65,
                ));
                let opts: Vec<String> = Q65_PERIODS.iter().map(|p| period_text(*p)).collect();
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "period",
                    "Period (s)",
                    &period_text(c.period()),
                    &o,
                ));
            }
            Mode::Fst4 | Mode::Fst4w => {
                let var = if c.mode == Mode::Fst4w {
                    "FST4W"
                } else {
                    "FST4"
                };
                v.push(Param::choice("variant", "Variant", var, &["FST4", "FST4W"]));
                let opts: Vec<String> = FST4_PERIODS.iter().map(|p| period_text(*p)).collect();
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "period",
                    "Period (s)",
                    &period_text(c.period()),
                    &o,
                ));
            }
            Mode::Msk144 => v.push(Param::choice(
                "period",
                "Period (s)",
                &period_text(c.period()),
                &["15", "30"],
            )),
            Mode::Wspr | Mode::Jt9 => {}
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let Some(p) = self.params().into_iter().find(|p| p.key == key) else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        p.kind.check(value)?;
        let old = self.cfg;
        match key {
            "clock" => {
                self.clock = if value == "stream" {
                    SlotClock::StreamStart(0.0)
                } else {
                    SlotClock::System
                };
                self.clear_stream();
                return Ok(());
            }
            "mirrored" => self.cfg.mirrored = value == "true",
            "submode" => {
                let b = value.as_bytes().first().copied().unwrap_or(b'A');
                self.cfg.sub = usize::from(b.saturating_sub(b'A'));
            }
            "period" => self.cfg.period = value.trim().parse::<f64>().unwrap_or(self.cfg.period),
            "variant" => {
                self.cfg.mode = if value == "FST4W" {
                    Mode::Fst4w
                } else {
                    Mode::Fst4
                };
                // FST4W has no period below two minutes
                if self.cfg.mode == Mode::Fst4w && self.cfg.period() < 120.0 {
                    self.cfg.period = 120.0;
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if self.cfg.mode == Mode::Fst4w && self.cfg.period() < 120.0 {
            self.cfg = old;
            return Err(Error::Format(format!(
                "\"{value}\": FST4W periods are 120 s and longer"
            )));
        }
        if self.cfg != old && (self.cfg.period() != old.period() || self.cfg.mode != old.mode) {
            // another slot grid: start again
            self.clear_stream();
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        self.tuned = if f.is_finite() && center > 0.0 {
            Some(f)
        } else {
            None
        };
    }
}
