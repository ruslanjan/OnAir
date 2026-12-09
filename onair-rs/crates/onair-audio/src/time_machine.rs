// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Time machine" (port of the C++ `time_machine`): a rolling memory of the
//! last seconds of the radio's IQ, so the signal from just BEFORE an event
//! can be saved too. The engine tap converts each block to 8 bits and copies
//! it into a ring that is allocated in advance (no lock, no allocation,
//! never waits). A trigger names how much to keep before it and how much to
//! wait after it; a save thread copies that window out of the ring and
//! writes one `.cs8` file with SigMF metadata. A memory budget limits the
//! ring; a decimation (boxcar mean of 2, 4, 8 or 16) stretches it. A retune
//! throws the history away (it was at another centre frequency).

use crate::iqrec::{SigmfInfo, write_sigmf_beside};
use crate::timefmt::Utc;
use onair_core::{Complex32, Hz};
use onair_engine::{Tap, TapCtx, TapEvent, TapMask};
use onair_source::IqFormat;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// A saved file never gets bigger than this.
pub const MAX_FILE_BYTES: u64 = 4 << 30;

struct Ring {
    /// One stored sample per entry: I in the low byte, Q in the high byte.
    data: Box<[AtomicU16]>,
    decim: u32,
    rate: f64,
    /// Stored samples written so far (the position of the next one).
    head: AtomicU64,
    /// History older than this is not valid (a retune).
    base: AtomicU64,
    cancel: AtomicBool,
}

impl Ring {
    fn cap(&self) -> u64 {
        self.data.len() as u64
    }
    fn put(&self, pos: u64, i: i8, q: i8) {
        let v = u16::from(i as u8) | (u16::from(q as u8) << 8);
        self.data[(pos % self.cap()) as usize].store(v, Ordering::Relaxed);
    }
    fn get(&self, pos: u64) -> [u8; 2] {
        let v = self.data[(pos % self.cap()) as usize].load(Ordering::Relaxed);
        [v as u8, (v >> 8) as u8]
    }
}

fn q8(v: f32) -> i8 {
    if v.is_finite() {
        (v * 127.0).round().clamp(-127.0, 127.0) as i8
    } else {
        0
    }
}

/// What the time machine holds and did.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TimeMachineStats {
    pub enabled: bool,
    /// The ring's rate: the radio's rate divided by the decimation.
    pub stored_rate: f64,
    /// The radio's rate the ring was made for.
    pub radio_rate: f64,
    /// How far back the ring reaches when full.
    pub window_seconds: f64,
    /// History in the ring now.
    pub filled_seconds: f64,
    /// Memory the ring holds.
    pub bytes: u64,
    /// A save waits for its "after" part, or writes.
    pub saving: bool,
    /// Progress of the save, 0..100.
    pub save_pct: f64,
    /// Files written since the ring was made.
    pub saves: u32,
    pub last_path: PathBuf,
    pub last_seconds: f64,
    /// Samples of the window that were overwritten before they were saved.
    pub last_missing: u64,
    /// Why the last save failed.
    pub error: String,
}

#[derive(Default)]
struct Results {
    saves: u32,
    last_path: PathBuf,
    last_seconds: f64,
    last_missing: u64,
    error: String,
}

#[derive(Default)]
struct Shared {
    ring: Mutex<Option<Arc<Ring>>>,
    /// Changes each time the ring is replaced.
    generation: AtomicU64,
    /// The radio rate of the ring (f64 bits).
    radio_rate: AtomicU64,
    busy: AtomicBool,
    save_pos: AtomicU64,
    save_span: AtomicU64,
    results: Mutex<Results>,
}

/// The engine side: fills the ring.
pub struct TimeMachineTap {
    shared: Arc<Shared>,
    generation: u64,
    ring: Option<Arc<Ring>>,
    acc: Complex32,
    acc_n: u32,
    center: Hz,
    rate: f64,
}

impl TimeMachineTap {
    fn refresh(&mut self) {
        let g = self.shared.generation.load(Ordering::Acquire);
        if g != self.generation {
            self.generation = g;
            self.ring = self
                .shared
                .ring
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .clone();
            self.acc = Complex32::default();
            self.acc_n = 0;
        }
    }

    /// Adds a block of the radio's samples.
    pub fn push(&mut self, x: &[Complex32]) {
        self.refresh();
        let Some(r) = &self.ring else { return };
        let mut h = r.head.load(Ordering::Relaxed);
        if r.decim == 1 {
            for s in x {
                r.put(h, q8(s.re), q8(s.im));
                h += 1;
            }
        } else {
            let inv = 1.0 / r.decim as f32;
            for s in x {
                let v = if s.re.is_finite() && s.im.is_finite() {
                    *s
                } else {
                    Complex32::default()
                };
                self.acc += v;
                self.acc_n += 1;
                if self.acc_n == r.decim {
                    r.put(h, q8(self.acc.re * inv), q8(self.acc.im * inv));
                    self.acc = Complex32::default();
                    self.acc_n = 0;
                    h += 1;
                }
            }
        }
        r.head.store(h, Ordering::Release);
    }

    fn discard(&self) {
        if let Some(r) = &self.ring {
            r.base
                .store(r.head.load(Ordering::Acquire), Ordering::Release);
        }
    }
}

impl Tap for TimeMachineTap {
    fn name(&self) -> &str {
        "time machine"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Iq { samples, tuning } => {
                if tuning.center != self.center || tuning.source_rate != self.rate {
                    self.refresh();
                    self.discard();
                    self.center = tuning.center;
                    self.rate = tuning.source_rate;
                }
                self.push(samples);
            }
            TapEvent::Tuned(t) if t.center != self.center || t.source_rate != self.rate => {
                self.refresh();
                self.discard();
                self.center = t.center;
                self.rate = t.source_rate;
            }
            _ => {}
        }
    }
}

/// The UI side of the time machine.
pub struct TimeMachine {
    shared: Arc<Shared>,
    worker: Option<JoinHandle<()>>,
}

impl Default for TimeMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl TimeMachine {
    pub fn new() -> TimeMachine {
        TimeMachine {
            shared: Arc::default(),
            worker: None,
        }
    }

    /// A tap for the engine.
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(TimeMachineTap {
            shared: self.shared.clone(),
            generation: u64::MAX,
            ring: None,
            acc: Complex32::default(),
            acc_n: 0,
            center: f64::NAN,
            rate: f64::NAN,
        })
    }

    /// Makes the ring. `want_seconds` <= 0 (or no rate) switches it off and
    /// frees the ring. `decimate`: 1, 2, 4, 8 or 16. The window is cut to
    /// fit `budget_mb` (16..65536 MB). Returns the window in seconds (0 when
    /// off). A save that is running is cancelled.
    pub fn configure(
        &mut self,
        want_seconds: f64,
        radio_rate: f64,
        decimate: u32,
        budget_mb: u32,
    ) -> f64 {
        {
            let mut g = self.shared.ring.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(r) = g.take() {
                r.cancel.store(true, Ordering::Relaxed);
            }
            self.shared.generation.fetch_add(1, Ordering::AcqRel);
        }
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
        *self
            .shared
            .results
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = Results::default();
        if !(want_seconds > 0.0 && radio_rate > 0.0 && radio_rate.is_finite()) {
            return 0.0;
        }
        let d = match decimate {
            0..=1 => 1,
            2..=3 => 2,
            4..=7 => 4,
            8..=15 => 8,
            _ => 16,
        };
        let rate = radio_rate / f64::from(d);
        let budget = f64::from(budget_mb.clamp(16, 64 * 1024)) * 1_048_576.0;
        let want = want_seconds.min(24.0 * 3600.0) * rate * 2.0;
        let cap = (want.min(budget) / 2.0) as usize;
        if cap < 1024 {
            return 0.0;
        }
        let data: Box<[AtomicU16]> = (0..cap).map(|_| AtomicU16::new(0)).collect();
        let r = Arc::new(Ring {
            data,
            decim: d,
            rate,
            head: AtomicU64::new(0),
            base: AtomicU64::new(0),
            cancel: AtomicBool::new(false),
        });
        self.shared
            .radio_rate
            .store(radio_rate.to_bits(), Ordering::Relaxed);
        *self.shared.ring.lock().unwrap_or_else(|e| e.into_inner()) = Some(r);
        self.shared.generation.fetch_add(1, Ordering::AcqRel);
        cap as f64 / rate
    }

    pub fn off(&mut self) {
        self.configure(0.0, 0.0, 1, 0);
    }

    fn ring(&self) -> Option<Arc<Ring>> {
        self.shared
            .ring
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    pub fn enabled(&self) -> bool {
        self.ring().is_some()
    }

    /// Forget the history (any thread).
    pub fn discard(&self) {
        if let Some(r) = self.ring() {
            r.base
                .store(r.head.load(Ordering::Acquire), Ordering::Release);
        }
    }

    /// Saves the last `pre` seconds and the next `post` seconds around now
    /// to `path` (a `.cs8` file; a `.sigmf-meta` beside it when `sigmf`).
    /// Returns at once.
    pub fn trigger(
        &mut self,
        path: &Path,
        pre: f64,
        post: f64,
        center: Hz,
        sigmf: bool,
    ) -> Result<(), String> {
        let r = self.ring().ok_or("the time machine is off")?;
        if self.shared.busy.load(Ordering::Acquire) {
            return Err("a rewind save is already running".into());
        }
        let pre = if pre.is_finite() { pre.max(0.0) } else { 0.0 };
        let post = if post.is_finite() { post.max(0.0) } else { 0.0 };
        let head = r.head.load(Ordering::Acquire);
        let base = r.base.load(Ordering::Acquire);
        let oldest = base.max(head.saturating_sub(r.cap()));
        let start = oldest.max(head.saturating_sub((pre * r.rate) as u64));
        let end = head + (post * r.rate) as u64;
        if end <= start {
            return Err("nothing to save yet".into());
        }
        if (end - start) * 2 > MAX_FILE_BYTES {
            return Err("the file would be bigger than 4 GB: choose a shorter time".into());
        }
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| format!("cannot create the folder: {e}"))?;
        }
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
        let sh = self.shared.clone();
        sh.busy.store(true, Ordering::Release);
        sh.save_pos.store(0, Ordering::Relaxed);
        sh.save_span.store(end - start, Ordering::Relaxed);
        sh.results
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .error
            .clear();
        let path = path.to_path_buf();
        let th = std::thread::Builder::new()
            .name("onair-tmsave".into())
            .spawn(move || save(sh, r, path, start, end, center, sigmf))
            .map_err(|e| {
                self.shared.busy.store(false, Ordering::Release);
                format!("cannot start the save thread: {e}")
            })?;
        self.worker = Some(th);
        Ok(())
    }

    /// Waits for a running save to end (tests, shutdown).
    pub fn wait(&mut self) {
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }

    pub fn stats(&self) -> TimeMachineStats {
        let res = self
            .shared
            .results
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let mut s = TimeMachineStats {
            saves: res.saves,
            last_path: res.last_path.clone(),
            last_seconds: res.last_seconds,
            last_missing: res.last_missing,
            error: res.error.clone(),
            ..Default::default()
        };
        drop(res);
        let Some(r) = self.ring() else { return s };
        let (head, base) = (
            r.head.load(Ordering::Acquire),
            r.base.load(Ordering::Acquire),
        );
        s.enabled = true;
        s.stored_rate = r.rate;
        s.radio_rate = f64::from_bits(self.shared.radio_rate.load(Ordering::Relaxed));
        s.window_seconds = r.cap() as f64 / r.rate;
        s.filled_seconds = head.saturating_sub(base).min(r.cap()) as f64 / r.rate;
        s.bytes = r.cap() * 2;
        s.saving = self.shared.busy.load(Ordering::Acquire);
        let span = self.shared.save_span.load(Ordering::Relaxed);
        if s.saving && span > 0 {
            s.save_pct =
                100.0 * self.shared.save_pos.load(Ordering::Relaxed).min(span) as f64 / span as f64;
        }
        s
    }
}

impl Drop for TimeMachine {
    fn drop(&mut self) {
        self.off();
    }
}

fn save(
    sh: Arc<Shared>,
    r: Arc<Ring>,
    path: PathBuf,
    start: u64,
    end: u64,
    center: Hz,
    sigmf: bool,
) {
    let when = Utc::now().iso();
    let mut err = String::new();
    let (mut written, mut missing) = (0u64, 0u64);
    match std::fs::File::create(&path) {
        Err(e) => err = format!("cannot create {}: {e}", path.display()),
        Ok(f) => {
            let mut f = std::io::BufWriter::with_capacity(1 << 20, f);
            let mut pos = start;
            let mut last_head = r.head.load(Ordering::Acquire);
            let mut last_move = Instant::now();
            let mut blk = Vec::with_capacity(1 << 21);
            while pos < end && !r.cancel.load(Ordering::Relaxed) {
                let head = r.head.load(Ordering::Acquire);
                if head != last_head {
                    last_head = head;
                    last_move = Instant::now();
                }
                let upto = head.min(end);
                if upto <= pos {
                    if last_move.elapsed() > Duration::from_secs(3) {
                        break; // the radio stopped: keep what there is
                    }
                    std::thread::sleep(Duration::from_millis(10));
                    continue;
                }
                let n = (upto - pos).min(1 << 20);
                blk.clear();
                for p in pos..pos + n {
                    blk.extend_from_slice(&r.get(p));
                }
                // overwritten while we copied? (the producer went a whole ring ahead)
                if r.head.load(Ordering::Acquire) - pos > r.cap() {
                    missing += n;
                    if written == 0 {
                        pos += n; // nothing written yet: the file starts later
                        continue;
                    }
                    blk.fill(0); // keep the timing of what follows
                }
                if let Err(e) = f.write_all(&blk) {
                    err = format!("cannot write {} (disk full?): {e}", path.display());
                    break;
                }
                written += n;
                pos += n;
                sh.save_pos.store(pos - start, Ordering::Relaxed);
            }
            if let Err(e) = f.flush()
                && err.is_empty()
            {
                err = format!("cannot write {}: {e}", path.display());
            }
        }
    }
    if err.is_empty() && r.cancel.load(Ordering::Relaxed) {
        err = "cancelled".into();
    }
    if err.is_empty() && written == 0 {
        err = "no samples were saved".into();
    }
    if !err.is_empty() {
        let _ = std::fs::remove_file(&path);
    } else if sigmf {
        let info = SigmfInfo {
            format: Some(IqFormat::Cs8),
            rate: r.rate,
            center,
            datetime: when,
            samples: written,
            description: "OnAir time machine: the samples around a trigger".into(),
            ..Default::default()
        };
        let _ = write_sigmf_beside(&path, info);
    }
    let mut res = sh.results.lock().unwrap_or_else(|e| e.into_inner());
    if err.is_empty() {
        res.saves += 1;
        res.last_path = path;
        res.last_seconds = written as f64 / r.rate;
        res.last_missing = missing;
    } else {
        res.error = err;
    }
    drop(res);
    sh.busy.store(false, Ordering::Release);
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;
    use onair_engine::Tuning;

    fn tun(center: f64) -> Tuning {
        Tuning {
            mode: ModeId("fm"),
            center,
            offset: 0.0,
            source_rate: 10_000.0,
            channel_rate: 1000.0,
        }
    }

    fn block(start: usize, n: usize) -> Vec<Complex32> {
        // a ramp, so the position of each sample can be checked
        (start..start + n)
            .map(|i| Complex32::new(((i % 200) as f32 - 100.0) / 127.0, 0.5))
            .collect()
    }

    fn feed(tap: &mut Box<dyn Tap>, t: &Tuning, from: usize, n: usize) {
        let mut ctx = TapCtx::default();
        let b = block(from, n);
        tap.event(
            &TapEvent::Iq {
                samples: &b,
                tuning: t,
            },
            &mut ctx,
        );
    }

    #[test]
    fn ring_bounds_and_window() {
        let mut tm = TimeMachine::new();
        // 10 s at 10 kHz is 200 kB; a 16 MB budget holds it all
        assert_eq!(tm.configure(10.0, 10_000.0, 1, 16), 10.0);
        // 1 hour at 10 Msps does not fit in 16 MB: cut to the budget
        let w = tm.configure(3600.0, 10e6, 1, 16);
        assert!((w - 16.0 * 1_048_576.0 / 2.0 / 10e6).abs() < 1e-9);
        assert_eq!(tm.stats().bytes, 16 * 1_048_576);
        // decimation stretches the window
        let w4 = tm.configure(3600.0, 10e6, 5, 16);
        assert!((w4 - 4.0 * w).abs() < 1e-9);
        assert_eq!(tm.stats().stored_rate, 2.5e6);
        assert_eq!(tm.configure(0.0, 10e6, 1, 16), 0.0);
        assert!(!tm.stats().enabled);
    }

    #[test]
    fn saves_the_window_around_a_trigger() {
        let d = std::env::temp_dir().join(format!("onair-tm-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let mut tm = TimeMachine::new();
        let mut tap = tm.tap();
        tm.configure(2.0, 10_000.0, 1, 16); // 20 000 samples
        let t = tun(100e6);
        for k in 0..5 {
            feed(&mut tap, &t, k * 10_000, 10_000); // 5 s: the ring wraps
        }
        let s = tm.stats();
        assert_eq!(s.filled_seconds, 2.0);
        let p = d.join("tm.cs8");
        tm.trigger(&p, 1.0, 0.5, 100e6, true).unwrap();
        assert!(tm.trigger(&p, 1.0, 0.5, 100e6, true).is_err()); // busy
        feed(&mut tap, &t, 50_000, 10_000);
        tm.wait();
        let s = tm.stats();
        assert_eq!(s.error, "");
        assert_eq!(s.saves, 1);
        assert_eq!(s.last_seconds, 1.5);
        let raw = std::fs::read(&p).unwrap();
        assert_eq!(raw.len(), 15_000 * 2);
        // the first sample is sample 40 000 of the stream
        let want = block(40_000, 15_000);
        for (i, w) in want.iter().enumerate() {
            assert_eq!(raw[2 * i] as i8, q8(w.re), "sample {i}");
        }
        assert!(d.join("tm.sigmf-meta").exists());
        std::fs::remove_dir_all(d).ok();
    }

    #[test]
    fn retune_forgets_the_history() {
        let mut tm = TimeMachine::new();
        let mut tap = tm.tap();
        tm.configure(2.0, 10_000.0, 1, 16);
        feed(&mut tap, &tun(100e6), 0, 10_000);
        assert_eq!(tm.stats().filled_seconds, 1.0);
        let mut ctx = TapCtx::default();
        tap.event(&TapEvent::Tuned(&tun(101e6)), &mut ctx);
        assert_eq!(tm.stats().filled_seconds, 0.0);
        let p = std::env::temp_dir().join(format!("onair-tm-none-{}.cs8", std::process::id()));
        assert!(tm.trigger(&p, 5.0, 0.0, 0.0, false).is_err());
        tm.discard();
    }

    #[test]
    fn decimation_averages() {
        let mut tm = TimeMachine::new();
        let mut tap = tm.tap();
        tm.configure(1.0, 10_000.0, 2, 16);
        let mut ctx = TapCtx::default();
        let x = [
            Complex32::new(0.5, -0.5),
            Complex32::new(0.0, f32::NAN),
            Complex32::new(1.0, 1.0),
        ];
        tap.event(
            &TapEvent::Iq {
                samples: &x,
                tuning: &tun(1.0),
            },
            &mut ctx,
        );
        let tap2 = tm.ring().unwrap();
        assert_eq!(tap2.head.load(Ordering::Relaxed), 1);
        assert_eq!(tap2.get(0), [q8(0.25) as u8, q8(-0.25) as u8]);
    }
}
