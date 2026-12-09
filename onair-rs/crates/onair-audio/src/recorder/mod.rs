// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Record audio": saves the receiver's audio (before the volume) to a
//! 16-bit WAV file. An engine tap copies each audio block into a bounded
//! queue; a writer thread gates and writes. Options as in the C++ app: a
//! gate (save only while there is sound, with a pre-roll and a hang) and a
//! split (one file per transmission). A change of the audio rate (another
//! mode) ends the file and starts the next one. The audio can go through the
//! clean-up chain first (`AudioRecOptions::cleanup`).

use crate::cleanup::{CleanupChain, CleanupSettings};
use crate::timefmt::{Utc, safe_id};
use crate::wav::{WAV_MAX_DATA, WavWriter, nth_path};
use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
use onair_core::AudioBlock;
use onair_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

/// Audio blocks the queue holds (about 10 s of 20 ms blocks).
const QUEUE_BLOCKS: usize = 512;

/// The settings of one recording.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct AudioRecOptions {
    /// Save only while there is sound (block level at or above `gate_db`).
    pub gated: bool,
    /// With the gate: one file per transmission instead of one file with
    /// the silence cut out.
    pub split: bool,
    /// Block RMS level (dBFS) that counts as sound.
    pub gate_db: f64,
    pub hang_sec: f64,
    pub pre_roll_sec: f64,
    /// With split: a new file after this much silence.
    pub split_after_sec: f64,
    /// Put the audio through the clean-up chain before it is saved. With
    /// `skip_silence` (and the gate stage on), nothing is saved while the
    /// clean-up gate is closed.
    pub cleanup: Option<CleanupSettings>,
}

/// What the recorder did so far.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AudioRecStats {
    pub active: bool,
    /// The file being written, or the last one.
    pub path: PathBuf,
    /// Files written in this recording (more than one when split).
    pub files: u32,
    /// Audio saved, seconds (the gaps the gate cut out are not counted).
    pub seconds: f64,
    pub bytes: u64,
    /// Of the audio (0 until the first audio arrives).
    pub rate: u32,
    pub channels: u16,
    /// Sound is present now (always true without the gate).
    pub gate_open: bool,
    /// Frames lost because the writer could not keep up.
    pub dropped: u64,
    /// Why it ended by itself.
    pub error: String,
}

/// "onair_audio_fm_93.900MHz_20261017-101500.wav" (UTC time).
pub fn audio_file_name(mode: &str, freq_hz: f64, when: Utc) -> String {
    let id = safe_id(mode, "audio");
    if freq_hz > 0.0 && freq_hz.is_finite() {
        format!(
            "onair_audio_{id}_{:.3}MHz_{}.wav",
            freq_hz / 1e6,
            when.stamp()
        )
    } else {
        format!("onair_audio_{id}_{}.wav", when.stamp())
    }
}

struct Block {
    rate: u32,
    /// Interleaved stereo.
    st: Vec<f32>,
}

#[derive(Default)]
struct Shared {
    active: AtomicBool,
    dropped: AtomicU64,
    stats: Mutex<AudioRecStats>,
}

/// The engine side: copies audio blocks into the queue while recording.
pub struct AudioRecTap {
    tx: Sender<Block>,
    shared: Arc<Shared>,
}

impl Tap for AudioRecTap {
    fn name(&self) -> &str {
        "audio recorder"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        let TapEvent::Audio(a) = ev else { return };
        if !self.shared.active.load(Ordering::Relaxed) || a.rate == 0 {
            return;
        }
        let st = to_stereo(a);
        let frames = (st.len() / 2) as u64;
        if let Err(TrySendError::Full(_)) = self.tx.try_send(Block { rate: a.rate, st }) {
            self.shared.dropped.fetch_add(frames, Ordering::Relaxed);
        }
    }
}

/// An audio block as interleaved stereo; NaN becomes 0.
pub fn to_stereo(a: &AudioBlock) -> Vec<f32> {
    let clean = |x: f32| if x.is_finite() { x } else { 0.0 };
    match a.channels {
        1 => a
            .samples
            .iter()
            .flat_map(|&x| [clean(x), clean(x)])
            .collect(),
        2 => a.samples.iter().map(|&x| clean(x)).collect(),
        n => {
            let n = usize::from(n.max(1));
            a.samples
                .chunks_exact(n)
                .flat_map(|f| [clean(f[0]), clean(f[1])])
                .collect()
        }
    }
}

/// The UI side: start, stop and statistics. Make one, attach its tap to each
/// new engine with [`AudioRecorder::tap`].
pub struct AudioRecorder {
    tx: Sender<Block>,
    rx: Receiver<Block>,
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Default for AudioRecorder {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioRecorder {
    pub fn new() -> AudioRecorder {
        let (tx, rx) = bounded(QUEUE_BLOCKS);
        AudioRecorder {
            tx,
            rx,
            shared: Arc::default(),
            stop: Arc::default(),
            thread: None,
        }
    }

    /// A tap for the engine (one per engine; all feed this recorder).
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(AudioRecTap {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
        })
    }

    /// Starts a recording to `path` (".wav"; with split, "_2", "_3"... are
    /// added for the next files). The folder is made when missing.
    pub fn start(&mut self, path: &Path, o: AudioRecOptions) -> Result<(), String> {
        self.stop();
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)
                .map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        }
        while self.rx.try_recv().is_ok() {}
        self.shared.dropped.store(0, Ordering::Relaxed);
        *self.shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = AudioRecStats {
            active: true,
            path: path.to_path_buf(),
            gate_open: !o.gated,
            ..Default::default()
        };
        self.stop.store(false, Ordering::Relaxed);
        self.shared.active.store(true, Ordering::Release);
        let rx = self.rx.clone();
        let shared = self.shared.clone();
        let stop = self.stop.clone();
        let mut w = RecWriter::new(path.to_path_buf(), o);
        let th = std::thread::Builder::new()
            .name("onair-rec".into())
            .spawn(move || {
                loop {
                    let stopping = stop.load(Ordering::Relaxed);
                    match rx.recv_timeout(Duration::from_millis(20)) {
                        Ok(b) => w.push(b.rate, &b.st),
                        Err(_) if stopping => break,
                        Err(_) => {}
                    }
                    w.publish(&shared);
                    if w.failed() {
                        break;
                    }
                }
                while let Ok(b) = rx.try_recv() {
                    w.push(b.rate, &b.st);
                }
                w.close();
                shared.active.store(false, Ordering::Release);
                w.publish(&shared);
            })
            .map_err(|e| format!("cannot start the recorder thread: {e}"))?;
        self.thread = Some(th);
        Ok(())
    }

    /// Ends the recording (waits for the writer to close the file).
    pub fn stop(&mut self) {
        self.shared.active.store(false, Ordering::Release);
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    pub fn active(&self) -> bool {
        self.shared.active.load(Ordering::Relaxed)
    }

    pub fn stats(&self) -> AudioRecStats {
        let mut s = self
            .shared
            .stats
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        s.active = self.active();
        s.dropped = self.shared.dropped.load(Ordering::Relaxed);
        s
    }
}

impl Drop for AudioRecorder {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The writer: gate, files, encoder. Runs on the recorder thread; the tests
/// drive it directly.
pub struct RecWriter {
    o: AudioRecOptions,
    base: PathBuf,
    rate: u32,
    file_n: u32,
    file: Option<WavWriter>,
    path: PathBuf,
    stereo_latched: bool,
    pend: Vec<f32>,
    acc: Vec<f32>,
    pre: VecDeque<Vec<f32>>,
    gate_open: bool,
    closed_for: f64,
    frames: u64,
    closed_bytes: u64,
    files: u32,
    channels: u16,
    error: String,
    cleanup: Option<CleanupChain>,
    scratch: Vec<f32>,
}

impl RecWriter {
    pub fn new(base: PathBuf, o: AudioRecOptions) -> RecWriter {
        RecWriter {
            gate_open: !o.gated,
            path: base.clone(),
            o,
            base,
            rate: 0,
            file_n: 0,
            file: None,
            stereo_latched: false,
            pend: Vec::new(),
            acc: Vec::new(),
            pre: VecDeque::new(),
            closed_for: 0.0,
            frames: 0,
            closed_bytes: 0,
            files: 0,
            channels: 0,
            error: String::new(),
            cleanup: None,
            scratch: Vec::new(),
        }
    }

    pub fn failed(&self) -> bool {
        !self.error.is_empty()
    }

    /// Interleaved stereo at `rate`.
    pub fn push(&mut self, rate: u32, st: &[f32]) {
        if self.failed() || rate == 0 {
            return;
        }
        if rate != self.rate {
            // another mode: the file ends here
            if self.rate != 0 {
                self.close();
                self.pre.clear();
                self.gate_open = !self.o.gated;
                self.closed_for = 0.0;
            }
            self.rate = rate;
            self.acc.clear();
            self.cleanup = self.o.cleanup.as_ref().map(|s| {
                let mut c = CleanupChain::new(rate);
                c.set(s.clone().with_master(true));
                c
            });
        }
        let data: &[f32] = if let Some(c) = &mut self.cleanup {
            self.scratch.clear();
            self.scratch.extend_from_slice(st);
            c.process(&mut self.scratch);
            let s = c.settings();
            if s.skip_silence && s.gate && !c.stats().gate_open {
                return; // the gate holds the sound off: nothing is saved
            }
            &self.scratch
        } else {
            st
        };
        self.acc.extend_from_slice(data);
        let bs = 2 * (self.rate as usize / 50).max(1);
        while self.acc.len() >= bs {
            let blk: Vec<f32> = self.acc.drain(..bs).collect();
            self.block(blk);
        }
    }

    fn block(&mut self, blk: Vec<f32>) {
        let dur = (blk.len() / 2) as f64 / f64::from(self.rate);
        if !self.o.gated {
            self.emit(&blk);
            return;
        }
        let pow = blk
            .iter()
            .map(|&x| f64::from(x) * f64::from(x))
            .sum::<f64>()
            / blk.len() as f64;
        let db = 10.0 * (pow + 1e-12).log10();
        if db >= self.o.gate_db {
            if !self.gate_open {
                self.gate_open = true;
                for b in std::mem::take(&mut self.pre) {
                    self.emit(&b);
                }
            }
            self.closed_for = 0.0;
            self.emit(&blk);
            return;
        }
        self.closed_for += dur;
        if self.gate_open {
            self.emit(&blk); // the hang
            if self.closed_for > self.o.hang_sec {
                self.gate_open = false;
            }
            return;
        }
        self.pre.push_back(blk);
        while self.pre.len() as f64 * dur > self.o.pre_roll_sec {
            self.pre.pop_front();
        }
        if self.o.split
            && self.closed_for > self.o.split_after_sec
            && (self.file.is_some() || !self.pend.is_empty())
        {
            self.close();
        }
    }

    fn emit(&mut self, blk: &[f32]) {
        if self.failed() {
            return;
        }
        self.pend.extend_from_slice(blk);
        // the first quarter second decides mono or stereo
        if self.file.is_none() && self.pend.len() / 2 >= self.rate as usize / 4 {
            self.open();
        }
        if self.file.is_some() {
            self.flush_pend();
        }
    }

    fn open(&mut self) {
        let stereo = self.stereo_latched
            || self
                .pend
                .chunks_exact(2)
                .any(|f| (f[0] - f[1]).abs() > 1e-3);
        let ch = if stereo { 2 } else { 1 };
        self.file_n += 1;
        let p = nth_path(&self.base, self.file_n);
        match WavWriter::create(&p, self.rate, ch) {
            Ok(w) => {
                self.file = Some(w);
                self.stereo_latched |= stereo;
                self.channels = ch;
                self.files += 1;
                self.path = p;
            }
            Err(e) => self.error = format!("cannot write {}: {e}", p.display()),
        }
    }

    fn flush_pend(&mut self) {
        let Some(f) = &mut self.file else { return };
        let data: Vec<f32> = if f.channels() == 2 {
            std::mem::take(&mut self.pend)
        } else {
            let v = self
                .pend
                .chunks_exact(2)
                .map(|s| 0.5 * (s[0] + s[1]))
                .collect();
            self.pend.clear();
            v
        };
        let n = data.len() as u64 / u64::from(f.channels());
        if let Err(e) = f.write_f32(&data) {
            self.error = format!("the disk is full or cannot be written: {e}");
            self.file = None;
            return;
        }
        self.frames += n;
        // WAV ends at 4 GB: go on in a new file
        if f.bytes() > WAV_MAX_DATA {
            self.close();
        }
    }

    /// Ends the current file (a short pending start is written too).
    pub fn close(&mut self) {
        if self.file.is_none() && !self.pend.is_empty() && !self.failed() {
            self.open();
        }
        self.flush_pend();
        if let Some(f) = self.file.take() {
            self.closed_bytes += f.bytes();
            if let Err(e) = f.finish() {
                self.error = format!("cannot finish the file: {e}");
            }
        }
        self.pend.clear();
    }

    pub fn stats(&self) -> AudioRecStats {
        AudioRecStats {
            active: true,
            path: self.path.clone(),
            files: self.files,
            seconds: if self.rate > 0 {
                self.frames as f64 / f64::from(self.rate)
            } else {
                0.0
            },
            bytes: self.closed_bytes + self.file.as_ref().map_or(0, |f| f.bytes()),
            rate: self.rate,
            channels: self.channels,
            gate_open: self.gate_open,
            dropped: 0,
            error: self.error.clone(),
        }
    }

    fn publish(&self, shared: &Shared) {
        let mut s = self.stats();
        s.active = shared.active.load(Ordering::Relaxed);
        *shared.stats.lock().unwrap_or_else(|e| e.into_inner()) = s;
    }
}

mod options;
#[cfg(test)]
mod tests;
