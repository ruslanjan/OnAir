// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator itself: a thread that draws the picture (test generator or still picture, with the overlay),
//! encodes it, makes the sound, multiplexes both into a transport stream and writes it to a file or sends it as UDP
//! or RTP. A stream to the network and the preview run in real time; a file is written as fast as the computer can.

mod run;
#[cfg(test)]
mod tests;

use crate::output::Output;
use crate::overlay::Layout;
use crate::params::Settings;
use crate::picture::{Fit, Pattern};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// The moving test picture.
    Generator,
    /// A picture file, or a folder of pictures shown one after the other.
    Picture,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioSource {
    Silence,
    /// A tone at -20 dBFS.
    Tone,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub source: Source,
    /// `Picture`: a file, or a folder (a slideshow in name order).
    pub path: String,
    /// Start again at the end of the folder; off: the stream ends with the last picture.
    pub repeat: bool,
    /// A folder of pictures: how long each is shown.
    pub slide_seconds: f64,
    pub pattern: Pattern,
    pub audio: AudioSource,
    pub tone_hz: f64,
    pub output: Output,
    pub ts_path: String,
    /// UDP / RTP: where to send (unicast or multicast).
    pub host: String,
    pub port: u16,
    pub ttl: u32,
    /// `File`: the length; a stream runs until it is stopped.
    pub seconds: f64,
    pub fit: Fit,
    /// The picture and the overlay in real time for the preview; nothing is encoded, written or sent.
    pub preview_only: bool,
    pub enc: Settings,
    pub overlay: Layout,
    /// A TrueType font for the overlay text.
    pub font: Option<Arc<Vec<u8>>>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            source: Source::Generator,
            path: String::new(),
            repeat: true,
            slide_seconds: 10.0,
            pattern: Pattern::TestCard,
            audio: AudioSource::Tone,
            tone_hz: 1000.0,
            output: Output::Udp,
            ts_path: String::new(),
            host: "127.0.0.1".into(),
            port: 5000,
            ttl: 8,
            seconds: 60.0,
            fit: Fit::Letterbox,
            preview_only: false,
            enc: Settings::default(),
            overlay: Layout::default(),
            font: None,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GenStats {
    pub running: bool,
    /// The file is complete, or the stream was stopped.
    pub finished: bool,
    /// Encoded time.
    pub seconds: f64,
    /// `File`: 0..1.
    pub progress: f64,
    pub frames: u64,
    pub bytes: u64,
    /// Measured rate of the transport stream.
    pub kbps: f64,
    /// Live: pictures the computer was too slow for.
    pub late_frames: u32,
    /// Pictures shown again because the bitrate had no room for a new one.
    pub repeated_frames: u32,
    /// The quantiser step of the last picture (1 finest .. 32).
    pub level: u8,
    pub error: String,
}

/// The newest picture for the preview.
#[derive(Clone, Debug, Default)]
pub struct Preview {
    pub serial: u64,
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
}

pub(crate) struct Shared {
    pub stop: AtomicBool,
    pub running: AtomicBool,
    pub stats: Mutex<GenStats>,
    /// The overlay and its change counter.
    pub overlay: Mutex<(Layout, u64)>,
    pub preview: Mutex<Preview>,
}

/// A poisoned lock only means that a thread stopped with a panic; the data is still usable.
pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

pub struct VideoGenerator {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Default for VideoGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl VideoGenerator {
    pub fn new() -> Self {
        VideoGenerator {
            shared: Arc::new(Shared {
                stop: AtomicBool::new(false),
                running: AtomicBool::new(false),
                stats: Mutex::new(GenStats::default()),
                overlay: Mutex::new((Layout::default(), 0)),
                preview: Mutex::new(Preview::default()),
            }),
            thread: None,
        }
    }

    /// Starts a run. An error when a run is going or the configuration cannot work.
    pub fn start(&mut self, c: GenConfig) -> Result<(), String> {
        if self.running() {
            return Err("The generator is running.".into());
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        let job = run::Job::prepare(&c)?;
        self.shared.stop.store(false, Ordering::SeqCst);
        self.shared.running.store(true, Ordering::SeqCst);
        *lock(&self.shared.stats) = GenStats {
            running: true,
            ..Default::default()
        };
        {
            let mut o = lock(&self.shared.overlay);
            *o = (c.overlay.clone(), o.1 + 1);
        }
        let shared = self.shared.clone();
        let spawned = std::thread::Builder::new()
            .name("rusty-air-sdr-videogen".into())
            .spawn(move || {
                job.run(&shared);
                shared.running.store(false, Ordering::SeqCst);
                let mut s = lock(&shared.stats);
                s.running = false;
                s.finished = true;
            });
        match spawned {
            Ok(t) => {
                self.thread = Some(t);
                Ok(())
            }
            Err(e) => {
                self.shared.running.store(false, Ordering::SeqCst);
                lock(&self.shared.stats).running = false;
                Err(format!("Cannot start the generator thread: {e}"))
            }
        }
    }

    /// Stops and waits for the thread (the file is closed properly).
    pub fn stop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    pub fn running(&self) -> bool {
        self.shared.running.load(Ordering::SeqCst)
    }

    /// True when the run has ended within the time.
    pub fn wait(&self, timeout: Duration) -> bool {
        let end = Instant::now() + timeout;
        while self.running() {
            if Instant::now() >= end {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        true
    }

    pub fn stats(&self) -> GenStats {
        lock(&self.shared.stats).clone()
    }

    /// A new overlay; it is used from the next picture on.
    pub fn set_overlay(&self, l: &Layout) {
        let mut o = lock(&self.shared.overlay);
        if o.0 != *l {
            *o = (l.clone(), o.1 + 1);
        }
    }

    /// The latest picture with its overlay at a reduced size, when there is one newer than `serial`.
    pub fn preview(&self, serial: u64) -> Option<Preview> {
        let p = lock(&self.shared.preview);
        (p.serial > serial).then(|| p.clone())
    }
}

impl Drop for VideoGenerator {
    fn drop(&mut self) {
        self.stop();
    }
}
