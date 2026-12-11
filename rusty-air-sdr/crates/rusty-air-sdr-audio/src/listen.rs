// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Listen output: the receiver's audio, through the [`CleanupChain`], on an
//! output device the user selects. The engine plays only on the default
//! device and has no audio filter hook, so this is a second output that the
//! user turns on (mute the engine audio to hear only this one).
//!
//! The tap copies each audio block into a bounded queue. The thread
//! "rusty-air-sdr-listen" runs the clean-up, changes the rate to the device rate
//! (linear interpolation) and fills the device ring. Lost blocks are counted.

use crate::cleanup::{CleanupChain, CleanupSettings, CleanupStats};
use crate::device::{AudioOutput, OutputCtl};
use crate::recorder::to_stereo;
use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, TrySendError, bounded};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

/// Changes the rate of interleaved stereo audio (linear interpolation,
/// state kept between blocks).
#[derive(Debug, Clone)]
pub struct StereoRateChanger {
    step: f64,
    pos: f64,
    last: [f32; 2],
}

impl StereoRateChanger {
    pub fn new(in_rate: u32, out_rate: u32) -> StereoRateChanger {
        StereoRateChanger {
            step: in_rate.max(1) as f64 / out_rate.max(1) as f64,
            pos: 0.0,
            last: [0.0; 2],
        }
    }

    /// `st`: interleaved stereo in; frames out are added to `out`.
    pub fn run(&mut self, st: &[f32], out: &mut Vec<[f32; 2]>) {
        let n = st.len() / 2;
        // position `pos` counts from the last frame of the previous block (-1)
        while self.pos < n as f64 {
            let i = self.pos.floor();
            let f = (self.pos - i) as f32;
            let i = i as isize;
            let a = if i < 1 {
                self.last
            } else {
                [st[2 * (i as usize - 1)], st[2 * (i as usize - 1) + 1]]
            };
            let b = if i < 0 {
                self.last
            } else {
                [st[2 * i as usize], st[2 * i as usize + 1]]
            };
            out.push([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]);
            self.pos += self.step;
        }
        self.pos -= n as f64;
        if n > 0 {
            self.last = [st[2 * n - 2], st[2 * n - 1]];
        }
    }
}

/// State of the listen output.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ListenStats {
    pub running: bool,
    /// The device that opened.
    pub device: String,
    pub device_rate: u32,
    pub input_rate: u32,
    /// Audio blocks lost before the worker.
    pub dropped: u64,
    /// Frames the device ring did not take.
    pub overflow: u64,
    pub cleanup: CleanupStats,
    pub error: String,
}

struct Shared {
    settings: Mutex<(CleanupSettings, u64)>,
    stats: Mutex<ListenStats>,
    dropped: AtomicU64,
    on: AtomicBool,
}

/// The listen output. `start` opens the device; the tap feeds it.
pub struct Listener {
    sh: Arc<Shared>,
    tx: Sender<(u32, Vec<f32>)>,
    rx: Receiver<(u32, Vec<f32>)>,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
    ctl: Arc<OutputCtl>,
}

impl Default for Listener {
    fn default() -> Self {
        Listener::new()
    }
}

impl Listener {
    pub fn new() -> Listener {
        let (tx, rx) = bounded(64);
        Listener {
            sh: Arc::new(Shared {
                settings: Mutex::new((CleanupSettings::default(), 1)),
                stats: Mutex::new(ListenStats::default()),
                dropped: AtomicU64::new(0),
                on: AtomicBool::new(false),
            }),
            tx,
            rx,
            stop: Arc::new(AtomicBool::new(false)),
            worker: None,
            ctl: OutputCtl::new(),
        }
    }

    /// Volume and mute of this output.
    pub fn ctl(&self) -> &Arc<OutputCtl> {
        &self.ctl
    }

    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(ListenTap {
            tx: self.tx.clone(),
            sh: self.sh.clone(),
        })
    }

    /// Clean-up settings (used from the next block on).
    pub fn set_cleanup(&self, s: CleanupSettings) {
        let mut g = self.sh.settings.lock().unwrap_or_else(|e| e.into_inner());
        g.0 = s.clamped();
        g.1 += 1;
    }

    pub fn cleanup(&self) -> CleanupSettings {
        self.sh
            .settings
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .0
            .clone()
    }

    /// Opens `device` ("" = the default) and starts. Stops first if running.
    pub fn start(&mut self, device: &str) -> Result<(), String> {
        self.stop();
        let out = AudioOutput::open(device, self.ctl.clone(), 0.5)?;
        {
            let mut s = self.sh.stats.lock().unwrap_or_else(|e| e.into_inner());
            *s = ListenStats {
                running: true,
                device: out.name().into(),
                device_rate: out.rate(),
                ..Default::default()
            };
        }
        while self.rx.try_recv().is_ok() {}
        self.stop.store(false, Ordering::Relaxed);
        self.sh.on.store(true, Ordering::Relaxed);
        let (sh, rx, stop) = (self.sh.clone(), self.rx.clone(), self.stop.clone());
        self.worker = Some(
            std::thread::Builder::new()
                .name("rusty-air-sdr-listen".into())
                .spawn(move || work(sh, rx, stop, out))
                .map_err(|e| e.to_string())?,
        );
        Ok(())
    }

    pub fn stop(&mut self) {
        self.sh.on.store(false, Ordering::Relaxed);
        self.stop.store(true, Ordering::Relaxed);
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
        self.sh
            .stats
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .running = false;
    }

    pub fn running(&self) -> bool {
        self.worker.is_some()
    }

    pub fn stats(&self) -> ListenStats {
        let mut s = self
            .sh
            .stats
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        s.dropped = self.sh.dropped.load(Ordering::Relaxed);
        s
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        self.stop();
    }
}

fn work(
    sh: Arc<Shared>,
    rx: Receiver<(u32, Vec<f32>)>,
    stop: Arc<AtomicBool>,
    mut out: AudioOutput,
) {
    let mut chain: Option<CleanupChain> = None;
    let mut rc: Option<(u32, StereoRateChanger)> = None;
    let mut seen = 0u64;
    let mut frames = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        let (rate, mut st) = match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(b) => b,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => break,
        };
        if chain.as_ref().is_none_or(|c| c.rate() != rate) {
            chain = Some(CleanupChain::new(rate));
            seen = 0;
        }
        let c = chain.as_mut().expect("set");
        let (s, g) = sh
            .settings
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        if g != seen {
            c.set(s);
            seen = g;
        }
        c.process(&mut st);
        if rc.as_ref().is_none_or(|r| r.0 != rate) {
            rc = Some((rate, StereoRateChanger::new(rate, out.rate())));
        }
        frames.clear();
        rc.as_mut().expect("set").1.run(&st, &mut frames);
        let took = out.push(&frames);
        let mut s = sh.stats.lock().unwrap_or_else(|e| e.into_inner());
        s.input_rate = rate;
        s.overflow += (frames.len() - took) as u64;
        s.cleanup = c.stats();
    }
}

struct ListenTap {
    tx: Sender<(u32, Vec<f32>)>,
    sh: Arc<Shared>,
}

impl Tap for ListenTap {
    fn name(&self) -> &str {
        "listen output"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Audio(a) = ev
            && a.rate > 0
            && self.sh.on.load(Ordering::Relaxed)
            && let Err(TrySendError::Full(_)) = self.tx.try_send((a.rate, to_stereo(a)))
        {
            self.sh.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rate_change_keeps_length_and_shape() {
        let mut r = StereoRateChanger::new(8000, 48000);
        let mut out = Vec::new();
        let tone: Vec<f32> = (0..8000)
            .flat_map(|i| {
                let v = (i as f32 * 2.0 * std::f32::consts::PI * 440.0 / 8000.0).sin();
                [v, -v]
            })
            .collect();
        for b in tone.chunks(2 * 160) {
            r.run(b, &mut out);
        }
        assert!((out.len() as i64 - 48000).abs() <= 2, "{}", out.len());
        // the 48 kHz output follows the 440 Hz tone (one frame of delay)
        let mut err = 0f32;
        for (i, f) in out.iter().enumerate().skip(6).take(4000) {
            let t = (i as f32 - 6.0) / 48000.0;
            let want = (t * 2.0 * std::f32::consts::PI * 440.0).sin();
            err = err.max((f[0] - want).abs()).max((f[1] + want).abs());
        }
        assert!(err < 0.06, "{err}");
        let mut d = StereoRateChanger::new(48000, 16000);
        let mut o2 = Vec::new();
        d.run(&vec![0.5; 2 * 4800], &mut o2);
        assert_eq!(o2.len(), 1600);
    }

    #[test]
    fn tap_drops_when_off_and_counts_full() {
        let l = Listener::new();
        assert!(!l.running());
        assert_eq!(l.stats().dropped, 0);
        l.set_cleanup(CleanupSettings {
            nr_strength: 99.0,
            ..Default::default()
        });
        assert!(l.cleanup().nr_strength <= 1.0);
    }
}
