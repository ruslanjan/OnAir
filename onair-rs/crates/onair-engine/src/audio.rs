// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio output. The cpal stream lives on its own thread `onair-audio` (a cpal
//! stream is not `Send` on every platform). The engine pushes stereo frames at
//! the device rate into a bounded ring; the device callback takes them, plays
//! silence when the ring is empty, and applies volume and mute.
//! Every failure is returned as text: the engine shows it and goes on.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// Volume and mute, shared with the device callback.
pub struct AudioCtl {
    volume: AtomicU32,
    muted: AtomicBool,
}

impl AudioCtl {
    pub fn new() -> Arc<AudioCtl> {
        Arc::new(AudioCtl {
            volume: AtomicU32::new(1.0f32.to_bits()),
            muted: AtomicBool::new(false),
        })
    }
    pub fn set_volume(&self, v: f32) {
        let v = if v.is_finite() {
            v.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.volume.store(v.to_bits(), Ordering::Relaxed);
    }
    pub fn set_muted(&self, m: bool) {
        self.muted.store(m, Ordering::Relaxed);
    }
    /// The gain to apply now.
    #[cfg_attr(not(feature = "audio"), allow(dead_code))]
    pub fn gain(&self) -> f32 {
        if self.muted.load(Ordering::Relaxed) {
            0.0
        } else {
            f32::from_bits(self.volume.load(Ordering::Relaxed))
        }
    }
}

#[cfg(feature = "audio")]
pub use imp::AudioOut;

#[cfg(feature = "audio")]
mod imp {
    use super::AudioCtl;
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    use cpal::{FromSample, SampleFormat, SizedSample};
    use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
    use std::sync::Arc;
    use std::thread::JoinHandle;
    use std::time::Duration;

    /// Ring length in seconds of audio.
    const RING_SECONDS: f64 = 0.5;

    pub struct AudioOut {
        tx: Sender<[f32; 2]>,
        rate: u32,
        stop: Option<Sender<()>>,
        thread: Option<JoinHandle<()>>,
    }

    impl AudioOut {
        pub fn open(ctl: Arc<AudioCtl>) -> Result<AudioOut, String> {
            let (ready_tx, ready_rx) = bounded::<Result<(u32, Sender<[f32; 2]>), String>>(1);
            let (stop_tx, stop_rx) = bounded::<()>(1);
            let thread = std::thread::Builder::new()
                .name("onair-audio".into())
                .spawn(move || match build(ctl) {
                    Ok((stream, rate, tx)) => {
                        let _ = ready_tx.send(Ok((rate, tx)));
                        let _ = stop_rx.recv(); // until the engine drops the AudioOut
                        drop(stream);
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                    }
                })
                .map_err(|e| format!("cannot start the audio thread: {e}"))?;
            match ready_rx.recv_timeout(Duration::from_secs(5)) {
                Ok(Ok((rate, tx))) => Ok(AudioOut {
                    tx,
                    rate,
                    stop: Some(stop_tx),
                    thread: Some(thread),
                }),
                Ok(Err(e)) => {
                    let _ = thread.join();
                    Err(e)
                }
                Err(_) => {
                    drop(stop_tx);
                    Err("the audio device did not open".into())
                }
            }
        }

        pub fn rate(&self) -> u32 {
            self.rate
        }

        /// Frames the ring can take now.
        pub fn free(&self) -> usize {
            self.tx
                .capacity()
                .unwrap_or(usize::MAX)
                .saturating_sub(self.tx.len())
        }

        /// Frames the ring holds when it is full.
        pub fn capacity(&self) -> usize {
            self.tx.capacity().unwrap_or(usize::MAX)
        }

        /// Queue frames; returns false when some were dropped (ring full).
        pub fn push(&self, frames: &[[f32; 2]]) -> bool {
            for f in frames {
                if let Err(TrySendError::Full(_)) = self.tx.try_send(*f) {
                    return false;
                }
            }
            true
        }
    }

    impl Drop for AudioOut {
        fn drop(&mut self) {
            self.stop.take();
            if let Some(t) = self.thread.take() {
                let _ = t.join();
            }
        }
    }

    type Built = (cpal::Stream, u32, Sender<[f32; 2]>);

    fn build(ctl: Arc<AudioCtl>) -> Result<Built, String> {
        let host = cpal::default_host();
        let dev = host
            .default_output_device()
            .ok_or("no audio output device")?;
        let sup = dev
            .default_output_config()
            .map_err(|e| format!("audio device: {e}"))?;
        let config = sup.config();
        let rate = config.sample_rate;
        let channels = config.channels.max(1) as usize;
        let (tx, rx) = bounded::<[f32; 2]>(((rate as f64 * RING_SECONDS) as usize).max(1024));
        let stream = match sup.sample_format() {
            SampleFormat::F32 => stream::<f32>(&dev, config, channels, rx, ctl),
            SampleFormat::I16 => stream::<i16>(&dev, config, channels, rx, ctl),
            SampleFormat::U16 => stream::<u16>(&dev, config, channels, rx, ctl),
            SampleFormat::I32 => stream::<i32>(&dev, config, channels, rx, ctl),
            f => return Err(format!("audio sample format {f:?} is not supported")),
        }?;
        stream.play().map_err(|e| format!("audio play: {e}"))?;
        Ok((stream, rate, tx))
    }

    fn stream<T: SizedSample + FromSample<f32>>(
        dev: &cpal::Device,
        config: cpal::StreamConfig,
        channels: usize,
        rx: Receiver<[f32; 2]>,
        ctl: Arc<AudioCtl>,
    ) -> Result<cpal::Stream, String> {
        dev.build_output_stream::<T, _, _>(
            config,
            move |data: &mut [T], _| {
                let g = ctl.gain();
                for frame in data.chunks_mut(channels) {
                    let [l, r] = rx.try_recv().unwrap_or([0.0; 2]); // underflow: silence
                    let (l, r) = (l * g, r * g);
                    for (i, s) in frame.iter_mut().enumerate() {
                        let v = match (channels, i) {
                            (1, _) => 0.5 * (l + r),
                            (_, 0) => l,
                            (_, 1) => r,
                            _ => 0.0,
                        };
                        *s = T::from_sample(v);
                    }
                }
            },
            |e| log::warn!("audio stream: {e}"),
            None,
        )
        .map_err(|e| format!("audio stream: {e}"))
    }
}

/// Stand-in when the crate is built without the `audio` feature.
#[cfg(not(feature = "audio"))]
pub struct AudioOut;

#[cfg(not(feature = "audio"))]
impl AudioOut {
    pub fn open(_ctl: Arc<AudioCtl>) -> Result<AudioOut, String> {
        Err("this build has no audio output".into())
    }
    pub fn rate(&self) -> u32 {
        48_000
    }
    pub fn free(&self) -> usize {
        usize::MAX
    }
    pub fn capacity(&self) -> usize {
        usize::MAX
    }
    pub fn push(&self, _frames: &[[f32; 2]]) -> bool {
        true
    }
}

/// Wait until `free()` gives at least `need` (the device plays what is
/// queued), at most `limit`. True when there is room. A file plays at the
/// pace of the sound card this way and loses no sound: a burst after a
/// stall (the engine catches up) waits for the ring in place of dropping.
pub(crate) fn wait_for_room(
    free: impl Fn() -> usize,
    need: usize,
    limit: std::time::Duration,
) -> bool {
    let t0 = std::time::Instant::now();
    loop {
        if free() >= need {
            return true;
        }
        if t0.elapsed() >= limit {
            return false;
        }
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
}

/// Paces a file on the sound card's ring. After one wait that timed out (a
/// stalled device), it does not wait again until `free()` shows room: the
/// blocks then drop at once, as for a radio, in place of each waiting.
#[derive(Default)]
pub(crate) struct AudioPacer {
    stalled: bool,
}

impl AudioPacer {
    /// Wait for room for `need` frames (at most `capacity`). True when there is room.
    pub(crate) fn wait(
        &mut self,
        free: impl Fn() -> usize,
        capacity: usize,
        need: usize,
        limit: std::time::Duration,
    ) -> bool {
        let need = need.min(capacity);
        if self.stalled {
            self.stalled = free() < need;
            return !self.stalled;
        }
        let ok = wait_for_room(free, need, limit);
        self.stalled = !ok;
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::{AudioPacer, wait_for_room};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::{Duration, Instant};

    #[test]
    fn waits_while_the_ring_drains() {
        // the device takes 100 frames every call
        let taken = AtomicUsize::new(0);
        let free = || taken.fetch_add(100, Ordering::Relaxed);
        assert!(wait_for_room(free, 1000, Duration::from_secs(5)));
        assert!(taken.load(Ordering::Relaxed) > 1000);
    }

    #[test]
    fn gives_up_when_the_device_stalls() {
        let t0 = Instant::now();
        assert!(!wait_for_room(|| 10, 1000, Duration::from_millis(30)));
        assert!(t0.elapsed() < Duration::from_secs(1));
        assert!(wait_for_room(|| 1000, 1000, Duration::ZERO));
    }

    #[test]
    fn a_stalled_device_is_waited_for_once() {
        let mut p = AudioPacer::default();
        let t0 = Instant::now();
        assert!(!p.wait(|| 10, 4800, 1000, Duration::from_millis(50)));
        assert!(t0.elapsed() >= Duration::from_millis(50));
        // the next blocks do not wait while the ring stays full
        let t1 = Instant::now();
        for _ in 0..100 {
            assert!(!p.wait(|| 10, 4800, 1000, Duration::from_millis(50)));
        }
        assert!(t1.elapsed() < Duration::from_millis(50));
        // room again: pacing comes back
        assert!(p.wait(|| 1000, 4800, 1000, Duration::from_millis(50)));
        assert!(!p.stalled);
    }

    #[test]
    fn need_is_clamped_to_the_ring() {
        let mut p = AudioPacer::default();
        // a block larger than the ring waits only for an empty ring
        assert!(p.wait(|| 4800, 4800, 10_000, Duration::from_millis(50)));
    }
}
