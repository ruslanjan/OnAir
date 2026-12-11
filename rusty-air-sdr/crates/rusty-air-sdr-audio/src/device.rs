// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio output devices: the list of devices by name, and an output on a
//! device chosen by name ("" is the system default; a name that is not found
//! falls back to the default). The cpal stream lives on its own thread (a
//! cpal stream is not `Send` on every platform). The caller pushes stereo
//! frames at the device rate into a bounded ring; the device callback plays
//! silence when the ring is empty and applies the volume.
//!
//! Without the `device` feature, the list is empty and `open` fails.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

/// Volume, mute and counters, shared with the device callback.
#[derive(Debug)]
pub struct OutputCtl {
    volume: AtomicU32,
    muted: AtomicBool,
    /// Frames the device played from the ring.
    pub played: AtomicU64,
    /// Frames of silence played because the ring was empty.
    pub underruns: AtomicU64,
}

impl Default for OutputCtl {
    fn default() -> Self {
        OutputCtl {
            volume: AtomicU32::new(1.0f32.to_bits()),
            muted: AtomicBool::new(false),
            played: AtomicU64::new(0),
            underruns: AtomicU64::new(0),
        }
    }
}

impl OutputCtl {
    pub fn new() -> Arc<OutputCtl> {
        Arc::new(OutputCtl::default())
    }
    /// 0..1; NaN is 0.
    pub fn set_volume(&self, v: f32) {
        let v = if v.is_finite() {
            v.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.volume.store(v.to_bits(), Ordering::Relaxed);
    }
    pub fn volume(&self) -> f32 {
        f32::from_bits(self.volume.load(Ordering::Relaxed))
    }
    pub fn set_muted(&self, m: bool) {
        self.muted.store(m, Ordering::Relaxed);
    }
    pub fn muted(&self) -> bool {
        self.muted.load(Ordering::Relaxed)
    }
    /// The gain to apply now.
    pub fn gain(&self) -> f32 {
        if self.muted() { 0.0 } else { self.volume() }
    }
}

/// One output device.
#[derive(Debug, Clone, PartialEq)]
pub struct OutputDevice {
    pub name: String,
    pub default: bool,
    /// The device's default rate and channel count (0 when not known).
    pub rate: u32,
    pub channels: u16,
}

/// Mixes a stereo frame to `channels` outputs (mono: the mean; more than 2:
/// left and right on the first two, silence on the others).
pub fn spread(frame: [f32; 2], channels: usize, out: &mut [f32]) {
    for (i, s) in out.iter_mut().take(channels).enumerate() {
        *s = match (channels, i) {
            (1, _) => 0.5 * (frame[0] + frame[1]),
            (_, 0) => frame[0],
            (_, 1) => frame[1],
            _ => 0.0,
        };
    }
}

#[cfg(feature = "device")]
pub use imp::{AudioOutput, output_devices};

#[cfg(feature = "device")]
mod imp {
    use super::{OutputCtl, OutputDevice, spread};
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    use cpal::{FromSample, SampleFormat, SizedSample};
    use crossbeam_channel::{Receiver, Sender, TrySendError, bounded};
    use std::sync::Arc;
    use std::sync::atomic::Ordering;
    use std::thread::JoinHandle;
    use std::time::Duration;

    fn device_name(d: &cpal::Device) -> String {
        d.description()
            .map(|d| d.name().to_owned())
            .unwrap_or_else(|_| "?".into())
    }

    /// The output devices of the default host. Never fails: an error gives an
    /// empty list.
    pub fn output_devices() -> Vec<OutputDevice> {
        let host = cpal::default_host();
        let def = host.default_output_device().map(|d| device_name(&d));
        let Ok(devs) = host.output_devices() else {
            return Vec::new();
        };
        devs.map(|d| {
            let name = device_name(&d);
            let (rate, channels) = d
                .default_output_config()
                .map(|c| (c.sample_rate(), c.channels()))
                .unwrap_or((0, 0));
            OutputDevice {
                default: def.as_deref() == Some(name.as_str()),
                name,
                rate,
                channels,
            }
        })
        .collect()
    }

    /// An open output device.
    pub struct AudioOutput {
        tx: Sender<[f32; 2]>,
        rate: u32,
        name: String,
        ctl: Arc<OutputCtl>,
        stop: Option<Sender<()>>,
        thread: Option<JoinHandle<()>>,
    }

    type Ready = Result<(u32, String, Sender<[f32; 2]>), String>;

    impl AudioOutput {
        /// Opens the device `name` ("" = the default) with a ring of
        /// `ring_seconds` of audio. Waits at most 5 s for the device.
        pub fn open(name: &str, ctl: Arc<OutputCtl>, ring_seconds: f64) -> Result<Self, String> {
            let (ready_tx, ready_rx) = bounded::<Ready>(1);
            let (stop_tx, stop_rx) = bounded::<()>(1);
            let want = name.to_owned();
            let ctl2 = ctl.clone();
            let thread = std::thread::Builder::new()
                .name("rusty-air-sdr-audio-out".into())
                .spawn(move || match build(&want, ctl2, ring_seconds) {
                    Ok((stream, rate, name, tx)) => {
                        let _ = ready_tx.send(Ok((rate, name, tx)));
                        let _ = stop_rx.recv();
                        drop(stream);
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                    }
                })
                .map_err(|e| format!("cannot start the audio thread: {e}"))?;
            match ready_rx.recv_timeout(Duration::from_secs(5)) {
                Ok(Ok((rate, name, tx))) => Ok(AudioOutput {
                    tx,
                    rate,
                    name,
                    ctl,
                    stop: Some(stop_tx),
                    thread: Some(thread),
                }),
                Ok(Err(e)) => {
                    let _ = thread.join();
                    Err(e)
                }
                Err(_) => Err("the audio device did not open".into()),
            }
        }

        /// The device rate: push frames at this rate.
        pub fn rate(&self) -> u32 {
            self.rate
        }
        /// The name of the device that opened.
        pub fn name(&self) -> &str {
            &self.name
        }
        pub fn ctl(&self) -> &Arc<OutputCtl> {
            &self.ctl
        }
        /// Frames waiting in the ring.
        pub fn queued(&self) -> usize {
            self.tx.len()
        }
        /// Queue frames; returns the count accepted (the ring may be full).
        pub fn push(&self, frames: &[[f32; 2]]) -> usize {
            for (i, f) in frames.iter().enumerate() {
                if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) =
                    self.tx.try_send(*f)
                {
                    return i;
                }
            }
            frames.len()
        }
    }

    impl Drop for AudioOutput {
        fn drop(&mut self) {
            self.stop.take();
            if let Some(t) = self.thread.take() {
                let _ = t.join();
            }
        }
    }

    type Built = (cpal::Stream, u32, String, Sender<[f32; 2]>);

    fn build(want: &str, ctl: Arc<OutputCtl>, ring_seconds: f64) -> Result<Built, String> {
        let host = cpal::default_host();
        let mut dev = None;
        if !want.is_empty()
            && let Ok(mut it) = host.output_devices()
        {
            dev = it.find(|d| device_name(d) == want);
        }
        let dev = match dev {
            Some(d) => d,
            None => host
                .default_output_device()
                .ok_or("no audio output device")?,
        };
        let name = device_name(&dev);
        let sup = dev
            .default_output_config()
            .map_err(|e| format!("audio device {name}: {e}"))?;
        let config = sup.config();
        let rate = config.sample_rate;
        let channels = usize::from(config.channels.max(1));
        let cap = ((f64::from(rate) * ring_seconds.clamp(0.05, 10.0)) as usize).max(1024);
        let (tx, rx) = bounded::<[f32; 2]>(cap);
        let stream = match sup.sample_format() {
            SampleFormat::F32 => stream::<f32>(&dev, config, channels, rx, ctl),
            SampleFormat::I16 => stream::<i16>(&dev, config, channels, rx, ctl),
            SampleFormat::U16 => stream::<u16>(&dev, config, channels, rx, ctl),
            SampleFormat::I32 => stream::<i32>(&dev, config, channels, rx, ctl),
            f => return Err(format!("audio sample format {f:?} is not supported")),
        }?;
        stream.play().map_err(|e| format!("audio play: {e}"))?;
        Ok((stream, rate, name, tx))
    }

    fn stream<T: SizedSample + FromSample<f32>>(
        dev: &cpal::Device,
        config: cpal::StreamConfig,
        channels: usize,
        rx: Receiver<[f32; 2]>,
        ctl: Arc<OutputCtl>,
    ) -> Result<cpal::Stream, String> {
        let mut tmp = vec![0.0f32; channels];
        dev.build_output_stream::<T, _, _>(
            config,
            move |data: &mut [T], _| {
                let g = ctl.gain();
                let (mut played, mut under) = (0u64, 0u64);
                for frame in data.chunks_mut(channels) {
                    let f = match rx.try_recv() {
                        Ok(f) => {
                            played += 1;
                            f
                        }
                        Err(_) => {
                            under += 1;
                            [0.0; 2]
                        }
                    };
                    spread([f[0] * g, f[1] * g], channels, &mut tmp);
                    for (s, v) in frame.iter_mut().zip(&tmp) {
                        *s = T::from_sample(*v);
                    }
                }
                ctl.played.fetch_add(played, Ordering::Relaxed);
                ctl.underruns.fetch_add(under, Ordering::Relaxed);
            },
            |e| log::warn!("audio stream: {e}"),
            None,
        )
        .map_err(|e| format!("audio stream: {e}"))
    }
}

/// Without the `device` feature: no devices.
#[cfg(not(feature = "device"))]
pub fn output_devices() -> Vec<OutputDevice> {
    Vec::new()
}

/// Stand-in without the `device` feature: `open` always fails.
#[cfg(not(feature = "device"))]
pub struct AudioOutput {
    ctl: Arc<OutputCtl>,
}

#[cfg(not(feature = "device"))]
impl AudioOutput {
    pub fn open(_name: &str, _ctl: Arc<OutputCtl>, _ring_seconds: f64) -> Result<Self, String> {
        Err("this build has no audio output".into())
    }
    pub fn rate(&self) -> u32 {
        48_000
    }
    pub fn name(&self) -> &str {
        ""
    }
    pub fn ctl(&self) -> &Arc<OutputCtl> {
        &self.ctl
    }
    pub fn queued(&self) -> usize {
        0
    }
    pub fn push(&self, frames: &[[f32; 2]]) -> usize {
        frames.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ctl_clamps() {
        let c = OutputCtl::new();
        c.set_volume(2.0);
        assert_eq!(c.gain(), 1.0);
        c.set_volume(f32::NAN);
        assert_eq!(c.gain(), 0.0);
        c.set_volume(0.5);
        c.set_muted(true);
        assert_eq!(c.gain(), 0.0);
    }

    #[test]
    fn spread_channels() {
        let mut o = [9.0; 4];
        spread([1.0, 0.0], 1, &mut o);
        assert_eq!(o[0], 0.5);
        spread([1.0, -1.0], 4, &mut o);
        assert_eq!(o, [1.0, -1.0, 0.0, 0.0]);
    }

    #[test]
    fn listing_never_panics() {
        // No sound card on the test machine is fine: the list may be empty.
        let _ = output_devices();
    }
}
