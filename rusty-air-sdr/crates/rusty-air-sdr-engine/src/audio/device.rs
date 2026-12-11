// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sound card (cpal). The stream lives on its own thread `rusty-air-sdr-audio`
//! (a cpal stream is not `Send` on every platform). The device callback
//! takes slices of frames from the ring, plays silence for what the ring
//! does not have, and applies volume and mute.

use super::AudioCtl;
use super::ring::{RingReader, RingWriter, ring};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SampleFormat, SizedSample};
use crossbeam_channel::{Sender, bounded};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

/// Ring length in seconds of audio.
const RING_SECONDS: f64 = 0.5;

/// The open device: dropped, it stops the stream and its thread.
pub(crate) struct Device {
    stop: Option<Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl Device {
    /// Open the default output; gives the device, its rate and the ring.
    pub(crate) fn open(ctl: Arc<AudioCtl>) -> Result<(Device, u32, RingWriter), String> {
        let (ready_tx, ready_rx) = bounded::<Result<(u32, RingWriter), String>>(1);
        let (stop_tx, stop_rx) = bounded::<()>(1);
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-audio".into())
            .spawn(move || match build(ctl) {
                Ok((stream, rate, ring)) => {
                    let _ = ready_tx.send(Ok((rate, ring)));
                    let _ = stop_rx.recv(); // until the engine drops the Device
                    drop(stream);
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(e));
                }
            })
            .map_err(|e| format!("cannot start the audio thread: {e}"))?;
        match ready_rx.recv_timeout(Duration::from_secs(5)) {
            Ok(Ok((rate, ring))) => {
                let dev = Device {
                    stop: Some(stop_tx),
                    thread: Some(thread),
                };
                Ok((dev, rate, ring))
            }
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
}

impl Drop for Device {
    fn drop(&mut self) {
        self.stop.take();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn build(ctl: Arc<AudioCtl>) -> Result<(cpal::Stream, u32, RingWriter), String> {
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
    let (tx, rx) = ring(((rate as f64 * RING_SECONDS) as usize).max(1024));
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
    mut rx: RingReader,
    ctl: Arc<AudioCtl>,
) -> Result<cpal::Stream, String> {
    dev.build_output_stream::<T, _, _>(
        config,
        move |data: &mut [T], _| {
            let g = ctl.gain();
            let mut out = data.chunks_mut(channels);
            for ([l, r], frame) in rx.take(out.len()).zip(&mut out) {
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
            // underrun: silence
            for s in out.flatten() {
                *s = T::from_sample(0.0f32);
            }
        },
        |e| log::warn!("audio stream: {e}"),
        None,
    )
    .map_err(|e| format!("audio stream: {e}"))
}
