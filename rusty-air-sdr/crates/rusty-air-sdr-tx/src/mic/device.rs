// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The cpal input stream of the microphone. The stream lives on its own thread (a cpal stream cannot move
//! between threads on every system); dropping the [`MicInput`] stops it.

use super::{LiveAudio, ToVoiceRate};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SampleFormat, SizedSample};
use std::sync::Arc;
use std::sync::mpsc::{Sender, channel};
use std::thread::JoinHandle;
use std::time::Duration;

fn name_of(d: &cpal::Device) -> String {
    d.description()
        .map(|x| x.name().to_owned())
        .unwrap_or_default()
}

/// The names of the input devices (the default first).
pub fn input_devices() -> Vec<String> {
    let host = cpal::default_host();
    let mut v = Vec::new();
    if let Some(d) = host.default_input_device() {
        v.push(name_of(&d));
    }
    if let Ok(list) = host.input_devices() {
        for d in list {
            let n = name_of(&d);
            if !n.is_empty() && !v.contains(&n) {
                v.push(n);
            }
        }
    }
    v
}

/// An open microphone.
pub struct MicInput {
    name: String,
    stop: Option<Sender<()>>,
    thread: Option<JoinHandle<()>>,
}

impl MicInput {
    /// Open the input device `device` ("" = the default) into `live`. Waits at most 5 s for the device.
    pub fn open(device: &str, live: Arc<LiveAudio>) -> Result<MicInput, String> {
        let (ready_tx, ready_rx) = channel::<Result<String, String>>();
        let (stop_tx, stop_rx) = channel::<()>();
        let want = device.to_owned();
        let thread = std::thread::Builder::new()
            .name("tx-microphone".into())
            .spawn(move || match build(&want, live) {
                Ok((stream, name)) => {
                    let _ = ready_tx.send(Ok(name));
                    let _ = stop_rx.recv();
                    drop(stream);
                }
                Err(e) => {
                    let _ = ready_tx.send(Err(e));
                }
            })
            .map_err(|e| format!("cannot start the microphone thread: {e}"))?;
        match ready_rx.recv_timeout(Duration::from_secs(5)) {
            Ok(Ok(name)) => Ok(MicInput {
                name,
                stop: Some(stop_tx),
                thread: Some(thread),
            }),
            Ok(Err(e)) => {
                let _ = thread.join();
                Err(e)
            }
            Err(_) => Err("the microphone did not open".into()),
        }
    }

    /// The name of the device that opened.
    pub fn name(&self) -> &str {
        &self.name
    }
}

impl Drop for MicInput {
    fn drop(&mut self) {
        self.stop.take();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn build(want: &str, live: Arc<LiveAudio>) -> Result<(cpal::Stream, String), String> {
    let host = cpal::default_host();
    let dev = if want.is_empty() {
        host.default_input_device()
            .ok_or("no microphone (no input device)")?
    } else {
        host.input_devices()
            .map_err(|e| e.to_string())?
            .find(|d| name_of(d) == want)
            .ok_or_else(|| format!("no input device named \"{want}\""))?
    };
    let name = name_of(&dev);
    let sup = dev
        .default_input_config()
        .map_err(|e| format!("{name}: {e}"))?;
    let config = sup.config();
    let ch = usize::from(config.channels.max(1));
    let rate = f64::from(config.sample_rate);
    let stream = match sup.sample_format() {
        SampleFormat::F32 => stream::<f32>(&dev, config, ch, rate, live),
        SampleFormat::I16 => stream::<i16>(&dev, config, ch, rate, live),
        SampleFormat::I32 => stream::<i32>(&dev, config, ch, rate, live),
        SampleFormat::U16 => stream::<u16>(&dev, config, ch, rate, live),
        f => return Err(format!("{name}: the sample format {f:?} is not supported")),
    }?;
    stream.play().map_err(|e| format!("{name}: {e}"))?;
    Ok((stream, name))
}

fn stream<T: SizedSample>(
    dev: &cpal::Device,
    config: cpal::StreamConfig,
    ch: usize,
    rate: f64,
    live: Arc<LiveAudio>,
) -> Result<cpal::Stream, String>
where
    f32: FromSample<T>,
{
    let mut rs = ToVoiceRate::new(rate);
    let mut mono = Vec::new();
    let mut out = Vec::new();
    dev.build_input_stream::<T, _, _>(
        config,
        move |data: &[T], _| {
            mono.clear();
            mono.extend(
                data.chunks(ch)
                    .map(|f| f.iter().map(|s| s.to_sample::<f32>()).sum::<f32>() / ch as f32),
            );
            rs.process(&mono, &mut out);
            live.push(&out);
        },
        |e| log::warn!("microphone: {e}"),
        None,
    )
    .map_err(|e| e.to_string())
}
