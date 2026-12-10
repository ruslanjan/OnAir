// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sound-card IQ (port of `core/src/source/source_audio.cpp` with `cpal`
//! instead of miniaudio): a stereo I/Q pair from an SDR with audio output
//! (SoftRock, FiFi, ...), or the real IF / AF output of a receiver, made IQ
//! by [`AudioIf`]. The cpal stream lives on its own thread (`rusty-air-sdr-sound`):
//! a cpal stream is not `Send` on every platform. The device callback
//! converts and queues; `read` never waits.
//!
//! The dial is not touched: the user sets the radio frequency of the IF
//! centre (`freq=`). Example: an IC-7300 in USB with its 12 kHz IF on the
//! USB audio: `mode=real, if=12000, freq=14.074M`.
//!
//! Arguments: `device=` (part of the name; else the default input),
//! `rate=` (card rate, 48000), `mode=iq|real|usb|lsb`, `chan=0|1|2`,
//! `if=` (Hz), `invert=on`, `gain=` (dB, software), `dc=off`.

use crate::args::Args;
use crate::audioif::{AudioIf, AudioIfConfig, AudioIqMode};
use crate::feed::{Feed, Reader, lock};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use std::sync::{Arc, Mutex};

/// Reads the conversion settings from the arguments.
pub fn config_from_args(a: &Args) -> Result<AudioIfConfig> {
    let mode = match a.get("mode") {
        None => AudioIqMode::StereoIq,
        Some(m) => AudioIqMode::parse(m)
            .ok_or_else(|| Error::Format(format!("mode={m}: use iq, real, usb or lsb")))?,
    };
    let rate = a.num_or("rate", 48_000.0)?.clamp(8_000.0, 192_000.0);
    Ok(AudioIfConfig {
        mode,
        chan: a.num_or("chan", 0.0)?.clamp(0.0, 2.0) as u8,
        if_hz: a.num_or("if", 0.0)?.clamp(-0.5 * rate, 0.5 * rate),
        invert: a.flag_or("invert", false)?,
        gain_db: a.num_or("gain", 0.0)?.clamp(-60.0, 60.0) as f32,
        dc: a.flag_or("dc", true)?,
        rate,
    })
}

/// What the device callback does with interleaved frames of `channels`
/// channels: the first two (a mono card repeats its one) go through the
/// conversion into the queue.
pub fn deliver(
    conv: &mut AudioIf,
    cfg: &AudioIfConfig,
    data: &[f32],
    channels: usize,
    stereo: &mut Vec<f32>,
    out: &mut Vec<Complex32>,
    feed: &Feed,
) {
    let ch = channels.max(1);
    stereo.clear();
    for f in data.chunks_exact(ch) {
        let l = f[0];
        let r = if ch > 1 { f[1] } else { f[0] };
        stereo.push(l);
        stereo.push(r);
    }
    out.clear();
    conv.process(stereo, cfg, out);
    feed.push(out);
}

/// The sound cards that can record (names), the default first. Empty
/// without the `audio` feature.
pub fn input_devices() -> Vec<String> {
    #[cfg(feature = "audio")]
    {
        imp::input_devices()
    }
    #[cfg(not(feature = "audio"))]
    {
        Vec::new()
    }
}

/// A sound card as a source.
pub struct SoundCardSource {
    reader: Reader,
    cfg: Arc<Mutex<AudioIfConfig>>,
    center: Hz,
    level: Arc<Mutex<(f32, bool)>>,
}

impl SoundCardSource {
    pub fn open(args: &Args, _rate: f64) -> Result<SoundCardSource> {
        let cfg = config_from_args(args)?;
        let device = args.get("device").map(str::to_owned);
        let feed = Feed::new(
            format!("Sound card {}", device.as_deref().unwrap_or("(default)")),
            (cfg.rate * 2.0) as usize,
        );
        let cfg = Arc::new(Mutex::new(cfg));
        let level = Arc::new(Mutex::new((0f32, false)));
        let reader = Self::start(feed, device, Arc::clone(&cfg), Arc::clone(&level))?;
        Ok(SoundCardSource {
            reader,
            cfg,
            center: args.num_or("freq", 0.0)?,
            level,
        })
    }

    #[cfg(feature = "audio")]
    fn start(
        feed: Arc<Feed>,
        device: Option<String>,
        cfg: Arc<Mutex<AudioIfConfig>>,
        level: Arc<Mutex<(f32, bool)>>,
    ) -> Result<Reader> {
        let (ready_tx, ready_rx) =
            std::sync::mpsc::sync_channel::<std::result::Result<f64, String>>(1);
        let reader = Reader::spawn(feed, "rusty-air-sdr-sound", move |feed| {
            match imp::build(
                device.as_deref(),
                Arc::clone(&cfg),
                Arc::clone(&feed),
                level,
            ) {
                Ok((stream, rate)) => {
                    lock(&cfg).rate = rate;
                    let _ = ready_tx.send(Ok(rate));
                    while !feed.stopping() && feed.down().is_none() {
                        std::thread::sleep(std::time::Duration::from_millis(50));
                    }
                    drop(stream);
                }
                Err(e) => {
                    feed.fail(e.clone());
                    let _ = ready_tx.send(Err(e));
                }
            }
        })?;
        match ready_rx.recv_timeout(std::time::Duration::from_secs(5)) {
            Ok(Ok(_)) => Ok(reader),
            Ok(Err(e)) => Err(Error::Device(format!("sound card: {e}"))),
            Err(_) => Err(Error::Device("sound card: the device did not open".into())),
        }
    }

    #[cfg(not(feature = "audio"))]
    fn start(
        _feed: Arc<Feed>,
        _device: Option<String>,
        _cfg: Arc<Mutex<AudioIfConfig>>,
        _level: Arc<Mutex<(f32, bool)>>,
    ) -> Result<Reader> {
        Err(Error::Unsupported(
            "this build has no sound card input".into(),
        ))
    }

    /// Peak level (full scale 1) and whether the card clips.
    pub fn level(&self) -> (f32, bool) {
        *lock(&self.level)
    }
}

impl Source for SoundCardSource {
    fn sample_rate(&self) -> f64 {
        lock(&self.cfg).rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    /// The dial is the user's: the frequency is only noted.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        self.center = f;
        Ok(f)
    }

    /// A software gain in dB (None = 0 dB).
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        lock(&self.cfg).gain_db = db
            .filter(|d| d.is_finite())
            .unwrap_or(0.0)
            .clamp(-60.0, 60.0);
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let c = *lock(&self.cfg);
        let (pk, clip) = self.level();
        self.reader.feed.describe(&format!(
            "{} Hz, {:?}, peak {:.0} dBFS{}",
            c.rate,
            c.mode,
            20.0 * pk.max(1e-6).log10(),
            if clip { ", CLIPPING" } else { "" }
        ))
    }
}

#[cfg(feature = "audio")]
mod imp {
    use super::*;
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    use cpal::{FromSample, SampleFormat, SizedSample};

    fn name_of(d: &cpal::Device) -> String {
        d.description()
            .map(|x| x.name().to_owned())
            .unwrap_or_default()
    }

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

    pub fn build(
        device: Option<&str>,
        cfg: Arc<Mutex<AudioIfConfig>>,
        feed: Arc<Feed>,
        level: Arc<Mutex<(f32, bool)>>,
    ) -> std::result::Result<(cpal::Stream, f64), String> {
        let host = cpal::default_host();
        let dev = match device {
            None => host
                .default_input_device()
                .ok_or("no sound card that records")?,
            Some(want) => {
                let w = want.to_ascii_lowercase();
                host.input_devices()
                    .map_err(|e| e.to_string())?
                    .find(|d| name_of(d).to_ascii_lowercase().contains(&w))
                    .ok_or_else(|| format!("no sound card named \"{want}\""))?
            }
        };
        let want = lock(&cfg).rate as u32;
        // the configuration with the most channels (stereo for IQ) that has the rate; else the default
        let sup = dev
            .supported_input_configs()
            .map_err(|e| e.to_string())?
            .filter(|c| c.channels() >= 1)
            .filter_map(|c| c.try_with_sample_rate(want))
            .max_by_key(|c| (c.channels().min(2), c.sample_format() == SampleFormat::F32))
            .map_or_else(|| dev.default_input_config().map_err(|e| e.to_string()), Ok)?;
        let config = sup.config();
        let channels = usize::from(config.channels.max(1));
        let rate = f64::from(config.sample_rate);
        let stream = match sup.sample_format() {
            SampleFormat::F32 => stream::<f32>(&dev, config, channels, cfg, feed, level),
            SampleFormat::I16 => stream::<i16>(&dev, config, channels, cfg, feed, level),
            SampleFormat::I32 => stream::<i32>(&dev, config, channels, cfg, feed, level),
            SampleFormat::U16 => stream::<u16>(&dev, config, channels, cfg, feed, level),
            f => return Err(format!("sample format {f:?} is not supported")),
        }?;
        stream.play().map_err(|e| e.to_string())?;
        Ok((stream, rate))
    }

    fn stream<T: SizedSample>(
        dev: &cpal::Device,
        config: cpal::StreamConfig,
        channels: usize,
        cfg: Arc<Mutex<AudioIfConfig>>,
        feed: Arc<Feed>,
        level: Arc<Mutex<(f32, bool)>>,
    ) -> std::result::Result<cpal::Stream, String>
    where
        f32: FromSample<T>,
    {
        let mut conv = AudioIf::default();
        let mut stereo = Vec::new();
        let mut out = Vec::new();
        let mut floats = Vec::new();
        let f2 = Arc::clone(&feed);
        dev.build_input_stream::<T, _, _>(
            config,
            move |data: &[T], _| {
                floats.clear();
                floats.extend(data.iter().map(|s| s.to_sample::<f32>()));
                let c = *lock(&cfg);
                deliver(
                    &mut conv,
                    &c,
                    &floats,
                    channels,
                    &mut stereo,
                    &mut out,
                    &feed,
                );
                *lock(&level) = (conv.peak, conv.clipping);
            },
            move |e| f2.fail(format!("the sound card stopped: {e}")),
            None,
        )
        .map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn args_and_delivery() {
        let c =
            config_from_args(&Args::parse("mode=real,if=12000,rate=48000,chan=1,gain=6")).unwrap();
        assert_eq!(
            (c.mode, c.if_hz, c.chan, c.gain_db),
            (AudioIqMode::Real, 12_000.0, 1, 6.0)
        );
        assert!(config_from_args(&Args::parse("mode=fm")).is_err());
        let c = config_from_args(&Args::parse("if=1e9,rate=1")).unwrap();
        assert_eq!((c.rate, c.if_hz), (8_000.0, 4_000.0));
        // a stereo IQ card: frames go through as I and Q; a third channel is ignored
        let feed = Feed::new("t", 100);
        let cfg = AudioIfConfig {
            dc: false,
            ..AudioIfConfig::default()
        };
        let mut conv = AudioIf::default();
        let (mut st, mut out) = (Vec::new(), Vec::new());
        deliver(
            &mut conv,
            &cfg,
            &[0.5, -0.5, 9.0, 0.25, 0.0, 9.0],
            3,
            &mut st,
            &mut out,
            &feed,
        );
        let mut buf = [Complex32::default(); 4];
        assert_eq!(feed.read(&mut buf).unwrap(), 2);
        assert_eq!(
            &buf[..2],
            &[Complex32::new(0.5, -0.5), Complex32::new(0.25, 0.0)]
        );
        // a mono card repeats its channel
        deliver(&mut conv, &cfg, &[0.5], 1, &mut st, &mut out, &feed);
        assert_eq!(feed.read(&mut buf).unwrap(), 1);
        assert_eq!(buf[0], Complex32::new(0.5, 0.5));
    }

    #[test]
    fn missing_card_is_an_error() {
        // CI has no sound card that records: the default or a named card fails cleanly
        let _ = input_devices();
        assert!(SoundCardSource::open(&Args::parse("device=no-such-card-zz"), 48e3).is_err());
    }
}
