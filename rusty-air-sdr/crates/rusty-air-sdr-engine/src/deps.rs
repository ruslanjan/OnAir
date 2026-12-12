// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The only place where the engine reaches the other crates: `rusty-air-sdr-source`
//! for sources, `rusty-air-sdr-modes` for receivers and generators, `rusty-air-sdr-dsp` for
//! the spectrum, the channelizer and the resamplers.

use rusty_air_sdr_core::{
    AudioBlock, Error, Generator, ModeId, ModeInfo, RadioSettings, Receiver, Result, Source,
    SourceKind,
};
use rusty_air_sdr_modes::registry;
use rusty_air_sdr_source::{RtlTcpSource, RtlUsbConfig, RtlUsbSource};

pub use rusty_air_sdr_dsp::spectrum::WINDOW_ENBW_BINS;
pub use rusty_air_sdr_dsp::{Channelizer, Spectrum, ZoomSpectrum, condition};

/// The rate a radio is set to for `mode` (2.4 MS/s for an unknown mode).
pub fn source_rate(mode: ModeId) -> f64 {
    registry::info(mode).map_or(2_400_000.0, |i| i.source_rate)
}

/// What the engine asks of a source when it opens it.
#[derive(Debug, Clone, PartialEq)]
pub struct OpenRequest {
    pub mode: ModeId,
    /// The sample rate for a radio that can choose its rate.
    pub rate: f64,
    /// The radio settings (the RTL-SDR on USB takes them before its first
    /// tune; the engine gives them to the other sources after the open).
    pub radio: RadioSettings,
}

#[cfg(test)]
impl OpenRequest {
    pub fn for_mode(mode: ModeId) -> OpenRequest {
        OpenRequest {
            mode,
            rate: source_rate(mode),
            radio: RadioSettings::default(),
        }
    }
}

/// Highest rate asked of an RTL-SDR (USB or rtl_tcp).
pub const RTL_MAX_RATE: f64 = 3_200_000.0;

/// Highest rate an RTL-SDR is set to for a mode that wants more: 2.4 MS/s is
/// the fastest rate the dongles give without dropping samples on USB.
pub const RTL_WIDE_RATE: f64 = 2_400_000.0;

/// The rate to ask of a radio: the rate chosen ("Auto": the mode's
/// `source_rate`) times the decimation in RustyAirSDR. An RTL-SDR only takes
/// 225 001..300 000 and 900 001..3 200 000 S/s, so its rate is moved into
/// those ranges ([`fit_rtl_rate`]); the engine resamples to the mode's rate.
pub fn wanted_rate(kind: &SourceKind, mode: ModeId, chosen: Option<f64>, decim: u32) -> f64 {
    let base = chosen
        .filter(|r| r.is_finite() && *r > 0.0)
        .unwrap_or_else(|| source_rate(mode));
    let r = base * f64::from(decim.max(1));
    match kind {
        SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. } => fit_rtl_rate(
            r,
            if decim > 1 {
                RTL_MAX_RATE
            } else {
                RTL_WIDE_RATE
            },
        ),
        _ => r,
    }
}

/// The nearest rate to `r` that an RTL-SDR takes, at most `max`: below the
/// low band 240 kS/s, in the gap between the bands 960 kS/s, above `max`
/// `max`. A rate it takes is kept.
pub fn fit_rtl_rate(r: f64, max: f64) -> f64 {
    if !(r.is_finite() && r > 0.0) {
        RTL_WIDE_RATE
    } else if r <= 225_000.0 {
        240_000.0
    } else if r <= 300_000.0 {
        r
    } else if r <= 900_000.0 {
        960_000.0
    } else if r > max.min(RTL_MAX_RATE) {
        max.min(RTL_MAX_RATE)
    } else {
        r
    }
}

/// Open a source. A radio that can choose its rate (rtl_tcp, RTL-SDR on USB,
/// the rusty-air-sdr-sdr radios) is set to `req.rate`.
pub fn open_source(kind: &SourceKind, req: &OpenRequest) -> Result<Box<dyn Source>> {
    match kind {
        SourceKind::RtlTcp { host, port } => {
            let mut s = RtlTcpSource::connect(host, *port)?;
            s.set_sample_rate(req.rate)?;
            Ok(Box::new(s))
        }
        SourceKind::RtlUsb { index } => {
            let cfg = RtlUsbConfig {
                sample_rate: req.rate.round() as u32,
                radio: req.radio.clone(),
                ..RtlUsbConfig::default()
            };
            Ok(Box::new(RtlUsbSource::open_with(*index, cfg)?))
        }
        SourceKind::Device { driver, args } => rusty_air_sdr_sdr::open(driver, args, req.rate),
        _ => rusty_air_sdr_source::open(kind, &make_generator),
    }
}

/// True when the source of `kind` sets its rate from the mode, so a mode
/// change with another `source_rate` must reopen it.
pub fn rate_follows_mode(kind: &SourceKind) -> bool {
    matches!(
        kind,
        SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. } | SourceKind::Device { .. }
    )
}

/// The receiver of a mode; None for a mode that is not registered.
pub fn make_receiver(mode: ModeId) -> Option<Box<dyn Receiver>> {
    registry::receiver(mode)
}

/// The test-signal generator of a mode, with its description.
pub fn make_generator(mode: ModeId) -> Result<(Box<dyn Generator>, ModeInfo)> {
    let def =
        registry::get(mode).ok_or_else(|| Error::Unsupported(format!("unknown mode {mode}")))?;
    let make = def
        .generator
        .ok_or_else(|| Error::Unsupported(format!("{}: no test signal", def.info.name)))?;
    Ok((make(), def.info))
}

/// Audio blocks (any rate, mono or stereo) to stereo frames at the device
/// rate, with one `rusty_air_sdr_dsp::AudioResampler` per channel. The ratio can
/// change by a small quantity while it runs (`set_trim`): the clock
/// correction of the sound card.
pub struct AudioResampler {
    out_rate: u32,
    in_rate: u32,
    trim: f64,
    channels: [rusty_air_sdr_dsp::AudioResampler; 2],
    input: [Vec<f32>; 2],
    output: [Vec<f32>; 2],
}

impl AudioResampler {
    pub fn new(out_rate: u32) -> AudioResampler {
        let out_rate = out_rate.max(1);
        let r = || {
            rusty_air_sdr_dsp::AudioResampler::adjustable(f64::from(out_rate), f64::from(out_rate))
        };
        AudioResampler {
            out_rate,
            in_rate: 0,
            trim: 1.0,
            channels: [r(), r()],
            input: [Vec::new(), Vec::new()],
            output: [Vec::new(), Vec::new()],
        }
    }

    /// Multiply the ratio `in / out` by `trim` from the next block: above 1
    /// gives fewer frames (the sound card is slower than the radio).
    pub fn set_trim(&mut self, trim: f64) {
        self.trim = trim;
    }

    /// Append the frames of `block` to `out`.
    pub fn process(&mut self, block: &AudioBlock, out: &mut Vec<[f32; 2]>) {
        let ch = block.channels as usize;
        if block.rate == 0 || ch == 0 {
            return;
        }
        if block.rate != self.in_rate {
            self.in_rate = block.rate;
            let (i, o) = (f64::from(block.rate), f64::from(self.out_rate));
            let r = || rusty_air_sdr_dsp::AudioResampler::adjustable(i, o);
            self.channels = [r(), r()];
        }
        for c in &mut self.channels {
            c.set_trim(self.trim);
        }
        let clean = |v: f32| {
            if v.is_finite() {
                v.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        };
        let stereo = ch > 1;
        for (c, buf) in self.input.iter_mut().enumerate() {
            buf.clear();
            if c == 0 || stereo {
                buf.extend(block.samples.chunks_exact(ch).map(|f| clean(f[c])));
            }
        }
        let used = if stereo { 2 } else { 1 };
        for c in 0..used {
            self.channels[c].process(&self.input[c], &mut self.output[c]);
        }
        let (l, r) = (&self.output[0], &self.output[if stereo { 1 } else { 0 }]);
        out.extend(l.iter().zip(r).map(|(&l, &r)| [l, r]));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn audio_resampler_ratio_and_level() {
        let mut a = AudioResampler::new(48_000);
        let mut out = Vec::new();
        let b = AudioBlock {
            rate: 24_000,
            channels: 1,
            samples: vec![0.5; 2400],
        };
        for _ in 0..10 {
            a.process(&b, &mut out);
        }
        assert!((out.len() as i64 - 48_000).abs() < 64, "{}", out.len());
        assert!(
            out[4000..]
                .iter()
                .all(|f| (f[0] - 0.5).abs() < 1e-2 && (f[1] - 0.5).abs() < 1e-2)
        );
    }

    #[test]
    fn audio_resampler_trim_changes_the_frame_count() {
        let b = AudioBlock {
            rate: 48_000,
            channels: 1,
            samples: vec![0.5; 4800],
        };
        for (trim, want) in [(1.0, 480_000i64), (1.0005, 479_760), (0.9995, 480_240)] {
            let mut a = AudioResampler::new(48_000);
            a.set_trim(trim);
            let mut out = Vec::new();
            for _ in 0..100 {
                a.process(&b, &mut out);
            }
            assert!(
                (out.len() as i64 - want).abs() <= 2,
                "{trim}: {}",
                out.len()
            );
            assert!(out[4000..].iter().all(|f| (f[0] - 0.5).abs() < 1e-2));
        }
    }

    #[test]
    fn audio_resampler_keeps_stereo_channels_apart() {
        let mut a = AudioResampler::new(44_100);
        let mut out = Vec::new();
        let samples: Vec<f32> = (0..9600).flat_map(|_| [0.25, -0.75]).collect();
        let b = AudioBlock {
            rate: 48_000,
            channels: 2,
            samples,
        };
        for _ in 0..5 {
            a.process(&b, &mut out);
        }
        assert!(
            out[4000..]
                .iter()
                .all(|f| (f[0] - 0.25).abs() < 1e-2 && (f[1] + 0.75).abs() < 1e-2)
        );
    }

    #[test]
    fn files_open_through_rusty_air_sdr_source() {
        let dir =
            std::env::temp_dir().join(format!("rusty-air-sdr-engine-src-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("t.cu8");
        std::fs::write(&p, [255u8, 0, 128, 128, 0, 255]).unwrap();
        let kind = SourceKind::File {
            path: p.to_string_lossy().into_owned(),
            rate: Some(1000.0),
            center: None,
            looped: false,
        };
        let mut s = open_source(&kind, &OpenRequest::for_mode(ModeId("ais"))).unwrap();
        assert_eq!(s.sample_rate(), 1000.0);
        let mut b = [rusty_air_sdr_core::Complex32::default(); 8];
        assert_eq!(s.read(&mut b).unwrap(), 3);
        assert!(b[0].re > 0.99 && b[0].im < -0.99);
        assert!(matches!(
            s.read(&mut b),
            Err(rusty_air_sdr_core::Error::EndOfStream)
        ));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn test_signals_from_the_registry() {
        let mut s = open_source(
            &SourceKind::TestSignal(ModeId("ais")),
            &OpenRequest::for_mode(ModeId("ais")),
        )
        .unwrap();
        assert_eq!(s.sample_rate(), 96_000.0);
        let mut b = [rusty_air_sdr_core::Complex32::default(); 64];
        assert_eq!(s.read(&mut b).unwrap(), 64);
        let unknown = SourceKind::TestSignal(ModeId("no-such-mode"));
        assert!(matches!(
            open_source(&unknown, &OpenRequest::for_mode(ModeId("ais"))),
            Err(Error::Unsupported(_))
        ));
        assert_eq!(source_rate(ModeId("adsb")), 2e6);
        assert_eq!(source_rate(ModeId("no-such-mode")), 2.4e6);
        let usb = SourceKind::RtlUsb { index: 0 };
        assert_eq!(wanted_rate(&usb, ModeId("adsb"), None, 1), 2e6);
        assert_eq!(wanted_rate(&usb, ModeId("adsb"), Some(1.024e6), 2), 2.048e6);
        assert_eq!(wanted_rate(&usb, ModeId("adsb"), None, 4), RTL_MAX_RATE);
    }

    #[test]
    fn an_rtl_sdr_is_never_asked_a_rate_it_refuses() {
        let usable =
            |r: f64| (225_001.0..=300_000.0).contains(&r) || (900_001.0..=3_200_000.0).contains(&r);
        let tcp = SourceKind::RtlTcp {
            host: "x".into(),
            port: 1,
        };
        for kind in [SourceKind::RtlUsb { index: 0 }, tcp] {
            for d in registry::all() {
                for decim in [1, 2, 8] {
                    let r = wanted_rate(&kind, d.info.id, None, decim);
                    assert!(usable(r), "{} x{decim}: {r}", d.info.id);
                }
            }
            for chosen in [48e3, 250e3, 500e3, 1.024e6, 9e6] {
                assert!(usable(wanted_rate(&kind, ModeId("adsb"), Some(chosen), 1)));
            }
        }
        let usb = SourceKind::RtlUsb { index: 0 };
        // the ATSC rate of the report, DVB, a sound-card meter, eLoran
        assert_eq!(wanted_rate(&usb, ModeId("atsc"), None, 1), RTL_WIDE_RATE);
        assert_eq!(wanted_rate(&usb, ModeId("dvb"), None, 1), RTL_WIDE_RATE);
        assert_eq!(wanted_rate(&usb, ModeId("sinad"), None, 1), 240_000.0);
        assert_eq!(wanted_rate(&usb, ModeId("eloran"), None, 1), 960_000.0);
        assert_eq!(
            wanted_rate(&usb, ModeId("mpt1327_trunking"), None, 1),
            240_000.0
        );
        // other radios get the mode's rate
        let dev = SourceKind::Device {
            driver: "hackrf".into(),
            args: String::new(),
        };
        assert_eq!(
            wanted_rate(&dev, ModeId("atsc"), None, 1),
            source_rate(ModeId("atsc"))
        );
    }

    #[test]
    fn rtl_tcp_without_a_server_is_an_error() {
        // port 9 on localhost: nothing listens there in CI
        let kind = SourceKind::RtlTcp {
            host: "127.0.0.1".into(),
            port: 9,
        };
        assert!(open_source(&kind, &OpenRequest::for_mode(ModeId("adsb"))).is_err());
    }

    #[test]
    fn rtl_usb_without_a_dongle_is_an_error() {
        // no dongle has this number
        let kind = SourceKind::RtlUsb { index: 999 };
        assert!(open_source(&kind, &OpenRequest::for_mode(ModeId("adsb"))).is_err());
        assert!(rate_follows_mode(&kind));
    }
}
