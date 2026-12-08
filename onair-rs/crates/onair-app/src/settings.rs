// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Settings that persist between runs (eframe storage, serde). Every field has
//! a default, so an old or broken settings file never stops the app.

use crate::colormap::ColorMap;
use crate::format::{parse_freq_mhz, parse_rate};
use onair_core::{Hz, ModeId, SourceKind};
use serde::{Deserialize, Serialize};

/// The key in eframe's storage.
pub const STORAGE_KEY: &str = "onair-settings";

/// FFT sizes offered in the View menu (the engine accepts 256..=16384).
pub const FFT_SIZES: [usize; 7] = [256, 512, 1024, 2048, 4096, 8192, 16384];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum Theme {
    #[default]
    Dark,
    Light,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum SourceType {
    #[default]
    TestSignal,
    File,
    RtlTcp,
    /// RTL-SDR on USB, without rtl_tcp.
    RtlUsb,
}

impl SourceType {
    pub const ALL: [SourceType; 4] = [
        SourceType::TestSignal,
        SourceType::File,
        SourceType::RtlUsb,
        SourceType::RtlTcp,
    ];

    pub fn name(self) -> &'static str {
        match self {
            SourceType::TestSignal => "Test signal",
            SourceType::File => "IQ file",
            SourceType::RtlTcp => "rtl_tcp",
            SourceType::RtlUsb => "RTL-SDR (USB)",
        }
    }
}

/// The source form of the top bar, as the user typed it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SourceForm {
    pub kind: SourceType,
    pub test_mode: ModeId,
    /// The test signal follows the selected mode.
    pub test_follows_mode: bool,
    pub file_path: String,
    /// Sample rate as typed ("2.4M"); empty = from the file.
    pub file_rate: String,
    /// Centre frequency in MHz as typed; empty = from the file.
    pub file_center: String,
    pub file_loop: bool,
    pub rtl_host: String,
    pub rtl_port: u16,
    /// Number of the RTL-SDR on USB (0 = the first found).
    pub rtl_usb_index: u32,
}

impl Default for SourceForm {
    fn default() -> Self {
        SourceForm {
            kind: SourceType::TestSignal,
            test_mode: ModeId::FmBroadcast,
            test_follows_mode: true,
            file_path: String::new(),
            file_rate: String::new(),
            file_center: String::new(),
            file_loop: true,
            rtl_host: "127.0.0.1".to_owned(),
            rtl_port: 1234,
            rtl_usb_index: 0,
        }
    }
}

impl SourceForm {
    /// The engine's source, or a message that says what is wrong with the form.
    pub fn to_kind(&self) -> Result<SourceKind, String> {
        match self.kind {
            SourceType::TestSignal => Ok(SourceKind::TestSignal(self.test_mode)),
            SourceType::File => {
                let path = self.file_path.trim();
                if path.is_empty() {
                    return Err("choose an IQ file first (File > Open IQ file)".to_owned());
                }
                let rate = match self.file_rate.trim() {
                    "" => None,
                    t => Some(parse_rate(t).ok_or_else(|| format!("bad sample rate \"{t}\""))?),
                };
                let center = match self.file_center.trim() {
                    "" => None,
                    t => Some(
                        parse_freq_mhz(t).ok_or_else(|| format!("bad centre frequency \"{t}\""))?,
                    ),
                };
                Ok(SourceKind::File {
                    path: path.to_owned(),
                    rate,
                    center,
                    looped: self.file_loop,
                })
            }
            SourceType::RtlTcp => {
                let host = self.rtl_host.trim();
                if host.is_empty() {
                    return Err("enter the rtl_tcp host".to_owned());
                }
                if self.rtl_port == 0 {
                    return Err("enter the rtl_tcp port".to_owned());
                }
                Ok(SourceKind::RtlTcp {
                    host: host.to_owned(),
                    port: self.rtl_port,
                })
            }
            SourceType::RtlUsb => Ok(SourceKind::RtlUsb {
                index: self.rtl_usb_index,
            }),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub source: SourceForm,
    pub mode: ModeId,
    pub center: Hz,
    pub offset: Hz,
    pub gain_auto: bool,
    pub gain_db: f32,
    pub volume: f32,
    pub muted: bool,
    pub theme: Theme,
    pub fft_size: usize,
    pub peak_hold: bool,
    pub colormap: ColorMap,
    /// Spectrum and waterfall range follow the noise floor.
    pub auto_range: bool,
    pub spec_min_db: f32,
    pub spec_max_db: f32,
    pub wf_min_db: f32,
    pub wf_max_db: f32,
    /// Show the decode panel.
    pub show_decodes: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            source: SourceForm::default(),
            mode: ModeId::FmBroadcast,
            center: ModeId::FmBroadcast.default_frequency(),
            offset: 0.0,
            gain_auto: true,
            gain_db: 30.0,
            volume: 0.5,
            muted: false,
            theme: Theme::Dark,
            fft_size: 2048,
            peak_hold: false,
            colormap: ColorMap::Turbo,
            auto_range: true,
            spec_min_db: -110.0,
            spec_max_db: -20.0,
            wf_min_db: -100.0,
            wf_max_db: -40.0,
            show_decodes: true,
        }
    }
}

impl Settings {
    /// Repair values that a hand-edited or old settings file may hold.
    pub fn sanitized(mut self) -> Self {
        let d = Settings::default();
        if !FFT_SIZES.contains(&self.fft_size) {
            self.fft_size = d.fft_size;
        }
        if !self.center.is_finite() || self.center < 0.0 {
            self.center = self.mode.default_frequency();
        }
        if !self.offset.is_finite() {
            self.offset = 0.0;
        }
        if !self.volume.is_finite() {
            self.volume = d.volume;
        }
        self.volume = self.volume.clamp(0.0, 1.0);
        if !self.gain_db.is_finite() {
            self.gain_db = d.gain_db;
        }
        self.gain_db = self.gain_db.clamp(0.0, 60.0);
        for (lo, hi, dlo, dhi) in [
            (
                &mut self.spec_min_db,
                &mut self.spec_max_db,
                d.spec_min_db,
                d.spec_max_db,
            ),
            (
                &mut self.wf_min_db,
                &mut self.wf_max_db,
                d.wf_min_db,
                d.wf_max_db,
            ),
        ] {
            if !lo.is_finite() || !hi.is_finite() || *hi - *lo < 1.0 {
                *lo = dlo;
                *hi = dhi;
            }
        }
        self
    }

    pub fn gain(&self) -> Option<f32> {
        (!self.gain_auto).then_some(self.gain_db)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_kinds() {
        let mut f = SourceForm::default();
        assert_eq!(f.to_kind(), Ok(SourceKind::TestSignal(ModeId::FmBroadcast)));
        f.kind = SourceType::File;
        assert!(f.to_kind().is_err());
        f.file_path = "/tmp/a.cu8".into();
        assert_eq!(
            f.to_kind(),
            Ok(SourceKind::File {
                path: "/tmp/a.cu8".into(),
                rate: None,
                center: None,
                looped: true
            })
        );
        f.file_rate = "2.4M".into();
        f.file_center = "100.1".into();
        f.file_loop = false;
        assert_eq!(
            f.to_kind(),
            Ok(SourceKind::File {
                path: "/tmp/a.cu8".into(),
                rate: Some(2.4e6),
                center: Some(100.1e6),
                looped: false
            })
        );
        f.file_rate = "fast".into();
        assert!(f.to_kind().unwrap_err().contains("sample rate"));
        f.kind = SourceType::RtlTcp;
        assert_eq!(
            f.to_kind(),
            Ok(SourceKind::RtlTcp {
                host: "127.0.0.1".into(),
                port: 1234
            })
        );
        f.rtl_host = " ".into();
        assert!(f.to_kind().is_err());
        f.kind = SourceType::RtlUsb;
        f.rtl_usb_index = 1;
        assert_eq!(f.to_kind(), Ok(SourceKind::RtlUsb { index: 1 }));
    }

    #[test]
    fn old_settings_without_usb_fields_load() {
        // a settings file written before the USB source existed
        let old = r#"{"source":{"kind":"RtlTcp","test_mode":"Ais","test_follows_mode":false,"file_path":"","file_rate":"","file_center":"","file_loop":true,"rtl_host":"10.0.0.2","rtl_port":1235},"mode":"Ais"}"#;
        let s: Settings = serde_json::from_str(old).unwrap();
        assert_eq!(s.source.kind, SourceType::RtlTcp);
        assert_eq!(s.source.rtl_port, 1235);
        assert_eq!(s.source.rtl_usb_index, 0);
        let mut n = s.clone();
        n.source.kind = SourceType::RtlUsb;
        n.source.rtl_usb_index = 2;
        let back: Settings = serde_json::from_str(&serde_json::to_string(&n).unwrap()).unwrap();
        assert_eq!(back, n);
    }

    #[test]
    fn round_trip_and_defaults() {
        let s = Settings {
            mode: ModeId::Ais,
            offset: 25_000.0,
            ..Settings::default()
        };
        let json = serde_json::to_string(&s).unwrap();
        let back: Settings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, s);
        // missing fields take their defaults
        let partial: Settings = serde_json::from_str(r#"{"mode":"Adsb"}"#).unwrap();
        assert_eq!(partial.mode, ModeId::Adsb);
        assert_eq!(partial.fft_size, 2048);
    }

    #[test]
    fn sanitize() {
        let s = Settings {
            fft_size: 3000,
            volume: 7.0,
            spec_min_db: 0.0,
            spec_max_db: -10.0,
            ..Settings::default()
        }
        .sanitized();
        assert_eq!(s.fft_size, 2048);
        assert_eq!(s.volume, 1.0);
        assert_eq!(s.spec_min_db, -110.0);
        assert_eq!(
            Settings {
                gain_auto: false,
                gain_db: 12.0,
                ..Settings::default()
            }
            .gain(),
            Some(12.0)
        );
        assert_eq!(Settings::default().gain(), None);
    }
}
