// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Settings that persist between runs (eframe storage, serde). Every field has
//! a default, so an old or broken settings file never stops the app.

use crate::colormap::ColorMap;
use crate::format::{parse_freq_mhz, parse_rate};
use onair_core::{Hz, ModeId, SourceKind, Station};
use onair_engine::{AudioProfile, CleanupBank};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// The mode the app starts in.
pub const DEFAULT_MODE: ModeId = ModeId("fm");

/// The registered mode for an id from a settings file: the id itself, the
/// mode an old id (an enum name such as "FmBroadcast") stands for, or None.
pub fn known_mode(id: ModeId) -> Option<ModeId> {
    onair_modes::registry::lookup(id.0).map(|d| d.info.id)
}

/// The default frequency of a mode (100 MHz for an unknown one).
pub fn default_frequency(id: ModeId) -> Hz {
    onair_modes::registry::info(id).map_or(100e6, |i| i.default_frequency)
}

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

/// The workspace tabs of the top bar (RX, TX, Ham, Scan), as in the C++ app.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum Workspace {
    #[default]
    Rx,
    Tx,
    Ham,
    Scan,
}

impl Workspace {
    pub const ALL: [Workspace; 4] = [
        Workspace::Rx,
        Workspace::Tx,
        Workspace::Ham,
        Workspace::Scan,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Workspace::Rx => "RX",
            Workspace::Tx => "TX",
            Workspace::Ham => "Ham",
            Workspace::Scan => "Scan",
        }
    }
}

/// Tuning steps of the top bar (Hz); 0 = the step of the mode.
pub const TUNE_STEPS: [f64; 10] = [0.0, 1.0, 10.0, 100.0, 1e3, 5e3, 6.25e3, 12.5e3, 25e3, 100e3];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
pub enum SourceType {
    #[default]
    TestSignal,
    File,
    RtlTcp,
    /// RTL-SDR on USB, without rtl_tcp.
    RtlUsb,
    /// Another radio, through `onair-sdr` (driver key and arguments).
    Device,
}

impl SourceType {
    pub const ALL: [SourceType; 5] = [
        SourceType::TestSignal,
        SourceType::File,
        SourceType::RtlUsb,
        SourceType::RtlTcp,
        SourceType::Device,
    ];

    pub fn name(self) -> &'static str {
        match self {
            SourceType::TestSignal => "Test signal",
            SourceType::File => "IQ file",
            SourceType::RtlTcp => "rtl_tcp",
            SourceType::RtlUsb => "RTL-SDR (USB)",
            SourceType::Device => "Other radio",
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
    /// Driver key of another radio (`onair_sdr::drivers`).
    pub device_driver: String,
    /// Arguments of that radio ("serial=...", "host=...:port").
    pub device_args: String,
}

impl Default for SourceForm {
    fn default() -> Self {
        SourceForm {
            kind: SourceType::TestSignal,
            test_mode: DEFAULT_MODE,
            test_follows_mode: true,
            file_path: String::new(),
            file_rate: String::new(),
            file_center: String::new(),
            file_loop: true,
            rtl_host: "127.0.0.1".to_owned(),
            rtl_port: 1234,
            rtl_usb_index: 0,
            device_driver: String::new(),
            device_args: String::new(),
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
            SourceType::Device => {
                let driver = self.device_driver.trim();
                if driver.is_empty() {
                    return Err("choose a radio".to_owned());
                }
                Ok(SourceKind::Device {
                    driver: driver.to_owned(),
                    args: self.device_args.trim().to_owned(),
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
    /// Receiver settings the user changed: mode id -> key -> value.
    pub params: BTreeMap<String, BTreeMap<String, String>>,
    /// The user's station (the engine gives it to the receivers).
    pub station: Station,
    /// The ids of the platform panels that are open (`panels::Panel::id`).
    pub open_panels: BTreeSet<String>,
    /// Show the left side panel (source, record, gain, tuner, mode).
    pub show_left: bool,
    /// The workspace tab (RX, TX, Ham, Scan); the app opens on the last one.
    pub workspace: Workspace,
    /// The last sub-tab of the Ham and the Scan tab (its name).
    pub ham_tab: String,
    pub scan_tab: String,
    /// The engine removes the radio's DC spike.
    pub dc_removal: bool,
    pub iq_correction: bool,
    /// Antenna power (bias-tee) of the radio.
    pub bias_tee: bool,
    /// Frequency correction of the radio's clock, in ppm.
    pub ppm: f64,
    /// Spectrum zoom: 1 = the whole band (panorama), up to [`MAX_ZOOM`].
    pub zoom: f32,
    /// Share of the height of the middle that the spectrum takes (the rest
    /// is the waterfall).
    pub spec_frac: f32,
    /// Labels on the spectrum (channel, band edges).
    pub show_labels: bool,
    /// "Whole span": every signal of the span gets a receiver of the mode.
    pub whole_span: bool,
    /// "Follow calls": the main receiver goes to the carrier with a voice call.
    pub follow_calls: bool,
    /// The right panel shows only the main settings of the mode.
    pub simple: bool,
    /// The tuning step in Hz (0 = the step of the mode).
    pub tune_step: f64,
    /// Start the receiver when OnAir starts.
    pub start_on_launch: bool,
    /// Size of the whole UI (egui zoom factor).
    pub ui_scale: f32,
    /// The extra folder for the voice codec plug-ins (Help > Voice codecs); empty: none.
    pub codec_dir: String,
    /// Audio cleanup: the settings of each kind of sound and the kind chosen
    /// per mode (the pop-up next to the volume).
    pub cleanup: CleanupBank,
    /// The Audio cleanup pop-up shows the Advanced tab.
    pub cleanup_advanced: bool,
    /// The radio settings (Radio settings of the left panel).
    pub radio: onair_core::RadioSettings,
    /// The radio settings saved as presets (`onair_store::preset` text).
    pub radio_presets: Vec<String>,
    /// The sample rate chosen in the Tuner section (None: Auto).
    pub sample_rate: Option<f64>,
    /// The second mode of the Tuner section.
    pub second: crate::widgets::tuner::SecondForm,
    /// Docking: on or off, the tree and the saved layouts (View > Docking).
    pub dock: crate::dock::DockSettings,
    /// The tours: seen, and where a guided tour was left.
    pub tour: crate::tour::TourSettings,
    /// Time, power and the other preferences (`crate::prefs`).
    pub prefs: crate::prefs::Prefs,
}

/// Highest spectrum zoom.
pub const MAX_ZOOM: f32 = 64.0;

impl Default for Settings {
    fn default() -> Self {
        Settings {
            source: SourceForm::default(),
            mode: DEFAULT_MODE,
            center: default_frequency(DEFAULT_MODE),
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
            params: BTreeMap::new(),
            station: Station::default(),
            open_panels: BTreeSet::new(),
            show_left: true,
            workspace: Workspace::Rx,
            ham_tab: String::new(),
            scan_tab: String::new(),
            dc_removal: true,
            iq_correction: false,
            bias_tee: false,
            ppm: 0.0,
            zoom: 1.0,
            spec_frac: 0.42,
            show_labels: true,
            whole_span: false,
            follow_calls: false,
            simple: true,
            tune_step: 0.0,
            start_on_launch: false,
            ui_scale: 1.0,
            codec_dir: String::new(),
            cleanup: CleanupBank::default(),
            cleanup_advanced: false,
            radio: onair_core::RadioSettings::default(),
            radio_presets: Vec::new(),
            sample_rate: None,
            second: crate::widgets::tuner::SecondForm::default(),
            dock: Default::default(),
            tour: Default::default(),
            prefs: crate::prefs::Prefs::default(),
        }
    }
}

impl Settings {
    /// Repair values that a hand-edited or old settings file may hold.
    pub fn sanitized(mut self) -> Self {
        let d = Settings::default();
        self.prefs = self.prefs.sanitized();
        // old files hold the old enum names ("FmBroadcast"); unknown ids
        // (a mode of a newer build) fall back to the default mode
        let mode = known_mode(self.mode);
        if mode.is_none() {
            self.center = f64::NAN;
        }
        self.mode = mode.unwrap_or(DEFAULT_MODE);
        self.source.test_mode = known_mode(self.source.test_mode).unwrap_or(self.mode);
        self.params.retain(|_, v| !v.is_empty());
        if let Some((lat, lon)) = self.station.position {
            self.station = self.station.clone().at(lat, lon);
        }
        if !self.station.altitude_m.is_finite() {
            self.station.altitude_m = 0.0;
        }
        if !FFT_SIZES.contains(&self.fft_size) {
            self.fft_size = d.fft_size;
        }
        if !self.center.is_finite() || self.center < 0.0 {
            self.center = default_frequency(self.mode);
        }
        if !self.offset.is_finite() {
            self.offset = 0.0;
        }
        if !self.volume.is_finite() {
            self.volume = d.volume;
        }
        self.volume = self.volume.clamp(0.0, 1.0);
        // a hand-edited bank: one entry per kind, each value in its range
        self.cleanup.profiles.truncate(AudioProfile::ALL.len());
        for p in AudioProfile::ALL {
            self.cleanup.set(p, self.cleanup.get(p));
        }
        if !self.gain_db.is_finite() {
            self.gain_db = d.gain_db;
        }
        self.gain_db = self.gain_db.clamp(0.0, 60.0);
        if !self.ppm.is_finite() {
            self.ppm = 0.0;
        }
        self.ppm = self.ppm.clamp(-1000.0, 1000.0);
        if !self.zoom.is_finite() {
            self.zoom = 1.0;
        }
        self.zoom = self.zoom.clamp(1.0, MAX_ZOOM);
        self.spec_frac = if self.spec_frac.is_finite() {
            self.spec_frac.clamp(0.15, 0.85)
        } else {
            0.42
        };
        if !TUNE_STEPS.contains(&self.tune_step) {
            self.tune_step = 0.0;
        }
        if !self.ui_scale.is_finite() {
            self.ui_scale = 1.0;
        }
        self.ui_scale = self.ui_scale.clamp(0.5, 3.0);
        self.sample_rate = self.sample_rate.filter(|r| r.is_finite() && *r > 0.0);
        self.radio.decimation = self.radio.decimation();
        self.radio.dbm_offset_db = self.radio.dbm_offset();
        self.second = self.second.sanitized();
        self.dock = self.dock.sanitized();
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

    /// The tuning step in Hz: the user's step, or the step of the mode.
    pub fn step(&self) -> f64 {
        if self.tune_step > 0.0 {
            self.tune_step
        } else {
            crate::format::tuning_step(self.mode)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_kinds() {
        let mut f = SourceForm::default();
        assert_eq!(f.to_kind(), Ok(SourceKind::TestSignal(ModeId("fm"))));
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
        f.kind = SourceType::Device;
        assert!(f.to_kind().is_err());
        f.device_driver = " hackrf ".into();
        f.device_args = "serial=925f".into();
        assert_eq!(
            f.to_kind(),
            Ok(SourceKind::Device {
                driver: "hackrf".into(),
                args: "serial=925f".into()
            })
        );
    }

    #[test]
    fn old_settings_without_usb_fields_load() {
        // a settings file written before the USB source existed
        let old = r#"{"source":{"kind":"RtlTcp","test_mode":"Ais","test_follows_mode":false,"file_path":"","file_rate":"","file_center":"","file_loop":true,"rtl_host":"10.0.0.2","rtl_port":1235},"mode":"Ais"}"#;
        let s: Settings = serde_json::from_str::<Settings>(old).unwrap().sanitized();
        assert_eq!(s.mode, ModeId("ais"));
        assert_eq!(s.source.test_mode, ModeId("ais"));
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
            mode: ModeId("ais"),
            offset: 25_000.0,
            params: BTreeMap::from([(
                "ais".to_owned(),
                BTreeMap::from([("k".to_owned(), "v".to_owned())]),
            )]),
            ..Settings::default()
        };
        let json = serde_json::to_string(&s).unwrap();
        let back: Settings = serde_json::from_str(&json).unwrap();
        assert_eq!(back, s);
        // missing fields take their defaults
        let partial: Settings = serde_json::from_str(r#"{"mode":"Adsb"}"#).unwrap();
        assert_eq!(partial.clone().sanitized().mode, ModeId("adsb"));
        assert_eq!(partial.fft_size, 2048);
        let new: Settings = serde_json::from_str(r#"{"mode":"pocsag"}"#).unwrap();
        assert_eq!(new.sanitized().mode, ModeId("pocsag"));
        // a mode this build does not have: the default mode at its frequency
        let unknown: Settings = serde_json::from_str(r#"{"mode":"dvbt9","center":5e6}"#).unwrap();
        let unknown = unknown.sanitized();
        assert_eq!(unknown.mode, DEFAULT_MODE);
        assert_eq!(unknown.center, 98e6);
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
        let t = Settings {
            ppm: f64::NAN,
            zoom: 500.0,
            tune_step: 7.0,
            ui_scale: 0.0,
            ..Settings::default()
        }
        .sanitized();
        assert_eq!(
            (t.ppm, t.zoom, t.tune_step, t.ui_scale),
            (0.0, MAX_ZOOM, 0.0, 0.5)
        );
        assert!(t.dc_removal && t.show_left);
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
