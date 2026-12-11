//! Shared types and traits of RustyAirSDR.
//!
//! Every other crate depends on this one. Keep it small and stable: the
//! receivers, the sources, the engine and the UI talk only through these types.

pub mod codec;
mod conceal;
pub mod extend;
pub mod lock;
pub mod quality;
pub mod radio;
pub use radio::{
    CONVERTER_PRESETS, Converter, ConverterMode, ConverterPreset, DirectSampling, RadioSettings,
};

pub use num_complex::Complex32;

use serde::{Deserialize, Serialize};
use std::time::SystemTime;

mod mode_impls;

/// Hertz, as f64 (radio frequencies go past 2^32).
pub type Hz = f64;

/// The attribution line that the licence (GPL section 7(b), ADDITIONAL-TERMS.md)
/// requires in the Appropriate Legal Notices. Show it on the About screen.
pub const ATTRIBUTION: &str = "Based on OnAir by Kristijonas Adomaitis - https://on-air.dev";

/// The credit for the OnAir contributors that ADDITIONAL-TERMS.md (item 3) requires next to
/// [`ATTRIBUTION`]. It links to the upstream list on purpose: do not change it to the fork.
pub const CONTRIBUTORS_CREDIT: &str =
    "OnAir contributors: https://github.com/adswill/OnAir/blob/main/CONTRIBUTORS.md";

/// The name of this fork. It is a separate Rust fork of OnAir; it is not the upstream project.
pub const FORK_NAME: &str = "RustyAirSDR";
/// The home of this fork. Bug reports and releases go here, not to the upstream servers.
pub const FORK_URL: &str = "https://github.com/ruslanjan/RustyAirSDR";
/// Where users report bugs of this fork.
pub const ISSUES_URL: &str = "https://github.com/ruslanjan/RustyAirSDR/issues";
/// Where the releases of this fork are.
pub const RELEASES_URL: &str = "https://github.com/ruslanjan/RustyAirSDR/releases";
/// The Discord server of this fork: questions, and bug reports without a GitHub account.
pub const DISCORD_URL: &str = "https://discord.gg/yHdza54BAj";

/// Errors that sources and receivers return. No code may panic on bad input.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("bad format: {0}")]
    Format(String),
    #[error("not supported: {0}")]
    Unsupported(String),
    #[error("device error: {0}")]
    Device(String),
    #[error("end of stream")]
    EndOfStream,
}

pub type Result<T> = std::result::Result<T, Error>;

/// The groups of the mode list, in the order of the C++ app's mode browser
/// (the headings of `MODES.md`, `kGroupNames` in `app/ui/mode_table.cpp`).
/// Every [`ModeInfo::group`] is one of these.
pub const GROUPS: &[&str] = &[
    "TV",
    "Broadcast Radio",
    "Aircraft Datalinks",
    "Navaids & Radar",
    "Radar",
    "Drones & Light Aviation",
    "Maritime",
    "Navigation",
    "Mobile & Data Satellites",
    "CubeSats & Small Sats",
    "Rescue & Tracking",
    "Weather Sats - Low Rate",
    "Weather Sats - High Rate",
    "Weather & Sondes",
    "Science & Sensing",
    "Two-way Radio",
    "Cellular & Rail",
    "Pagers",
    "Smart Devices & RFID",
    "Mesh & LoRa",
    "Radio Control & Drones",
    "Wireless Networks",
    "Vehicles & Roads",
    "Amateur - Weak Signal",
    "Amateur - Text Modes",
    "Amateur - Images & Data",
    "Amateur - Voice & Packet",
    "HF Data",
    "HF Telegraph & FSK",
    "HF Monitoring",
    "Receivers & Analysers",
    "Meters",
    "Interference Hunting",
    "Plugins",
    "Kris custom modes",
    "Custom Modes",
];

/// The stable key of a mode, such as `"fm"`, `"ais"` or `"dvbt2"`: short,
/// lower case, never renamed (settings, JSON output and the CLI use it).
///
/// The table of modes is not here: it is `rusty_air_sdr_modes::registry`. Core only
/// knows the key, so a new mode never changes this crate.
///
/// Serde writes the key as a string. Reading interns the string (see
/// [`ModeId::intern`]), so a file with an unknown or old id still loads.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, PartialOrd, Ord)]
pub struct ModeId(pub &'static str);

/// Longest id that [`ModeId::intern`] keeps (longer text is cut).
const MAX_ID_LEN: usize = 64;
/// Most distinct ids that [`ModeId::intern`] leaks; more map to `"unknown"`.
const MAX_INTERNED: usize = 4096;

/// What the UI, the engine and the CLI know about a mode. Each mode module
/// writes one as a `const` (see `rusty_air_sdr_modes::ModeDef`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeInfo {
    pub id: ModeId,
    /// Short name for the mode list and the top bar ("FM", "ADS-B").
    pub name: &'static str,
    /// One of [`GROUPS`].
    pub group: &'static str,
    /// One line under the mode picker.
    pub blurb: &'static str,
    /// A typical tuning frequency, for the UI default and the test signal.
    pub default_frequency: Hz,
    /// The complex input rate the receiver wants; the engine resamples the
    /// channel to it and the generator makes samples at it.
    pub sample_rate: f64,
    /// The rate a radio is set to when the source can choose (rtl_tcp, USB).
    pub source_rate: f64,
    /// Width of the channel marker on the spectrum, Hz.
    pub bandwidth: Hz,
    /// Centre of the marker relative to the tuned frequency, Hz: 0 for most
    /// modes, +bandwidth/2 for USB, -bandwidth/2 for LSB.
    pub band_center: Hz,
    /// True when the receiver makes sound.
    pub audio: bool,
    /// Extra search words for the mode search box, space separated.
    pub keys: &'static str,
}

/// The type of a receiver setting, for the UI widget and for checking.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ParamKind {
    /// "true" or "false".
    Bool,
    Int {
        min: i64,
        max: i64,
    },
    Float {
        min: f64,
        max: f64,
    },
    /// One of these texts.
    Choice(Vec<String>),
    Text,
}

/// One receiver setting (a mode's own option: a filter width, a protocol
/// variant, a code). The value is always text; `kind` says how to edit it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Param {
    /// Stable key, for `Receiver::set_param` and the settings file.
    pub key: String,
    /// Label in the UI.
    pub label: String,
    /// Current value as text.
    pub value: String,
    pub kind: ParamKind,
}

/// One decoded item. The UI shows these in a table; the CLI prints them as JSON lines.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Decode {
    pub mode: ModeId,
    /// Wall-clock time of the decode.
    pub time: SystemTime,
    /// Short text for the table (one line).
    pub summary: String,
    /// Structured fields (key, value) for the detail view and JSON output.
    pub fields: Vec<(String, String)>,
    /// Optional position (latitude, longitude in degrees) for the map.
    pub position: Option<(f64, f64)>,
}

/// Receiver status that the UI shows (lock, level, SNR estimate).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RxStatus {
    /// The receiver decodes now: it has the synchronisation of its mode or a
    /// good frame came a short time ago. Not "a signal is there" and not
    /// "decoded once since the start" (see [`lock::LockHold`]).
    pub locked: bool,
    /// Signal level in dBFS (channel power).
    pub level_db: f32,
    /// SNR estimate in dB, if the receiver has one.
    pub snr_db: Option<f32>,
    /// Free text, for example "stereo" or "RDS: PS=RADIO 1".
    pub text: String,
    /// Count of good decodes since start.
    pub decodes: u64,
}

/// Mono audio, f32 in [-1, 1].
#[derive(Debug, Clone, Default)]
pub struct AudioBlock {
    pub rate: u32,
    /// Interleaved samples; `channels` is 1 or 2.
    pub channels: u16,
    pub samples: Vec<f32>,
}

/// A receiver turns complex baseband at `ModeInfo::sample_rate` (centred on
/// the wanted signal) into decodes, audio and status.
///
/// Rules (these fix bugs of the C++ app):
/// * `process` never blocks and never panics on any input (NaN, empty, huge).
/// * Output goes into the `RxOutput` that the caller gives; the receiver owns no
///   channel or lock, so the UI can never stall the receiver.
pub trait Receiver: Send {
    fn mode(&self) -> ModeId;
    /// Feed samples at the mode's `ModeInfo::sample_rate`.
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput);
    fn status(&self) -> RxStatus;
    /// True while the receiver decodes a voice call on its channel. A
    /// program that follows calls (whole-span decoding) reads it.
    fn voice_active(&self) -> bool {
        false
    }
    /// Forget the state (after a retune).
    fn reset(&mut self);
    /// The mode's own settings, with their current values. The engine reads
    /// them after building the receiver and after each `set_param`.
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    /// Change one setting (`key` from `params`). Refuse a bad value with an
    /// error; never panic.
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let _ = value;
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
    /// The radio's centre frequency and the channel offset: the channel is at
    /// `center + offset` Hz. Called after building and after each retune.
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let _ = (center, offset);
    }
    /// The user's station (position, call sign). Called after building and
    /// after each change. Use it in place of an own `position` setting.
    fn set_station(&mut self, station: &Station) {
        let _ = station;
    }
    /// The width of the stations this receiver can find by itself in a
    /// wide capture (FM broadcast: 200 kHz), or None. The engine then
    /// searches a recording for a station when the channel holds none
    /// (`station_search` of the engine).
    fn station_width(&self) -> Option<Hz> {
        None
    }
    /// The input ended (the end of a file that does not loop). Give the
    /// output that is still held back: the last partial frame, a summary, a
    /// partial image. Called once; the receiver is not used after it unless
    /// `reset` is called. Never panics.
    fn flush(&mut self) -> RxOutput {
        RxOutput::default()
    }
}

/// A receiver asks the engine to tune (set in [`RxOutput::retune`]): a trunked
/// system follows a voice grant, a satellite receiver corrects the Doppler
/// shift, a scanner steps. The engine moves the channel offset when the new
/// frequency is in the source's band, otherwise it retunes the source. A
/// source that cannot tune (a file) leaves the request with an error in the
/// snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum RetuneRequest {
    /// Put the channel on this absolute frequency, Hz.
    Channel(Hz),
    /// Retune the source's centre frequency, Hz (the offset stays).
    Center(Hz),
    /// Move the channel offset from the centre, Hz.
    Offset(Hz),
}

/// The user's station: where the receiver is and who operates it. The engine
/// gives it to each receiver (`Receiver::set_station`); the map, the
/// propagation tools and the ham log read it too.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Station {
    /// Call sign or name, upper case; may be empty.
    pub callsign: String,
    /// Latitude and longitude in degrees, or None when not known.
    pub position: Option<(f64, f64)>,
    /// Antenna height above mean sea level, metres.
    pub altitude_m: f64,
}

/// A picture from a receiver (a weather satellite image, a TV frame, SSTV).
#[derive(Clone, Default, PartialEq)]
pub struct ImageOut {
    /// Stable id: a new image with the same key replaces the old one.
    pub key: String,
    pub title: String,
    pub width: u32,
    pub height: u32,
    /// `width * height` pixels, 4 bytes each (R, G, B, A), row by row.
    pub rgba: Vec<u8>,
    /// True while the picture is still being received.
    pub partial: bool,
}

/// Running text (RTTY, CW, teletext, a terminal): appended to `channel`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct TextOut {
    /// Which text pane, for example "rx" or "page 100".
    pub channel: String,
    pub text: String,
}

/// A whole table (aircraft, services, stations). A new table with the same key
/// replaces the old one.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct TableOut {
    pub key: String,
    pub title: String,
    pub columns: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// What a receiver produced from one block.
#[derive(Debug, Default)]
pub struct RxOutput {
    pub decodes: Vec<Decode>,
    pub audio: Option<AudioBlock>,
    pub images: Vec<ImageOut>,
    pub text: Vec<TextOut>,
    pub tables: Vec<TableOut>,
    /// A request to tune (see [`RetuneRequest`]); the last one of a block wins.
    pub retune: Option<RetuneRequest>,
}

/// A test-signal generator: makes complex baseband at `ModeInfo::sample_rate`
/// that the matching receiver must decode. Used by the tests and by the
/// built-in "Test signal" source.
pub trait Generator: Send {
    fn mode(&self) -> ModeId;
    /// Fill `out` with the next samples. Loops forever.
    fn generate(&mut self, out: &mut [Complex32]);
}

/// Source description shown in the UI.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub enum SourceKind {
    /// Built-in test signal of a mode.
    TestSignal(ModeId),
    /// IQ recording on disk; the format comes from the extension or a SigMF file.
    File {
        path: String,
        rate: Option<f64>,
        center: Option<Hz>,
        looped: bool,
    },
    /// rtl_tcp server.
    RtlTcp { host: String, port: u16 },
    /// RTL-SDR on USB, opened directly (no rtl_tcp); `index` counts the
    /// RTL2832U dongles found, from 0.
    RtlUsb { index: u32 },
    /// Any other radio, opened by the `rusty-air-sdr-sdr` crate: `driver` is its key
    /// ("hackrf", "airspy", "spyserver", "kiwisdr"...), `args` is the text
    /// that the driver reads ("serial=..., host=..."; may be empty).
    Device { driver: String, args: String },
}

/// The settings that a source can change while it is open
/// ([`Source::controls`]). A false field means "not supported".
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct SourceControls {
    /// Antenna power (bias-tee), [`Source::set_bias_tee`].
    pub bias_tee: bool,
    /// Frequency correction in ppm, [`Source::set_ppm`].
    pub ppm: bool,
    /// The RTL-SDR settings of [`RadioSettings`]: direct sampling, RTL AGC
    /// and the model overrides ([`Source::apply_radio_settings`]).
    #[serde(default)]
    pub rtl: bool,
    /// Offset tuning (an RTL-SDR with an E4000 or FC00xx tuner).
    #[serde(default)]
    pub offset_tuning: bool,
    /// A switchable RF amplifier (HackRF amp, Airspy HF+ preamp), [`Source::set_amp`].
    #[serde(default)]
    pub amp: bool,
}

mod gain_stage;
pub use gain_stage::GainStage;

/// A source of complex samples.
pub trait Source: Send {
    fn sample_rate(&self) -> f64;
    fn center_frequency(&self) -> Hz;
    /// Ask for a new centre frequency. Return the frequency that is in use now.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz>;
    /// Ask for a gain in dB, or None for automatic gain.
    fn set_gain(&mut self, db: Option<f32>) -> Result<()>;
    /// Read the next samples into `out`. Return the count read (0 = no data now).
    /// Return Err(EndOfStream) at the end of a file that does not loop.
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize>;
    /// True when `read` follows real time by itself (radios). Files and test
    /// signals are paced by the engine.
    fn is_realtime(&self) -> bool;
    fn describe(&self) -> String;
    /// The settings this source can change while it is open. The default
    /// is none.
    fn controls(&self) -> SourceControls {
        SourceControls::default()
    }
    /// Turn the antenna power (bias-tee) on or off.
    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        let _ = on;
        Err(Error::Unsupported("antenna power".into()))
    }
    /// Switch the RF amplifier. Only the user's own toggle may call this:
    /// no automatic gain, scan or preset ever switches the amplifier.
    fn set_amp(&mut self, on: bool) -> Result<()> {
        let _ = on;
        Err(Error::Unsupported("RF amplifier".into()))
    }
    /// Set the frequency correction of the radio's clock, in ppm.
    fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        let _ = ppm;
        Err(Error::Unsupported("frequency correction".into()))
    }
    /// Apply the radio settings that the source has (direct sampling, RTL
    /// AGC, offset tuning ...). A source ignores the others; the default
    /// ignores all. The converter, decimation and dBm offset are the
    /// engine's.
    fn apply_radio_settings(&mut self, s: &RadioSettings) -> Result<()> {
        let _ = s;
        Ok(())
    }
    /// The sample rates the radio offers (empty: any, or not known).
    fn sample_rates(&self) -> Vec<f64> {
        Vec::new()
    }
    /// The gain stages of the radio that can be set one by one (LNA, mixer,
    /// VGA ...) with their values now. Empty: only the one gain of `set_gain`.
    fn gain_stages(&self) -> Vec<GainStage> {
        Vec::new()
    }
    /// Set one stage of `gain_stages` by its key. It ends automatic gain;
    /// the other stages keep their values.
    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        let _ = value;
        Err(Error::Unsupported(format!("gain stage {key}")))
    }
    /// Notes about the radio's state that the UI shows (a rate the radio
    /// cannot give, a frequency outside its range ...). Empty by default.
    fn notes(&self) -> Vec<String> {
        Vec::new()
    }
}

/// A sink of complex samples: a transmitter, or a file or network stream of
/// transmit samples. The `rusty-air-sdr-sdr` crate gives radios that can transmit;
/// the `rusty-air-sdr-tx` crate gives files and streams and drives them.
pub trait Sink: Send {
    fn sample_rate(&self) -> f64;
    fn center_frequency(&self) -> Hz;
    /// Ask for a new centre frequency. Return the frequency in use now.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz>;
    /// Ask for a transmit gain in dB.
    fn set_gain(&mut self, db: f32) -> Result<()>;
    /// Write the next samples. Return the count taken (0 = full now, try
    /// again later). Never blocks for long.
    fn write(&mut self, iq: &[Complex32]) -> Result<usize>;
    /// Send what is still buffered and stop transmitting.
    fn finish(&mut self) -> Result<()>;
    fn describe(&self) -> String;
}

#[cfg(test)]
mod tests;

/// One mode: what it is, and how to make its receiver and test signal.
/// Each mode crate exposes `pub const MODES: &[ModeDef]`; the registry in
/// `rusty-air-sdr-modes` lists the crates.
#[derive(Clone, Copy, Debug)]
pub struct ModeDef {
    pub info: ModeInfo,
    /// Makes a new receiver (complex input at `info.sample_rate`).
    pub receiver: fn() -> Box<dyn Receiver>,
    /// Makes the test-signal generator (output at `info.sample_rate`), if the
    /// mode has one.
    pub generator: Option<fn() -> Box<dyn Generator>>,
}
