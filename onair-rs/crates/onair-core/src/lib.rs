//! Shared types and traits of the OnAir Rust port.
//!
//! Every other crate depends on this one. Keep it small and stable: the
//! receivers, the sources, the engine and the UI talk only through these types.

pub mod codec;

pub use num_complex::Complex32;

use serde::{Deserialize, Serialize};
use std::time::SystemTime;

/// Hertz, as f64 (radio frequencies go past 2^32).
pub type Hz = f64;

/// The attribution line that the licence (GPL section 7(b), ADDITIONAL-TERMS.md)
/// requires in the Appropriate Legal Notices. Show it on the About screen.
pub const ATTRIBUTION: &str = "Based on OnAir by Kristijonas Adomaitis - https://on-air.dev";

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
/// The table of modes is not here: it is `onair_modes::registry`. Core only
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

impl ModeId {
    /// The key text.
    pub fn as_str(self) -> &'static str {
        self.0
    }

    /// The id with this key, for text read at run time (a settings file, a
    /// command line). Each distinct key is leaked once and reused, so the
    /// memory is bounded: at most 4096 keys of at most 64 bytes.
    pub fn intern(key: &str) -> ModeId {
        use std::collections::HashSet;
        use std::sync::{LazyLock, Mutex};
        static TABLE: LazyLock<Mutex<HashSet<&'static str>>> =
            LazyLock::new(|| Mutex::new(HashSet::new()));
        let mut end = key.len().min(MAX_ID_LEN);
        while !key.is_char_boundary(end) {
            end -= 1;
        }
        let key = &key[..end];
        let mut t = TABLE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(k) = t.get(key) {
            return ModeId(k);
        }
        if t.len() >= MAX_INTERNED {
            return ModeId("unknown");
        }
        let k: &'static str = Box::leak(key.to_owned().into_boxed_str());
        t.insert(k);
        ModeId(k)
    }
}

impl std::fmt::Display for ModeId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.pad(self.0)
    }
}

impl Serialize for ModeId {
    fn serialize<S: serde::Serializer>(&self, s: S) -> std::result::Result<S::Ok, S::Error> {
        s.serialize_str(self.0)
    }
}

impl<'de> Deserialize<'de> for ModeId {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> std::result::Result<Self, D::Error> {
        let s = std::borrow::Cow::<'de, str>::deserialize(d)?;
        Ok(ModeId::intern(&s))
    }
}

/// What the UI, the engine and the CLI know about a mode. Each mode module
/// writes one as a `const` (see `onair_modes::ModeDef`).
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

impl ModeInfo {
    /// The marker edges relative to the tuned frequency (low, high), Hz.
    pub fn band(&self) -> (Hz, Hz) {
        let half = self.bandwidth.abs() * 0.5;
        (self.band_center - half, self.band_center + half)
    }

    /// Step for click-to-tune: a power of ten near a tenth of the bandwidth.
    pub fn tuning_step(&self) -> Hz {
        let b = self.bandwidth.abs() / 10.0;
        if !b.is_finite() || b < 1.0 {
            return 1.0;
        }
        10f64.powi(b.log10().floor() as i32)
    }

    /// True when `query` (lower case words) matches the name, id, blurb, group
    /// or keys: every word must appear in one of them.
    pub fn matches(&self, query: &str) -> bool {
        let hay = format!(
            "{} {} {} {} {}",
            self.name, self.id.0, self.blurb, self.group, self.keys
        )
        .to_lowercase();
        query
            .to_lowercase()
            .split_whitespace()
            .all(|w| hay.contains(w))
    }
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

impl Param {
    pub fn new(key: &str, label: &str, value: impl ToString, kind: ParamKind) -> Param {
        Param {
            key: key.to_owned(),
            label: label.to_owned(),
            value: value.to_string(),
            kind,
        }
    }

    pub fn bool(key: &str, label: &str, value: bool) -> Param {
        Param::new(key, label, value, ParamKind::Bool)
    }

    pub fn int(key: &str, label: &str, value: i64, min: i64, max: i64) -> Param {
        Param::new(key, label, value, ParamKind::Int { min, max })
    }

    pub fn float(key: &str, label: &str, value: f64, min: f64, max: f64) -> Param {
        Param::new(key, label, value, ParamKind::Float { min, max })
    }

    pub fn choice(key: &str, label: &str, value: &str, options: &[&str]) -> Param {
        let options = options.iter().map(|s| (*s).to_owned()).collect();
        Param::new(key, label, value, ParamKind::Choice(options))
    }

    pub fn text(key: &str, label: &str, value: &str) -> Param {
        Param::new(key, label, value, ParamKind::Text)
    }
}

impl ParamKind {
    /// Check a value; an error says why it is refused.
    pub fn check(&self, value: &str) -> Result<()> {
        let bad = |why: &str| Err(Error::Format(format!("\"{value}\": {why}")));
        match self {
            ParamKind::Bool if value == "true" || value == "false" => Ok(()),
            ParamKind::Bool => bad("not true or false"),
            ParamKind::Int { min, max } => match value.trim().parse::<i64>() {
                Ok(v) if (*min..=*max).contains(&v) => Ok(()),
                Ok(_) => bad(&format!("not in {min}..={max}")),
                Err(_) => bad("not a whole number"),
            },
            ParamKind::Float { min, max } => match value.trim().parse::<f64>() {
                Ok(v) if v.is_finite() && v >= *min && v <= *max => Ok(()),
                Ok(_) => bad(&format!("not in {min}..={max}")),
                Err(_) => bad("not a number"),
            },
            ParamKind::Choice(c) if c.iter().any(|o| o == value) => Ok(()),
            ParamKind::Choice(_) => bad("not one of the choices"),
            ParamKind::Text => Ok(()),
        }
    }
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

impl Decode {
    pub fn new(mode: ModeId, summary: impl Into<String>) -> Self {
        Decode {
            mode,
            time: SystemTime::now(),
            summary: summary.into(),
            fields: Vec::new(),
            position: None,
        }
    }

    pub fn field(mut self, k: impl Into<String>, v: impl ToString) -> Self {
        self.fields.push((k.into(), v.to_string()));
        self
    }

    pub fn at(mut self, lat: f64, lon: f64) -> Self {
        if lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 {
            self.position = Some((lat, lon));
        }
        self
    }
}

/// Receiver status that the UI shows (lock, level, SNR estimate).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RxStatus {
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

impl Station {
    /// Set the position; refuse (None) a position out of range or NaN.
    pub fn at(mut self, lat: f64, lon: f64) -> Self {
        self.position =
            (lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0)
                .then_some((lat, lon));
        self
    }

    /// The 6-character Maidenhead locator of the position ("KO24pq").
    pub fn locator(&self) -> Option<String> {
        let (lat, lon) = self.position?;
        let lon = (lon + 180.0).clamp(0.0, 359.999_999);
        let lat = (lat + 90.0).clamp(0.0, 179.999_999);
        let f = |v: f64, base: u8| char::from(base + v as u8);
        let mut s = String::with_capacity(6);
        s.push(f(lon / 20.0, b'A'));
        s.push(f(lat / 10.0, b'A'));
        s.push(f((lon % 20.0) / 2.0, b'0'));
        s.push(f(lat % 10.0, b'0'));
        s.push(f((lon % 2.0) * 12.0, b'a'));
        s.push(f((lat % 1.0) * 24.0, b'a'));
        Some(s)
    }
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

impl std::fmt::Debug for ImageOut {
    /// Without the pixels (they would fill a log).
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ImageOut")
            .field("key", &self.key)
            .field("title", &self.title)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("rgba_bytes", &self.rgba.len())
            .field("partial", &self.partial)
            .finish()
    }
}

impl ImageOut {
    /// True when `rgba` holds exactly `width * height` pixels (and is not empty).
    pub fn is_valid(&self) -> bool {
        let n = u64::from(self.width) * u64::from(self.height) * 4;
        n > 0 && self.rgba.len() as u64 == n
    }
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

impl RxOutput {
    pub fn clear(&mut self) {
        self.decodes.clear();
        self.audio = None;
        self.images.clear();
        self.text.clear();
        self.tables.clear();
        self.retune = None;
    }

    /// True when the block gave nothing.
    pub fn is_empty(&self) -> bool {
        self.decodes.is_empty()
            && self.audio.is_none()
            && self.images.is_empty()
            && self.text.is_empty()
            && self.tables.is_empty()
            && self.retune.is_none()
    }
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
    /// Any other radio, opened by the `onair-sdr` crate: `driver` is its key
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
}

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
    /// Set the frequency correction of the radio's clock, in ppm.
    fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        let _ = ppm;
        Err(Error::Unsupported("frequency correction".into()))
    }
}

/// A sink of complex samples: a transmitter, or a file or network stream of
/// transmit samples. The `onair-sdr` crate gives radios that can transmit;
/// the `onair-tx` crate gives files and streams and drives them.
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
mod tests {
    use super::*;

    #[test]
    fn mode_id_serde_and_intern() {
        let id = ModeId("ais");
        assert_eq!(serde_json::to_string(&id).unwrap(), "\"ais\"");
        let back: ModeId = serde_json::from_str("\"ais\"").unwrap();
        assert_eq!(back, id);
        // unknown ids load, and the same text gives the same pointer
        let a: ModeId = serde_json::from_str("\"no-such-mode\"").unwrap();
        let b = ModeId::intern("no-such-mode");
        assert_eq!(a, b);
        assert!(std::ptr::eq(a.0, b.0));
        let long = "é".repeat(100);
        assert!(ModeId::intern(&long).0.len() <= 64);
        assert!(serde_json::from_str::<ModeId>("5").is_err());
    }

    #[test]
    fn info_helpers_and_params() {
        let mut i = ModeInfo {
            id: ModeId("usb"),
            name: "USB",
            group: "Receivers & Analysers",
            blurb: "Upper sideband",
            default_frequency: 14.2e6,
            sample_rate: 48e3,
            source_rate: 2.4e6,
            bandwidth: 2800.0,
            band_center: 1400.0,
            audio: true,
            keys: "ssb voice",
        };
        assert_eq!(i.band(), (0.0, 2800.0));
        assert_eq!(i.tuning_step(), 100.0);
        assert!(i.matches("SSB upper"));
        assert!(!i.matches("ssb lower"));
        i.bandwidth = 200e3;
        assert_eq!(i.tuning_step(), 10_000.0);
        i.bandwidth = f64::NAN;
        assert_eq!(i.tuning_step(), 1.0);
        assert!(GROUPS.contains(&i.group));
        assert_eq!(GROUPS.len(), 36);

        assert!(ParamKind::Bool.check("true").is_ok());
        assert!(ParamKind::Bool.check("yes").is_err());
        let k = ParamKind::Int { min: 1, max: 5 };
        assert!(k.check("3").is_ok() && k.check("9").is_err() && k.check("x").is_err());
        let k = ParamKind::Float { min: 0.0, max: 1.0 };
        assert!(k.check("0.5").is_ok() && k.check("NaN").is_err());
        let p = Param::choice("baud", "Baud", "1200", &["512", "1200"]);
        assert!(p.kind.check("512").is_ok() && p.kind.check("9600").is_err());

        let img = ImageOut {
            width: 2,
            height: 1,
            rgba: vec![0; 8],
            ..ImageOut::default()
        };
        assert!(img.is_valid());
        assert!(!ImageOut::default().is_valid());
    }

    #[test]
    fn station_and_output() {
        let s = Station::default().at(54.6872, 25.2797);
        assert_eq!(s.locator().as_deref(), Some("KO24pq"));
        assert_eq!(Station::default().at(91.0, 0.0).position, None);
        assert_eq!(Station::default().at(f64::NAN, 0.0).locator(), None);
        let s = Station::default().at(-90.0, -180.0);
        assert_eq!(s.locator().as_deref(), Some("AA00aa"));
        let s = Station::default().at(90.0, 180.0);
        assert_eq!(s.locator().as_deref(), Some("RR99xx"));

        let mut o = RxOutput::default();
        assert!(o.is_empty());
        o.retune = Some(RetuneRequest::Channel(145.8e6));
        assert!(!o.is_empty());
        o.clear();
        assert!(o.is_empty());
    }
}

/// One mode: what it is, and how to make its receiver and test signal.
/// Each mode crate exposes `pub const MODES: &[ModeDef]`; the registry in
/// `onair-modes` lists the crates.
#[derive(Clone, Copy, Debug)]
pub struct ModeDef {
    pub info: ModeInfo,
    /// Makes a new receiver (complex input at `info.sample_rate`).
    pub receiver: fn() -> Box<dyn Receiver>,
    /// Makes the test-signal generator (output at `info.sample_rate`), if the
    /// mode has one.
    pub generator: Option<fn() -> Box<dyn Generator>>,
}
