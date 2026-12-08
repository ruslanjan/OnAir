//! Shared types and traits of the OnAir Rust port.
//!
//! Every other crate depends on this one. Keep it small and stable: the
//! receivers, the sources, the engine and the UI talk only through these types.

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

/// The receive modes of the port. Add a value here when you add a receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ModeId {
    /// Wideband FM broadcast (mono, stereo, RDS).
    FmBroadcast,
    /// Narrowband FM voice.
    Nfm,
    /// AM voice / broadcast.
    Am,
    /// Upper sideband.
    Usb,
    /// Lower sideband.
    Lsb,
    /// AIS (ships), 161.975 / 162.025 MHz, GMSK 9600 baud.
    Ais,
    /// ADS-B / Mode S, 1090 MHz, PPM 1 Mbit/s.
    Adsb,
    /// POCSAG pagers, 2FSK 512/1200/2400 baud.
    Pocsag,
    /// ACARS, AM-MSK 2400 baud.
    Acars,
    /// APRS / AX.25 packet, AFSK 1200 baud on NFM.
    Aprs,
}

impl ModeId {
    pub const ALL: [ModeId; 10] = [
        ModeId::FmBroadcast,
        ModeId::Nfm,
        ModeId::Am,
        ModeId::Usb,
        ModeId::Lsb,
        ModeId::Ais,
        ModeId::Adsb,
        ModeId::Pocsag,
        ModeId::Acars,
        ModeId::Aprs,
    ];

    pub fn name(self) -> &'static str {
        match self {
            ModeId::FmBroadcast => "FM broadcast",
            ModeId::Nfm => "NFM",
            ModeId::Am => "AM",
            ModeId::Usb => "USB",
            ModeId::Lsb => "LSB",
            ModeId::Ais => "AIS",
            ModeId::Adsb => "ADS-B",
            ModeId::Pocsag => "POCSAG",
            ModeId::Acars => "ACARS",
            ModeId::Aprs => "APRS",
        }
    }

    /// A typical tuning frequency, for the UI default.
    pub fn default_frequency(self) -> Hz {
        match self {
            ModeId::FmBroadcast => 98.0e6,
            ModeId::Nfm => 145.5e6,
            ModeId::Am => 1.0e6,
            ModeId::Usb => 14.2e6,
            ModeId::Lsb => 7.1e6,
            ModeId::Ais => 162.0e6,
            ModeId::Adsb => 1090.0e6,
            ModeId::Pocsag => 466.075e6,
            ModeId::Acars => 131.55e6,
            ModeId::Aprs => 144.39e6,
        }
    }

    /// The input sample rate (complex samples per second) that the receiver
    /// wants. The engine resamples the source to this rate.
    pub fn sample_rate(self) -> f64 {
        match self {
            ModeId::FmBroadcast => 240_000.0,
            ModeId::Nfm | ModeId::Aprs => 48_000.0,
            ModeId::Am | ModeId::Usb | ModeId::Lsb => 48_000.0,
            ModeId::Ais => 96_000.0,
            ModeId::Adsb => 2_000_000.0,
            ModeId::Pocsag => 48_000.0,
            ModeId::Acars => 48_000.0,
        }
    }

    /// The default source rate for this mode when the source can choose.
    pub fn source_rate(self) -> f64 {
        match self {
            ModeId::Adsb => 2_000_000.0,
            _ => 2_400_000.0,
        }
    }

    /// True when the mode makes sound.
    pub fn has_audio(self) -> bool {
        matches!(
            self,
            ModeId::FmBroadcast | ModeId::Nfm | ModeId::Am | ModeId::Usb | ModeId::Lsb
        )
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

/// A receiver turns complex baseband at `ModeId::sample_rate()` (centred on
/// the wanted signal) into decodes, audio and status.
///
/// Rules (these fix bugs of the C++ app):
/// * `process` never blocks and never panics on any input (NaN, empty, huge).
/// * Output goes into the `RxOutput` that the caller gives; the receiver owns no
///   channel or lock, so the UI can never stall the receiver.
pub trait Receiver: Send {
    fn mode(&self) -> ModeId;
    /// Feed samples at `mode().sample_rate()`.
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput);
    fn status(&self) -> RxStatus;
    /// Forget the state (after a retune).
    fn reset(&mut self);
}

/// What a receiver produced from one block.
#[derive(Debug, Default)]
pub struct RxOutput {
    pub decodes: Vec<Decode>,
    pub audio: Option<AudioBlock>,
}

impl RxOutput {
    pub fn clear(&mut self) {
        self.decodes.clear();
        self.audio = None;
    }
}

/// A test-signal generator: makes complex baseband at `mode.sample_rate()`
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
}
