// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sample sources of RustyAirSDR: IQ recordings (raw, WAV, SigMF),
//! the rtl_tcp network client, RTL-SDR dongles on USB and the built-in test
//! signal, plus a writer for IQ recordings.
//!
//! Every source implements [`rusty_air_sdr_core::Source`]; [`open`] makes one from a
//! [`SourceKind`].

pub mod band_sim;
pub mod file;
pub mod format;
pub mod hints;
pub mod queue;
pub mod rtltcp;
pub mod rtlusb;
pub mod sigmf;
pub mod test_signal;
pub mod usbhost;
pub mod wav;
pub mod writer;

pub use band_sim::{BandSimSource, DEMO_SIGNALS, SimSignal, parse_signals};
pub use file::{Container, FileInfo, FileOptions, IqFileSource, probe};
pub use format::IqFormat;
pub use hints::NameHints;
pub use queue::{Cu8Converter, SampleQueue};
pub use rtltcp::{Greeting, RtlTcpConfig, RtlTcpSource};
pub use rtlusb::{RtlUsbConfig, RtlUsbSource, list_rtl_devices};
pub use test_signal::TestSignalSource;
pub use writer::{IqWriter, write_sigmf_meta};

use rusty_air_sdr_core::{Generator, ModeId, ModeInfo, Result, Source, SourceKind};

/// Makes the test-signal generator of a mode, with the mode's description
/// (the engine looks both up in `rusty_air_sdr_modes::registry`). An unknown mode or
/// a mode without a generator is an `Err`.
pub type MakeGenerator = dyn Fn(ModeId) -> Result<(Box<dyn Generator>, ModeInfo)>;

/// Opens the source that `kind` describes. `make_gen` makes the generator of
/// a mode for the test signal.
pub fn open(kind: &SourceKind, make_gen: &MakeGenerator) -> Result<Box<dyn Source>> {
    Ok(match kind {
        SourceKind::TestSignal(mode) => {
            let (generator, info) = make_gen(*mode)?;
            Box::new(TestSignalSource::new(generator, &info))
        }
        SourceKind::File {
            path,
            rate,
            center,
            looped,
        } => {
            let opts = FileOptions {
                rate: *rate,
                center: *center,
                format: None,
                looped: *looped,
            };
            Box::new(IqFileSource::open(path, &opts)?)
        }
        SourceKind::RtlTcp { host, port } => Box::new(RtlTcpSource::connect(host, *port)?),
        SourceKind::RtlUsb { index } => Box::new(RtlUsbSource::open(*index)?),
        SourceKind::Device { driver, .. } => {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "radio \"{driver}\" is opened by rusty-air-sdr-sdr, not rusty-air-sdr-source"
            )));
        }
    })
}
