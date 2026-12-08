// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sample sources of the OnAir Rust port: IQ recordings (raw, WAV, SigMF),
//! the rtl_tcp network client, RTL-SDR dongles on USB and the built-in test
//! signal, plus a writer for IQ recordings.
//!
//! Every source implements [`onair_core::Source`]; [`open`] makes one from a
//! [`SourceKind`].

pub mod file;
pub mod format;
pub mod hints;
pub mod queue;
pub mod rtltcp;
pub mod rtlusb;
pub mod sigmf;
pub mod test_signal;
pub mod wav;
pub mod writer;

pub use file::{Container, FileInfo, FileOptions, IqFileSource, probe};
pub use format::IqFormat;
pub use hints::NameHints;
pub use queue::{Cu8Converter, SampleQueue};
pub use rtltcp::{Greeting, RtlTcpConfig, RtlTcpSource};
pub use rtlusb::{RtlUsbConfig, RtlUsbSource, list_rtl_devices};
pub use test_signal::TestSignalSource;
pub use writer::{IqWriter, write_sigmf_meta};

use onair_core::{Generator, ModeId, Result, Source, SourceKind};

/// Opens the source that `kind` describes. `make_gen` makes the generator of
/// a mode for the test signal (the engine passes `onair_modes::generator`).
pub fn open(
    kind: &SourceKind,
    make_gen: &dyn Fn(ModeId) -> Box<dyn Generator>,
) -> Result<Box<dyn Source>> {
    Ok(match kind {
        SourceKind::TestSignal(mode) => {
            Box::new(TestSignalSource::new(make_gen(*mode), mode.sample_rate()))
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
    })
}
