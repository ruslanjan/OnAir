// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Recording of IQ samples to raw files (cu8, cs8, ci16, cu16, cf32), with an
//! optional SigMF meta file.

use crate::format::IqFormat;
use crate::sigmf;
use rusty_air_sdr_core::{Complex32, Hz, Result};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

/// Writes complex samples in one of the raw formats.
pub struct IqWriter<W: Write = BufWriter<File>> {
    out: W,
    format: IqFormat,
    buf: Vec<u8>,
    samples: u64,
}

impl IqWriter<BufWriter<File>> {
    /// Creates (or truncates) a raw IQ file.
    pub fn create(path: impl AsRef<Path>, format: IqFormat) -> Result<Self> {
        let f = File::create(path)?;
        Ok(IqWriter::new(BufWriter::with_capacity(1 << 20, f), format))
    }
}

impl<W: Write> IqWriter<W> {
    /// Writes into any byte sink.
    pub fn new(out: W, format: IqFormat) -> Self {
        IqWriter {
            out,
            format,
            buf: Vec::new(),
            samples: 0,
        }
    }

    pub fn format(&self) -> IqFormat {
        self.format
    }

    /// Samples written so far.
    pub fn samples_written(&self) -> u64 {
        self.samples
    }

    /// Appends samples. Values outside the format's range are clipped;
    /// NaN and infinities are written as 0.
    pub fn write(&mut self, samples: &[Complex32]) -> Result<()> {
        self.buf.clear();
        self.format.encode(samples, &mut self.buf);
        self.out.write_all(&self.buf)?;
        self.samples += samples.len() as u64;
        Ok(())
    }

    /// Flushes and returns the inner sink.
    pub fn finish(mut self) -> Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Writes a `.sigmf-meta` file for a recording whose data file is
/// `<base>.sigmf-data` (`meta_path` should end with `.sigmf-meta`).
pub fn write_sigmf_meta(
    meta_path: impl AsRef<Path>,
    format: IqFormat,
    rate: f64,
    center: Option<Hz>,
    description: Option<&str>,
) -> Result<()> {
    std::fs::write(
        meta_path,
        sigmf::meta_text(format, rate, center, description),
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clips_and_cleans() {
        let mut w = IqWriter::new(Vec::new(), IqFormat::Cs8);
        w.write(&[
            Complex32::new(2.0, -2.0),
            Complex32::new(f32::NAN, f32::INFINITY),
        ])
        .unwrap();
        assert_eq!(w.samples_written(), 2);
        let b = w.finish().unwrap();
        assert_eq!(b, vec![127u8, 128, 0, 0]);
        let mut w = IqWriter::new(Vec::new(), IqFormat::Cu8);
        w.write(&[Complex32::new(1.0, -1.0), Complex32::new(f32::NAN, 0.0)])
            .unwrap();
        assert_eq!(w.finish().unwrap(), vec![255u8, 0, 128, 128]);
    }
}
