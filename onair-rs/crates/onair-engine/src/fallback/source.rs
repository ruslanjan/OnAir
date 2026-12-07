// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SEAM: minimal sources (raw IQ files and the test signal) until
//! `onair-source` exists. rtl_tcp is not handled here.

use onair_core::{Complex32, Error, Generator, Hz, ModeId, Result, Source, SourceKind};
use std::fs::File;
use std::io::{BufReader, Read, Seek, SeekFrom};

pub fn open(
    kind: &SourceKind,
    make_gen: &dyn Fn(ModeId) -> Box<dyn Generator>,
) -> Result<Box<dyn Source>> {
    match kind {
        SourceKind::TestSignal(mode) => Ok(Box::new(TestSignal {
            mode: *mode,
            gen_: make_gen(*mode),
        })),
        SourceKind::File {
            path,
            rate,
            center,
            looped,
        } => {
            let rate = rate.filter(|r| r.is_finite() && *r > 0.0).ok_or_else(|| {
                Error::Format(format!("{path}: the sample rate is not known; give it"))
            })?;
            Ok(Box::new(IqFile::open(
                path,
                rate,
                center.unwrap_or(0.0),
                *looped,
            )?))
        }
        SourceKind::RtlTcp { host, port } => Err(Error::Unsupported(format!(
            "rtl_tcp {host}:{port}: not available in this build yet"
        ))),
    }
}

struct TestSignal {
    mode: ModeId,
    gen_: Box<dyn Generator>,
}

impl Source for TestSignal {
    fn sample_rate(&self) -> f64 {
        self.mode.sample_rate()
    }
    fn center_frequency(&self) -> Hz {
        self.mode.default_frequency()
    }
    fn set_center_frequency(&mut self, _f: Hz) -> Result<Hz> {
        Ok(self.center_frequency())
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.gen_.generate(out);
        Ok(out.len())
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        format!("Test signal ({})", self.mode.name())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Format {
    Cu8,
    Cs8,
    Ci16,
    Cf32,
}

impl Format {
    fn from_path(path: &str) -> Option<Format> {
        let ext = path.rsplit('.').next()?.to_ascii_lowercase();
        Some(match ext.as_str() {
            "cu8" | "u8" => Format::Cu8,
            "cs8" | "s8" | "ci8" => Format::Cs8,
            "ci16" | "cs16" | "s16" | "sc16" => Format::Ci16,
            "cf32" | "fc32" | "cfile" | "raw" => Format::Cf32,
            _ => return None,
        })
    }
    fn bytes(self) -> usize {
        match self {
            Format::Cu8 | Format::Cs8 => 2,
            Format::Ci16 => 4,
            Format::Cf32 => 8,
        }
    }
    fn decode(self, b: &[u8]) -> Complex32 {
        match self {
            Format::Cu8 => {
                Complex32::new((b[0] as f32 - 127.5) / 128.0, (b[1] as f32 - 127.5) / 128.0)
            }
            Format::Cs8 => Complex32::new(b[0] as i8 as f32 / 128.0, b[1] as i8 as f32 / 128.0),
            Format::Ci16 => Complex32::new(
                i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.0,
                i16::from_le_bytes([b[2], b[3]]) as f32 / 32768.0,
            ),
            Format::Cf32 => {
                let re = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                let im = f32::from_le_bytes([b[4], b[5], b[6], b[7]]);
                let ok = |v: f32| if v.is_finite() { v } else { 0.0 };
                Complex32::new(ok(re), ok(im))
            }
        }
    }
}

struct IqFile {
    path: String,
    reader: BufReader<File>,
    format: Format,
    rate: f64,
    center: Hz,
    looped: bool,
    bytes: Vec<u8>,
}

impl IqFile {
    fn open(path: &str, rate: f64, center: Hz, looped: bool) -> Result<IqFile> {
        let format = Format::from_path(path).ok_or_else(|| {
            Error::Format(format!(
                "{path}: unknown IQ format (use .cu8, .cs8, .ci16 or .cf32)"
            ))
        })?;
        let f = File::open(path).map_err(|e| Error::Format(format!("{path}: {e}")))?;
        Ok(IqFile {
            path: path.to_string(),
            reader: BufReader::with_capacity(1 << 20, f),
            format,
            rate,
            center,
            looped,
            bytes: Vec::new(),
        })
    }

    /// Fill `self.bytes` as far as possible; returns the bytes read.
    fn fill(&mut self, want: usize) -> Result<usize> {
        self.bytes.resize(want, 0);
        let mut got = 0;
        while got < want {
            match self.reader.read(&mut self.bytes[got..]) {
                Ok(0) => break,
                Ok(n) => got += n,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
                Err(e) => return Err(Error::Io(e)),
            }
        }
        Ok(got)
    }
}

impl Source for IqFile {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, _f: Hz) -> Result<Hz> {
        Ok(self.center)
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let bs = self.format.bytes();
        let mut got = self.fill(out.len() * bs)? / bs;
        if got == 0 && self.looped {
            self.reader.seek(SeekFrom::Start(0))?;
            got = self.fill(out.len() * bs)? / bs;
            if got == 0 {
                return Err(Error::EndOfStream); // empty file
            }
        }
        if got == 0 {
            return Err(Error::EndOfStream);
        }
        for (o, b) in out.iter_mut().zip(self.bytes.chunks_exact(bs)).take(got) {
            *o = self.format.decode(b);
        }
        Ok(got)
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        let name = std::path::Path::new(&self.path)
            .file_name()
            .map(|n| n.to_string_lossy().into_owned());
        format!("File {}", name.unwrap_or_else(|| self.path.clone()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_cu8_and_ends() {
        let dir = std::env::temp_dir().join(format!("onair-engine-src-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("t.cu8");
        std::fs::write(&p, [255u8, 0, 128, 128, 0, 255, 7]).unwrap();
        let kind = SourceKind::File {
            path: p.to_string_lossy().into_owned(),
            rate: Some(1000.0),
            center: None,
            looped: false,
        };
        let mut s = open(&kind, &|m| crate::fallback::rx::generator(m)).unwrap();
        let mut b = [Complex32::default(); 8];
        assert_eq!(s.read(&mut b).unwrap(), 3);
        assert!(b[0].re > 0.99 && b[0].im < -0.99);
        assert!(matches!(s.read(&mut b), Err(Error::EndOfStream)));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn unknown_rate_is_an_error() {
        let kind = SourceKind::File {
            path: "x.cu8".into(),
            rate: None,
            center: None,
            looped: false,
        };
        assert!(open(&kind, &|m| crate::fallback::rx::generator(m)).is_err());
    }
}
