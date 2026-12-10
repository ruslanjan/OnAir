// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Playback of IQ recordings: raw files (cu8, cs8, ci16, cu16, cf32), two
//! channel WAV and SigMF.

use crate::format::IqFormat;
use crate::{hints, sigmf, wav};
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Source};
use std::fs::File;
use std::io::{BufReader, ErrorKind, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

/// Size of the read buffer (large reads: a fast recording is many MB/s).
const BUF_BYTES: usize = 1 << 20;

/// How to open a recording. `None` fields come from the file (header, SigMF
/// meta or file name); a `Some` field overrides the file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FileOptions {
    pub rate: Option<f64>,
    pub center: Option<Hz>,
    pub format: Option<IqFormat>,
    /// Start again at the beginning after the last sample.
    pub looped: bool,
}

/// The container a recording came in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Container {
    Raw,
    Wav,
    Sigmf,
}

/// What was found out about a recording.
#[derive(Debug, Clone, PartialEq)]
pub struct FileInfo {
    /// The file that holds the samples.
    pub data_path: PathBuf,
    pub container: Container,
    pub format: IqFormat,
    pub rate: f64,
    /// Centre frequency, 0 when unknown.
    pub center: Hz,
    /// File offset of the first sample.
    pub data_offset: u64,
    /// File offset after the last sample (None: until the end of the file).
    pub data_end: Option<u64>,
    /// SigMF description, if any.
    pub description: Option<String>,
}

impl FileInfo {
    /// Number of whole samples, when the file size is known.
    pub fn total_samples(&self) -> Option<u64> {
        let end = match self.data_end {
            Some(e) => e,
            None => std::fs::metadata(&self.data_path).ok()?.len(),
        };
        Some(end.saturating_sub(self.data_offset) / self.format.bytes_per_sample() as u64)
    }
}

fn ext_lower(p: &Path) -> String {
    p.extension()
        .and_then(|e| e.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase()
}

/// Finds format, rate, centre frequency and data range of a recording
/// without reading its samples.
pub fn probe(path: &Path, opts: &FileOptions) -> Result<FileInfo> {
    let name_hints = hints::parse_path(path);
    let mut info = if sigmf::is_sigmf_path(path) {
        probe_sigmf(path)?
    } else {
        let ext = ext_lower(path);
        // a WAV, or a WAV under another name (but never sniff a file whose extension names a raw format)
        let sniff = IqFormat::from_extension(&ext).is_none() && opts.format.is_none() && {
            let mut head = [0u8; 12];
            File::open(path)
                .and_then(|mut f| f.read_exact(&mut head))
                .is_ok()
                && wav::has_wav_magic(&head)
        };
        if ext == "wav" || sniff {
            probe_wav(path)?
        } else {
            let format = opts.format.or(name_hints.format).ok_or_else(|| {
                Error::Unsupported(format!(
                    "the format of {} is not known from its extension (use .cu8, .cs8, .cs16/.ci16, .cu16, .cf32/.fc32, .wav or .sigmf-meta)",
                    path.display()
                ))
            })?;
            if !path.is_file() {
                return Err(Error::Io(std::io::Error::new(
                    ErrorKind::NotFound,
                    format!("{} not found", path.display()),
                )));
            }
            FileInfo {
                data_path: path.to_path_buf(),
                container: Container::Raw,
                format,
                rate: 0.0,
                center: 0.0,
                data_offset: 0,
                data_end: None,
                description: None,
            }
        }
    };
    if let Some(f) = opts.format
        && info.container == Container::Raw
    {
        info.format = f;
    }
    // rate: the caller's, else the file's own, else the name's
    if let Some(r) = opts.rate {
        info.rate = r;
    } else if info.rate <= 0.0 {
        info.rate = name_hints.rate.unwrap_or(0.0);
    }
    if !(info.rate.is_finite() && info.rate > 0.0) {
        return Err(Error::Format(format!(
            "the sample rate of {} is not known: give it, or put it in the name (for example _2.4Msps_)",
            path.display()
        )));
    }
    if let Some(c) = opts.center {
        info.center = c;
    } else if info.center <= 0.0 {
        info.center = name_hints.center.unwrap_or(0.0);
    }
    if !info.center.is_finite() {
        info.center = 0.0;
    }
    Ok(info)
}

fn probe_wav(path: &Path) -> Result<FileInfo> {
    let mut f = File::open(path)?;
    let size = f.metadata()?.len();
    let w = wav::parse(&mut f, size)?;
    Ok(FileInfo {
        data_path: path.to_path_buf(),
        container: Container::Wav,
        format: w.format,
        rate: w.rate,
        center: w.center.unwrap_or(0.0),
        data_offset: w.data_offset,
        data_end: w.data_end,
        description: None,
    })
}

fn probe_sigmf(path: &Path) -> Result<FileInfo> {
    let (meta_path, data_given) = sigmf::pair_of(path);
    let text = std::fs::read_to_string(&meta_path).map_err(|e| {
        Error::Io(std::io::Error::new(
            e.kind(),
            format!("cannot read {}: {e}", meta_path.display()),
        ))
    })?;
    let m = sigmf::parse_meta(&text)?;
    let data_path = match data_given {
        Some(d) => d,
        None => sigmf::find_data(&meta_path, &m)?,
    };
    let size = std::fs::metadata(&data_path)?.len();
    let bps = m.format.bytes_per_sample() as u64;
    let offset = m
        .sample_start
        .checked_mul(bps)
        .and_then(|s| s.checked_add(m.header_bytes));
    let offset = match offset {
        Some(o) if o <= size => o,
        _ => {
            return Err(Error::Format(
                "SigMF sample_start is past the end of the data file".into(),
            ));
        }
    };
    let data_end = (m.trailing_bytes > 0 && m.trailing_bytes < size)
        .then(|| (size - m.trailing_bytes).max(offset));
    Ok(FileInfo {
        data_path,
        container: Container::Sigmf,
        format: m.format,
        rate: m.rate.unwrap_or(0.0),
        center: m.center.unwrap_or(0.0),
        data_offset: offset,
        data_end,
        description: m.description,
    })
}

/// Plays an IQ recording. The engine paces it (`is_realtime()` is false).
pub struct IqFileSource {
    info: FileInfo,
    looped: bool,
    reader: BufReader<File>,
    /// Absolute file position of the next byte that `reader` gives.
    pos: u64,
    /// Bytes read but not yet converted; `raw[..carry]` is part of a sample.
    raw: Vec<u8>,
    carry: usize,
}

impl IqFileSource {
    /// Opens a recording (any supported container). For a SigMF recording
    /// `path` may name either the `.sigmf-meta` or the `.sigmf-data` file.
    pub fn open(path: impl AsRef<Path>, opts: &FileOptions) -> Result<Self> {
        let info = probe(path.as_ref(), opts)?;
        Self::from_info(info, opts.looped)
    }

    /// Opens a recording that `probe` described.
    pub fn from_info(info: FileInfo, looped: bool) -> Result<Self> {
        let file = File::open(&info.data_path)?;
        let mut reader = BufReader::with_capacity(BUF_BYTES, file);
        reader.seek(SeekFrom::Start(info.data_offset))?;
        log::info!(
            "IQ file {}: {}, {} sps, centre {} Hz",
            info.data_path.display(),
            info.format,
            info.rate,
            info.center
        );
        Ok(IqFileSource {
            pos: info.data_offset,
            info,
            looped,
            reader,
            raw: Vec::new(),
            carry: 0,
        })
    }

    pub fn info(&self) -> &FileInfo {
        &self.info
    }

    pub fn set_looped(&mut self, looped: bool) {
        self.looped = looped;
    }

    /// Goes back to the first sample.
    pub fn rewind(&mut self) -> Result<()> {
        self.reader.seek(SeekFrom::Start(self.info.data_offset))?;
        self.pos = self.info.data_offset;
        self.carry = 0;
        Ok(())
    }

    /// Fills `raw[have..want]` from the file, up to the end of the data.
    /// Returns the new fill level and whether the end was reached.
    fn fill(&mut self, mut have: usize, want: usize) -> Result<(usize, bool)> {
        while have < want {
            let room = want - have;
            let room = match self.info.data_end {
                Some(end) => {
                    room.min(usize::try_from(end.saturating_sub(self.pos)).unwrap_or(usize::MAX))
                }
                None => room,
            };
            if room == 0 {
                return Ok((have, true));
            }
            match self.reader.read(&mut self.raw[have..have + room]) {
                Ok(0) => return Ok((have, true)),
                Ok(n) => {
                    have += n;
                    self.pos += n as u64;
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
        Ok((have, false))
    }

    /// Reads at most one buffer of samples; at the end of a looped file it
    /// starts again from the first sample.
    fn read_some(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let bps = self.info.format.bytes_per_sample();
        let want = out.len().saturating_mul(bps).min(BUF_BYTES.max(bps));
        if self.raw.len() < want {
            self.raw.resize(want, 0);
        }
        let mut have = self.carry;
        let mut wrapped = false;
        loop {
            // (when no whole sample came, the end of the data was reached)
            let (got, _end) = self.fill(have, want)?;
            have = got;
            let n = have / bps;
            if n > 0 {
                self.info.format.decode(&self.raw[..n * bps], &mut out[..n]);
                let rest = have - n * bps;
                self.raw.copy_within(n * bps..have, 0);
                self.carry = rest;
                return Ok(n);
            }
            // the end: a part of a sample left over is dropped
            self.carry = 0;
            if !self.looped {
                return Err(Error::EndOfStream);
            }
            if wrapped {
                return Err(Error::Format(format!(
                    "{} holds no complete sample",
                    self.info.data_path.display()
                )));
            }
            self.rewind()?;
            have = 0;
            wrapped = true;
        }
    }
}

impl Source for IqFileSource {
    fn sample_rate(&self) -> f64 {
        self.info.rate
    }

    fn center_frequency(&self) -> Hz {
        self.info.center
    }

    /// A recording cannot be retuned: the frequency stays the file's.
    fn set_center_frequency(&mut self, _f: Hz) -> Result<Hz> {
        Ok(self.info.center)
    }

    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }

    /// Fills `out` (across the wrap of a looped file); at the end of a file
    /// that does not loop it returns the samples that were left, then
    /// `Err(EndOfStream)`.
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let mut total = 0;
        while total < out.len() {
            match self.read_some(&mut out[total..]) {
                Ok(n) => total += n,
                Err(Error::EndOfStream) if total > 0 => break,
                Err(e) => return Err(e),
            }
        }
        Ok(total)
    }

    fn is_realtime(&self) -> bool {
        false
    }

    fn describe(&self) -> String {
        let name = self
            .info
            .data_path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let mut s = format!(
            "{name} ({}, {:.6} Msps",
            self.info.format,
            self.info.rate / 1e6
        );
        if self.info.center > 0.0 {
            s += &format!(", {:.6} MHz", self.info.center / 1e6);
        }
        if self.looped {
            s += ", looped";
        }
        s.push(')');
        s
    }
}
