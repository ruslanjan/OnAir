// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! X-Midas BLUE files (type 1000 and 2000): read as a source and write as a
//! sink. Port of `core/src/source/bluefile.cpp`.
//!
//! Driver key `bluefile`. Source arguments:
//!
//! - `path=<file>` (necessary),
//! - `loop=on` to start again at the end (default off: the end of the file
//!   is `EndOfStream`),
//! - `freq=<Hz>` when the file has no RF frequency keyword.
//!
//! Sink arguments: `path=<file>`, `kind=B|I|L|F|D` (default `F`),
//! `big=on` (IEEE byte order), `freq=<Hz>`, `description=<text>`.
//!
//! The header is 512 bytes. `EEEI` is little-endian and `IEEE` is
//! big-endian. Detached headers are not supported.

use crate::args::Args;
use onair_core::{Complex32, Error, Hz, Result, Sink, Source};
use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

/// The data of a BLUE header and its extended header.
#[derive(Debug, Clone, PartialEq)]
pub struct Info {
    /// IEEE (big-endian) header.
    pub head_big: bool,
    /// IEEE (big-endian) data.
    pub data_big: bool,
    /// 1000 or 2000.
    pub file_type: i32,
    /// `S` scalar or `C` complex.
    pub spa: u8,
    /// `B I L X` (signed 8/16/32/64 bit), `O` (unsigned 8 bit), `F D` (float 32/64).
    pub kind: u8,
    pub complex: bool,
    pub bytes_per_scalar: usize,
    /// Bytes from the start of the file.
    pub data_start: u64,
    /// Usable bytes (limited to the file).
    pub data_bytes: u64,
    /// Atoms: complex samples, or real samples.
    pub samples: u64,
    /// The header gives more data than the file holds.
    pub truncated: bool,
    /// data_size was 0 or not usable: the size is the rest of the file.
    pub size_from_file: bool,
    pub xstart: f64,
    pub xdelta: f64,
    pub xunits: i32,
    /// Type 2000: points in one frame.
    pub subsize: i32,
    /// Seconds since 1950-01-01.
    pub timecode: f64,
    /// Hz; 0 when it is not known.
    pub sample_rate: f64,
    /// Hz from an RF frequency keyword; 0 when not given.
    pub center_hz: f64,
    pub description: String,
    /// The extended header keywords, values as text.
    pub keywords: Vec<(String, String)>,
}

impl Info {
    /// The format letters, as "CF".
    pub fn format(&self) -> String {
        format!("{}{}", self.spa as char, self.kind as char)
    }
    /// Bytes in one atom.
    pub fn atom_bytes(&self) -> usize {
        self.bytes_per_scalar * if self.complex { 2 } else { 1 }
    }
}

fn get_u(p: &[u8], big: bool) -> u64 {
    let n = p.len();
    let mut v = 0u64;
    for i in 0..n {
        v |= (p[if big { n - 1 - i } else { i }] as u64) << (8 * i);
    }
    v
}

fn put_u(p: &mut [u8], v: u64, big: bool) {
    let n = p.len();
    for i in 0..n {
        p[if big { n - 1 - i } else { i }] = (v >> (8 * i)) as u8;
    }
}

fn get_f64(p: &[u8], big: bool) -> f64 {
    f64::from_bits(get_u(&p[..8], big))
}

fn get_f32(p: &[u8], big: bool) -> f32 {
    f32::from_bits(get_u(&p[..4], big) as u32)
}

fn ok_double(d: f64) -> bool {
    d.is_finite() && (0.0..9.0e15).contains(&d)
}

fn trim_text(p: &[u8]) -> String {
    let e = p.iter().position(|&c| c == 0).unwrap_or(p.len());
    let s = String::from_utf8_lossy(&p[..e]);
    s.trim_end_matches([' ', '\r', '\n']).to_owned()
}

/// A number as the C++ `%.12g` gives it, for the usual values.
fn num_text(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e12 {
        format!("{}", v as i64)
    } else {
        let s = format!("{v:.12e}");
        let x: f64 = s.parse().unwrap_or(v);
        format!("{x}")
    }
}

fn kw_number(t: u8, p: &[u8], big: bool) -> Option<f64> {
    let need = match t {
        b'B' | b'O' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        b'X' | b'D' => 8,
        _ => return None,
    };
    if p.len() < need {
        return None;
    }
    Some(match t {
        b'B' => p[0] as i8 as f64,
        b'O' => p[0] as f64,
        b'I' => get_u(&p[..2], big) as u16 as i16 as f64,
        b'L' => get_u(&p[..4], big) as u32 as i32 as f64,
        b'X' => get_u(&p[..8], big) as i64 as f64,
        b'F' => get_f32(p, big) as f64,
        _ => get_f64(p, big),
    })
}

fn parse_keywords(e: &[u8], big: bool) -> Vec<(String, String)> {
    let n = e.len();
    let mut out = Vec::new();
    let mut o = 0usize;
    let mut guard = 0;
    while o + 8 <= n && guard < 100_000 {
        guard += 1;
        let lkey = get_u(&e[o..o + 4], big) as usize;
        let lextra = get_u(&e[o + 4..o + 6], big) as u16 as i16 as i64;
        let ltag = e[o + 6] as i8 as i64;
        let typ = e[o + 7];
        if lkey < 8 || lkey > n - o {
            break; // a damaged record: stop, keep what was read
        }
        let vlen = lkey as i64 - lextra;
        if lextra < 8 || vlen < 0 || ltag < 0 || 8 + vlen + ltag > lkey as i64 {
            o += lkey;
            continue;
        }
        let (vlen, ltag) = (vlen as usize, ltag as usize);
        let value = &e[o + 8..o + 8 + vlen];
        let tag = trim_text(&e[o + 8 + vlen..o + 8 + vlen + ltag]);
        let val = if typ == b'A' {
            trim_text(value)
        } else if let Some(d) = kw_number(typ, value, big) {
            num_text(d)
        } else {
            o += lkey;
            continue;
        };
        if !tag.is_empty() {
            out.push((tag, val));
        }
        o += lkey;
    }
    out
}

fn keyword_number(kw: &[(String, String)], names: &[&str]) -> Option<f64> {
    for nm in names {
        for (k, v) in kw {
            if k.eq_ignore_ascii_case(nm)
                && let Ok(d) = v.trim().parse::<f64>()
                && d.is_finite()
            {
                return Some(d);
            }
        }
    }
    None
}

/// True for the BLUE file extensions (.tmp .prm .blue .bluefile).
pub fn is_blue_extension(path: &str) -> bool {
    Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| {
            matches!(
                e.to_ascii_lowercase().as_str(),
                "tmp" | "prm" | "blue" | "bluefile"
            )
        })
}

/// True when the file starts with "BLUE".
pub fn has_magic(path: &Path) -> bool {
    let mut m = [0u8; 4];
    File::open(path)
        .and_then(|mut f| f.read_exact(&mut m))
        .is_ok()
        && &m == b"BLUE"
}

fn bad(s: impl Into<String>) -> Error {
    Error::Format(s.into())
}

/// Read a header (`h`, at least 512 bytes) and the extended header.
/// `file_size` 0 means not known.
pub fn parse(h: &[u8], ext: &[u8], file_size: u64) -> Result<Info> {
    if h.len() < 512 {
        return Err(bad("BLUE header is shorter than 512 bytes"));
    }
    if &h[..4] != b"BLUE" {
        return Err(bad("not an X-Midas BLUE file (no BLUE tag)"));
    }
    let rep = |p: &[u8]| match p {
        b"EEEI" => Some(false),
        b"IEEE" => Some(true),
        _ => None,
    };
    let head_big = rep(&h[4..8])
        .ok_or_else(|| bad("BLUE header byte order (head_rep) is neither EEEI nor IEEE"))?;
    let data_big = rep(&h[8..12])
        .ok_or_else(|| bad("BLUE data byte order (data_rep) is neither EEEI nor IEEE"))?;
    let hb = head_big;
    if get_u(&h[12..16], hb) as u32 != 0 {
        return Err(bad("BLUE file with a detached header is not supported"));
    }
    let ext_size = get_u(&h[28..32], hb) as usize;
    let d_start = get_f64(&h[32..], hb);
    let d_size = get_f64(&h[40..], hb);
    let file_type = get_u(&h[48..52], hb) as u32 as i32;
    if file_type != 1000 && file_type != 2000 {
        return Err(bad(format!(
            "BLUE file type {file_type} is not supported (1000 and 2000 are)"
        )));
    }
    let spa = h[52].to_ascii_uppercase();
    let kind = h[53].to_ascii_uppercase();
    if spa != b'S' && spa != b'C' {
        return Err(bad(format!(
            "BLUE data format {}{} is not scalar or complex samples",
            h[52] as char, h[53] as char
        )));
    }
    let bytes_per_scalar = match kind {
        b'B' | b'O' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        b'X' | b'D' => 8,
        _ => {
            return Err(bad(format!(
                "BLUE sample type '{}' is not supported (B, O, I, L, X, F, D are)",
                h[53] as char
            )));
        }
    };
    if !ok_double(d_start) || d_start < 512.0 {
        return Err(bad("BLUE data_start is not valid"));
    }
    let data_start = d_start as u64;
    if file_size != 0 && data_start > file_size {
        return Err(bad("BLUE data_start is past the end of the file"));
    }
    let avail = file_size.saturating_sub(data_start);
    let mut size_from_file = false;
    let mut bytes = if ok_double(d_size) && d_size > 0.0 {
        d_size as u64
    } else {
        size_from_file = true;
        avail
    };
    let mut truncated = false;
    if file_size != 0 && bytes > avail {
        bytes = avail;
        truncated = !size_from_file;
    }
    let complex = spa == b'C';
    let ab = bytes_per_scalar * if complex { 2 } else { 1 };
    let samples = bytes / ab as u64;
    let xdelta = get_f64(&h[264..], hb);
    let xunits = get_u(&h[272..276], hb) as u32 as i32;
    let keywords = if ext_size > 0 && !ext.is_empty() {
        parse_keywords(&ext[..ext.len().min(ext_size)], hb)
    } else {
        Vec::new()
    };
    // the rate: 1/xdelta when the axis is time (1) or not given (0); a
    // frequency axis (3) is a spectrum, not a rate
    let mut sample_rate = 0.0;
    if xdelta.is_finite() && xdelta > 0.0 && (xunits == 1 || xunits == 0) {
        sample_rate = 1.0 / xdelta;
    }
    if sample_rate <= 0.0
        && let Some(v) = keyword_number(
            &keywords,
            &["SAMPLE_RATE", "SAMPLERATE", "SAMPLE_RATE_HZ", "SRATE", "FS"],
        )
        && v > 0.0
    {
        sample_rate = v;
    }
    let center_hz = keyword_number(
        &keywords,
        &[
            "RF_FREQ",
            "RF_FREQUENCY",
            "RFFREQ",
            "CENTER_FREQ",
            "CENTER_FREQUENCY",
            "CENTERFREQ",
            "CENTRE_FREQ",
            "COL_FREQ",
            "COLLECT_FREQ",
            "CHAN_FREQ",
            "FREQ",
        ],
    )
    .filter(|v| *v > 0.0)
    .unwrap_or(0.0);
    let description = keywords
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case("DESCRIPTION") || k.eq_ignore_ascii_case("COMMENT"))
        .map(|(_, v)| v.clone())
        .unwrap_or_default();
    Ok(Info {
        head_big,
        data_big,
        file_type,
        spa,
        kind,
        complex,
        bytes_per_scalar,
        data_start,
        data_bytes: samples * ab as u64,
        samples,
        truncated,
        size_from_file,
        xstart: get_f64(&h[256..], hb),
        xdelta,
        xunits,
        subsize: if file_type == 2000 {
            get_u(&h[276..280], hb) as u32 as i32
        } else {
            0
        },
        timecode: get_f64(&h[56..], hb),
        sample_rate,
        center_hz,
        description,
        keywords,
    })
}

/// Read the header of a file.
pub fn probe(path: &Path) -> Result<Info> {
    let mut f = File::open(path)?;
    let size = f.metadata()?.len();
    let mut h = [0u8; 512];
    f.read_exact(&mut h).map_err(|_| {
        bad(format!(
            "file is too short to be a BLUE file: {}",
            path.display()
        ))
    })?;
    // the extended header is optional: read it only when it is inside the
    // file and of a sane size
    let hb = &h[4..8] == b"IEEE";
    let es = get_u(&h[24..28], hb) * 512;
    let en = get_u(&h[28..32], hb);
    let mut ext = Vec::new();
    if es != 0 && en != 0 && en <= 4 << 20 && es + en <= size {
        ext.resize(en as usize, 0);
        if f.seek(SeekFrom::Start(es)).is_err() || f.read_exact(&mut ext).is_err() {
            ext.clear();
        }
    }
    parse(&h, &ext, size)
}

/// Reads the samples of a BLUE file as complex floats.
pub struct Reader {
    info: Info,
    f: File,
    left: u64,
    raw: Vec<u8>,
}

impl Reader {
    pub fn open(path: &Path) -> Result<Reader> {
        let info = probe(path)?;
        let f = File::open(path)?;
        let mut r = Reader {
            left: info.samples,
            info,
            f,
            raw: Vec::new(),
        };
        r.rewind()?;
        Ok(r)
    }

    pub fn info(&self) -> &Info {
        &self.info
    }

    /// Go back to the first sample.
    pub fn rewind(&mut self) -> Result<()> {
        self.f.seek(SeekFrom::Start(self.info.data_start))?;
        self.left = self.info.samples;
        Ok(())
    }

    /// Read up to `dst.len()` atoms; 0 at the end. A real file gives
    /// samples with a zero imaginary part.
    pub fn read(&mut self, dst: &mut [Complex32]) -> Result<usize> {
        let want = (dst.len() as u64).min(self.left) as usize;
        if want == 0 {
            return Ok(0);
        }
        let ab = self.info.atom_bytes();
        self.raw.resize(want * ab, 0);
        let mut got_bytes = 0;
        while got_bytes < self.raw.len() {
            match self.f.read(&mut self.raw[got_bytes..])? {
                0 => break,
                n => got_bytes += n,
            }
        }
        let got = got_bytes / ab;
        self.left = if got < want {
            0
        } else {
            self.left - got as u64
        };
        let (bs, big, kind) = (
            self.info.bytes_per_scalar,
            self.info.data_big,
            self.info.kind,
        );
        let scalar = |p: &[u8]| -> f32 {
            match kind {
                b'B' => p[0] as i8 as f32 / 128.0,
                b'O' => (p[0] as i32 - 128) as f32 / 128.0,
                b'I' => get_u(&p[..2], big) as u16 as i16 as f32 / 32768.0,
                b'L' => (get_u(&p[..4], big) as u32 as i32 as f64 / 2_147_483_648.0) as f32,
                b'X' => (get_u(&p[..8], big) as i64 as f64 / 9_223_372_036_854_775_808.0) as f32,
                b'F' => get_f32(p, big),
                _ => get_f64(p, big) as f32,
            }
        };
        for (i, d) in dst[..got].iter_mut().enumerate() {
            let p = &self.raw[i * ab..];
            *d = if self.info.complex {
                Complex32::new(scalar(p), scalar(&p[bs..]))
            } else {
                Complex32::new(scalar(p), 0.0)
            };
        }
        Ok(got)
    }
}

/// What the writer writes.
#[derive(Debug, Clone, PartialEq)]
pub struct WriteSpec {
    /// `C` (true) or `S`.
    pub complex: bool,
    /// One of `B I L F D`.
    pub kind: u8,
    /// IEEE (big-endian) header and data.
    pub big_endian: bool,
    /// Stored as xdelta = 1/rate, xunits = 1 (seconds).
    pub sample_rate: f64,
    /// The RF_FREQ keyword; 0 leaves it out.
    pub center_hz: f64,
    pub description: String,
    /// Seconds since 1950-01-01; 0 = not given.
    pub timecode: f64,
}

impl Default for WriteSpec {
    fn default() -> Self {
        WriteSpec {
            complex: true,
            kind: b'F',
            big_endian: false,
            sample_rate: 0.0,
            center_hz: 0.0,
            description: String::new(),
            timecode: 0.0,
        }
    }
}

fn kind_bytes(k: u8) -> usize {
    match k {
        b'B' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        _ => 8,
    }
}

/// Writes a BLUE file of type 1000. [`Writer::close`] (or drop) writes the
/// data size and the extended header (RF_FREQ, SAMPLE_RATE, DESCRIPTION).
pub struct Writer {
    f: Option<BufWriter<File>>,
    s: WriteSpec,
    samples: u64,
    buf: Vec<u8>,
}

impl Writer {
    pub fn create(path: &Path, s: WriteSpec) -> Result<Writer> {
        if !b"BILFD".contains(&s.kind) {
            return Err(Error::Unsupported("BLUE writer: sample type".into()));
        }
        if s.sample_rate.is_nan() || s.sample_rate <= 0.0 {
            return Err(Error::Unsupported(
                "BLUE writer: the sample rate is not known".into(),
            ));
        }
        if let Some(p) = path.parent()
            && !p.as_os_str().is_empty()
        {
            std::fs::create_dir_all(p)?;
        }
        let mut f = BufWriter::new(File::create(path)?);
        let big = s.big_endian;
        let mut h = [0u8; 512];
        h[..4].copy_from_slice(b"BLUE");
        let rep = if big { b"IEEE" } else { b"EEEI" };
        h[4..8].copy_from_slice(rep);
        h[8..12].copy_from_slice(rep);
        put_u(&mut h[32..40], 512f64.to_bits(), big);
        put_u(&mut h[48..52], 1000, big);
        h[52] = if s.complex { b'C' } else { b'S' };
        h[53] = s.kind;
        put_u(&mut h[56..64], s.timecode.to_bits(), big);
        put_u(&mut h[256..264], 0f64.to_bits(), big);
        put_u(&mut h[264..272], (1.0 / s.sample_rate).to_bits(), big);
        put_u(&mut h[272..276], 1, big); // xunits 1 = time in seconds
        f.write_all(&h)?;
        Ok(Writer {
            f: Some(f),
            s,
            samples: 0,
            buf: Vec::new(),
        })
    }

    /// Samples written.
    pub fn samples(&self) -> u64 {
        self.samples
    }

    /// Write samples. A real file takes the real part.
    pub fn write(&mut self, x: &[Complex32]) -> Result<()> {
        let Some(f) = self.f.as_mut() else {
            return Err(Error::Device("BLUE writer is closed".into()));
        };
        let (big, kind) = (self.s.big_endian, self.s.kind);
        let bs = kind_bytes(kind);
        self.buf.clear();
        let mut put = |v: f32| {
            let mut b = [0u8; 8];
            match kind {
                b'B' => b[0] = (v * 127.0).round().clamp(-127.0, 127.0) as i8 as u8,
                b'I' => put_u(
                    &mut b[..2],
                    (v * 32767.0).round().clamp(-32767.0, 32767.0) as i16 as u16 as u64,
                    big,
                ),
                b'L' => put_u(
                    &mut b[..4],
                    (v as f64 * 2_147_483_647.0)
                        .round()
                        .clamp(-2_147_483_647.0, 2_147_483_647.0) as i32 as u32
                        as u64,
                    big,
                ),
                b'F' => put_u(&mut b[..4], v.to_bits() as u64, big),
                _ => put_u(&mut b[..8], (v as f64).to_bits(), big),
            }
            self.buf.extend_from_slice(&b[..bs]);
        };
        for c in x {
            put(c.re);
            if self.s.complex {
                put(c.im);
            }
        }
        f.write_all(&self.buf)?;
        self.samples += x.len() as u64;
        Ok(())
    }

    /// Write the size and the extended header, and close the file.
    pub fn close(&mut self) -> Result<()> {
        let Some(bw) = self.f.take() else {
            return Ok(());
        };
        let mut f = bw.into_inner().map_err(|e| Error::Io(e.into_error()))?;
        let big = self.s.big_endian;
        let atom = kind_bytes(self.s.kind) as u64 * if self.s.complex { 2 } else { 1 };
        let data_bytes = self.samples * atom;
        // keywords; each record is padded to a multiple of 8 bytes
        let mut ext = Vec::new();
        let mut add_kw = |tag: &str, typ: u8, val: &[u8]| {
            let total = (8 + val.len() + tag.len() + 7) & !7;
            let o = ext.len();
            ext.resize(o + total, 0);
            put_u(&mut ext[o..o + 4], total as u64, big);
            put_u(&mut ext[o + 4..o + 6], (total - val.len()) as u64, big);
            ext[o + 6] = tag.len() as u8;
            ext[o + 7] = typ;
            ext[o + 8..o + 8 + val.len()].copy_from_slice(val);
            ext[o + 8 + val.len()..o + 8 + val.len() + tag.len()].copy_from_slice(tag.as_bytes());
        };
        let d8 = |v: f64| {
            let mut b = [0u8; 8];
            put_u(&mut b, v.to_bits(), big);
            b
        };
        if self.s.center_hz > 0.0 {
            add_kw("RF_FREQ", b'D', &d8(self.s.center_hz));
        }
        add_kw("SAMPLE_RATE", b'D', &d8(self.s.sample_rate));
        if !self.s.description.is_empty() {
            let d: String = self.s.description.chars().take(200).collect();
            add_kw("DESCRIPTION", b'A', d.as_bytes());
        }
        // the data is padded to a 512-byte block, then the extended header
        let padded = (512 + data_bytes).div_ceil(512) * 512;
        f.seek(SeekFrom::Start(512 + data_bytes))?;
        f.write_all(&vec![0u8; (padded - 512 - data_bytes) as usize])?;
        f.write_all(&ext)?;
        let mut u = [0u8; 4];
        put_u(&mut u, padded / 512, big);
        f.seek(SeekFrom::Start(24))?;
        f.write_all(&u)?;
        put_u(&mut u, ext.len() as u64, big);
        f.write_all(&u)?;
        f.seek(SeekFrom::Start(40))?;
        f.write_all(&d8(data_bytes as f64))?;
        f.sync_all().ok();
        Ok(())
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        if let Err(e) = self.close() {
            log::warn!("BLUE file: {e}");
        }
    }
}

fn path_arg(a: &Args) -> Result<PathBuf> {
    a.get("path")
        .filter(|p| !p.is_empty())
        .map(PathBuf::from)
        .ok_or_else(|| Error::Format("bluefile: give path=<file>".into()))
}

/// A BLUE file played as a source. The engine paces it.
pub struct BlueFileSource {
    r: Reader,
    path: PathBuf,
    looped: bool,
    center: Hz,
}

impl BlueFileSource {
    pub fn open(a: &Args, _rate: f64) -> Result<BlueFileSource> {
        let path = path_arg(a)?;
        let r = Reader::open(&path)?;
        if r.info().sample_rate <= 0.0 {
            return Err(Error::Format(
                "BLUE file has no sample rate (xdelta or SAMPLE_RATE)".into(),
            ));
        }
        let center = match a.num("freq")? {
            Some(f) => f,
            None => r.info().center_hz,
        };
        Ok(BlueFileSource {
            looped: a.flag_or("loop", false)?,
            r,
            path,
            center,
        })
    }

    pub fn info(&self) -> &Info {
        self.r.info()
    }
}

impl Source for BlueFileSource {
    fn sample_rate(&self) -> f64 {
        self.r.info().sample_rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, _f: Hz) -> Result<Hz> {
        Ok(self.center) // a file cannot retune
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.r.read(out)?;
        if n > 0 || out.is_empty() {
            return Ok(n);
        }
        if self.looped && self.r.info().samples > 0 {
            self.r.rewind()?;
            return self.r.read(out);
        }
        Err(Error::EndOfStream)
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        format!(
            "BLUE file {} ({}, {:.0} S/s)",
            self.path.display(),
            self.r.info().format(),
            self.r.info().sample_rate
        )
    }
}

/// A BLUE file as a transmit sink (for tests and recordings of TX samples).
pub struct BlueFileSink {
    w: Writer,
    path: PathBuf,
    center: Hz,
    rate: f64,
}

impl BlueFileSink {
    pub fn open(a: &Args, rate: f64) -> Result<BlueFileSink> {
        let path = path_arg(a)?;
        let kind = a.get("kind").unwrap_or("F").to_ascii_uppercase();
        let kind = match kind.as_bytes() {
            [k] if b"BILFD".contains(k) => *k,
            _ => {
                return Err(Error::Format(format!(
                    "bluefile: kind={kind} (B, I, L, F, D)"
                )));
            }
        };
        let center = a.num_or("freq", 0.0)?;
        let w = Writer::create(
            &path,
            WriteSpec {
                kind,
                big_endian: a.flag_or("big", false)?,
                sample_rate: rate,
                center_hz: center,
                description: a.get("description").unwrap_or("").to_owned(),
                ..WriteSpec::default()
            },
        )?;
        Ok(BlueFileSink {
            w,
            path,
            center,
            rate,
        })
    }
}

impl Sink for BlueFileSink {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        // the keyword is written at the end; the last value is kept
        self.center = f;
        self.w.s.center_hz = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        self.w.write(iq)?;
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        self.w.close()
    }
    fn describe(&self) -> String {
        format!("BLUE file {}", self.path.display())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("onair-sdr-blue-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d.join(name)
    }

    fn header(big: bool, fmt: &[u8; 2], xdelta: f64, data_size: f64) -> Vec<u8> {
        let mut h = vec![0u8; 512];
        h[..4].copy_from_slice(b"BLUE");
        let rep = if big { b"IEEE" } else { b"EEEI" };
        h[4..8].copy_from_slice(rep);
        h[8..12].copy_from_slice(rep);
        put_u(&mut h[32..40], 512f64.to_bits(), big);
        put_u(&mut h[40..48], data_size.to_bits(), big);
        put_u(&mut h[48..52], 1000, big);
        h[52..54].copy_from_slice(fmt);
        put_u(&mut h[264..272], xdelta.to_bits(), big);
        put_u(&mut h[272..276], 1, big);
        h
    }

    #[test]
    fn parse_known_header_and_errors() {
        let h = header(true, b"CI", 1.0 / 250_000.0, 4000.0);
        let i = parse(&h, &[], 512 + 3000).unwrap();
        assert!(i.head_big && i.data_big && i.complex);
        assert_eq!(i.format(), "CI");
        assert_eq!(i.atom_bytes(), 4);
        assert!((i.sample_rate - 250_000.0).abs() < 1e-6);
        // the header says 4000 bytes, the file holds 3000
        assert!(i.truncated);
        assert_eq!(i.samples, 750);
        assert_eq!(i.data_bytes, 3000);

        let h0 = header(false, b"SF", 0.001, 0.0);
        let i = parse(&h0, &[], 512 + 400).unwrap();
        assert!(i.size_from_file && !i.truncated);
        assert_eq!(i.samples, 100);

        let mut b = h0.clone();
        b[0] = b'X';
        assert!(parse(&b, &[], 0).is_err());
        let mut b = h0.clone();
        b[4..8].copy_from_slice(b"ABCD");
        assert!(parse(&b, &[], 0).is_err());
        let mut b = h0.clone();
        b[53] = b'Q';
        assert!(parse(&b, &[], 0).is_err());
        let mut b = h0.clone();
        b[52] = b'V';
        assert!(parse(&b, &[], 0).is_err());
        let mut b = h0.clone();
        put_u(&mut b[48..52], 3000, false);
        assert!(parse(&b, &[], 0).is_err());
        let mut b = h0.clone();
        put_u(&mut b[12..16], 1, false);
        assert!(parse(&b, &[], 0).is_err());
        assert!(parse(&h0[..100], &[], 0).is_err());
        // a frequency axis is not a rate
        let mut b = h0.clone();
        put_u(&mut b[272..276], 3, false);
        assert_eq!(parse(&b, &[], 0).unwrap().sample_rate, 0.0);
    }

    #[test]
    fn keywords_give_rate_frequency_and_text() {
        let mut h = header(false, b"CF", 0.0, 0.0);
        put_u(&mut h[272..276], 0, false);
        let mut ext = Vec::new();
        let mut kw = |tag: &str, typ: u8, val: &[u8]| {
            let total = (8 + val.len() + tag.len() + 7) & !7;
            let o = ext.len();
            ext.resize(o + total, 0);
            put_u(&mut ext[o..o + 4], total as u64, false);
            put_u(&mut ext[o + 4..o + 6], (total - val.len()) as u64, false);
            ext[o + 6] = tag.len() as u8;
            ext[o + 7] = typ;
            ext[o + 8..o + 8 + val.len()].copy_from_slice(val);
            ext[o + 8 + val.len()..o + 8 + val.len() + tag.len()].copy_from_slice(tag.as_bytes());
        };
        kw("srate", b'L', &48_000i32.to_le_bytes());
        kw("CENTER_FREQ", b'D', &1.4204e9f64.to_le_bytes());
        kw("COMMENT", b'A', b"hydrogen line  ");
        kw("ODD", b'Z', b"xx");
        put_u(&mut h[28..32], ext.len() as u64, false);
        let i = parse(&h, &ext, 0).unwrap();
        assert_eq!(i.sample_rate, 48_000.0);
        assert_eq!(i.center_hz, 1.4204e9);
        assert_eq!(i.description, "hydrogen line");
        assert_eq!(i.keywords.len(), 3);
        assert_eq!(i.keywords[0], ("srate".to_owned(), "48000".to_owned()));
        // a damaged record stops the list but keeps what was read
        let mut d = ext.clone();
        let o = (8 + 4 + 5 + 7) & !7;
        put_u(&mut d[o..o + 4], 100_000, false);
        assert_eq!(parse_keywords(&d, false).len(), 1);
    }

    #[test]
    fn write_and_read_back_each_kind() {
        let x: Vec<Complex32> = (0..1000)
            .map(|i| Complex32::from_polar(0.8, i as f32 * 0.05))
            .collect();
        for (kind, big, tol) in [
            (b'F', false, 0.0),
            (b'D', true, 1e-7),
            (b'I', true, 1e-4),
            (b'L', false, 1e-7),
            (b'B', false, 1e-2),
        ] {
            let p = tmp(&format!("k{}{}.blue", kind as char, big));
            let mut w = Writer::create(
                &p,
                WriteSpec {
                    kind,
                    big_endian: big,
                    sample_rate: 2.0e6,
                    center_hz: 433.92e6,
                    description: "test".into(),
                    ..WriteSpec::default()
                },
            )
            .unwrap();
            w.write(&x[..300]).unwrap();
            w.write(&x[300..]).unwrap();
            assert_eq!(w.samples(), 1000);
            w.close().unwrap();
            assert!(has_magic(&p));
            let mut r = Reader::open(&p).unwrap();
            let i = r.info().clone();
            assert_eq!(i.samples, 1000);
            assert!((i.sample_rate - 2.0e6).abs() < 1e-3);
            assert_eq!(i.center_hz, 433.92e6);
            assert_eq!(i.description, "test");
            assert!(!i.truncated && !i.size_from_file);
            let mut y = vec![Complex32::default(); 1500];
            assert_eq!(r.read(&mut y).unwrap(), 1000);
            assert_eq!(r.read(&mut y).unwrap(), 0);
            for (a, b) in x.iter().zip(&y) {
                assert!(
                    (a - b).norm() <= tol * 2.0 + 1e-9,
                    "{} {a} {b}",
                    kind as char
                );
            }
            std::fs::remove_file(&p).ok();
        }
    }

    #[test]
    fn real_and_unsigned_files() {
        let p = tmp("u8.tmp");
        let mut d = header(false, b"SO", 1.0 / 8000.0, 4.0);
        d.extend_from_slice(&[0, 128, 192, 255]);
        std::fs::write(&p, &d).unwrap();
        let mut r = Reader::open(&p).unwrap();
        let mut y = [Complex32::default(); 8];
        assert_eq!(r.read(&mut y).unwrap(), 4);
        let re: Vec<f32> = y[..4].iter().map(|c| c.re).collect();
        assert_eq!(re, [-1.0, 0.0, 0.5, 127.0 / 128.0]);
        assert!(y.iter().all(|c| c.im == 0.0));
        std::fs::remove_file(&p).ok();
        assert!(is_blue_extension("a/b.TMP") && is_blue_extension("x.bluefile"));
        assert!(!is_blue_extension("x.cf32") && !is_blue_extension("blue"));
    }

    #[test]
    fn source_and_sink_through_the_driver_keys() {
        let p = tmp("drv.blue");
        let args = format!("path={},freq=100M,kind=I", p.display());
        let x: Vec<Complex32> = (0..64)
            .map(|i| Complex32::new(i as f32 / 64.0, -0.5))
            .collect();
        {
            let mut s = crate::open_sink("bluefile", &args, 1.0e6).unwrap();
            assert_eq!(s.write(&x).unwrap(), 64);
            s.finish().unwrap();
        }
        let mut src =
            crate::open("bluefile", &format!("path={},loop=on", p.display()), 0.0).unwrap();
        assert_eq!(src.sample_rate(), 1.0e6);
        assert_eq!(src.center_frequency(), 100e6);
        assert!(!src.is_realtime());
        let mut y = vec![Complex32::default(); 100];
        assert_eq!(src.read(&mut y).unwrap(), 64);
        // loop: the next read starts again
        assert_eq!(src.read(&mut y).unwrap(), 64);
        assert!((y[10].re - 10.0 / 64.0).abs() < 1e-4);
        let mut once = crate::open("bluefile", &format!("path={}", p.display()), 0.0).unwrap();
        assert_eq!(once.read(&mut y).unwrap(), 64);
        assert!(matches!(once.read(&mut y), Err(Error::EndOfStream)));
        std::fs::remove_file(&p).ok();
        assert!(crate::open("bluefile", "", 0.0).is_err());
        assert!(crate::open("bluefile", "path=/no/such/file.blue", 0.0).is_err());
    }
}
