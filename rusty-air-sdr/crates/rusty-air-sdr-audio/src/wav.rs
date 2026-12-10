// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! WAV files of audio: a 16-bit PCM writer that keeps its header true while
//! it writes (a crash loses at most the last second), and a reader for
//! 8, 16, 24 and 32-bit PCM and 32-bit float files.

use rusty_air_sdr_core::{Error, Result};
use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

/// The largest data part of one WAV file (the size field is 32 bits). The
/// recorders start a new file before this.
pub const WAV_MAX_DATA: u64 = 3_500_000_000;

/// The 44-byte header of a 16-bit PCM WAV file.
pub fn pcm16_header(rate: u32, channels: u16, data_bytes: u32) -> [u8; 44] {
    let ch = u32::from(channels.max(1));
    let mut h = [0u8; 44];
    h[0..4].copy_from_slice(b"RIFF");
    h[4..8].copy_from_slice(&36u32.saturating_add(data_bytes).to_le_bytes());
    h[8..16].copy_from_slice(b"WAVEfmt ");
    h[16..20].copy_from_slice(&16u32.to_le_bytes());
    h[20..22].copy_from_slice(&1u16.to_le_bytes());
    h[22..24].copy_from_slice(&(ch as u16).to_le_bytes());
    h[24..28].copy_from_slice(&rate.to_le_bytes());
    h[28..32].copy_from_slice(&rate.saturating_mul(2 * ch).to_le_bytes());
    h[32..34].copy_from_slice(&((2 * ch) as u16).to_le_bytes());
    h[34..36].copy_from_slice(&16u16.to_le_bytes());
    h[36..40].copy_from_slice(b"data");
    h[40..44].copy_from_slice(&data_bytes.to_le_bytes());
    h
}

/// A float sample (-1..1) as 16-bit PCM. NaN becomes 0; values are clipped.
pub fn to_i16(x: f32) -> i16 {
    if x.is_finite() {
        (x.clamp(-1.0, 1.0) * 32767.0).round() as i16
    } else {
        0
    }
}

/// Writes a 16-bit PCM WAV file (mono or stereo).
pub struct WavWriter<W: Write + Seek = BufWriter<File>> {
    out: W,
    rate: u32,
    channels: u16,
    frames: u64,
    since_sync: u64,
    buf: Vec<u8>,
}

impl WavWriter<BufWriter<File>> {
    /// Creates (or truncates) a file; the folder is made when missing.
    pub fn create(path: impl AsRef<Path>, rate: u32, channels: u16) -> Result<Self> {
        let path = path.as_ref();
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        let f = File::create(path)?;
        WavWriter::new(BufWriter::with_capacity(1 << 16, f), rate, channels)
    }
}

impl<W: Write + Seek> WavWriter<W> {
    /// Writes into any seekable sink. `channels` must be 1 or 2.
    pub fn new(mut out: W, rate: u32, channels: u16) -> Result<Self> {
        if !(1..=2).contains(&channels) || rate == 0 {
            return Err(Error::Unsupported(format!(
                "WAV of {channels} channels at {rate} Hz"
            )));
        }
        out.write_all(&pcm16_header(rate, channels, 0))?;
        Ok(WavWriter {
            out,
            rate,
            channels,
            frames: 0,
            since_sync: 0,
            buf: Vec::new(),
        })
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }
    pub fn channels(&self) -> u16 {
        self.channels
    }
    /// Frames written so far.
    pub fn frames(&self) -> u64 {
        self.frames
    }
    /// Bytes of the file so far (header included).
    pub fn bytes(&self) -> u64 {
        44 + self.frames * 2 * u64::from(self.channels)
    }
    /// Seconds written so far.
    pub fn seconds(&self) -> f64 {
        self.frames as f64 / f64::from(self.rate)
    }

    /// Appends 16-bit samples, interleaved as the file's channels.
    pub fn write_i16(&mut self, samples: &[i16]) -> Result<()> {
        self.buf.clear();
        for s in samples {
            self.buf.extend_from_slice(&s.to_le_bytes());
        }
        self.out.write_all(&self.buf)?;
        let n = samples.len() as u64 / u64::from(self.channels);
        self.frames += n;
        self.since_sync += n;
        if self.since_sync >= u64::from(self.rate) {
            self.sync()?;
        }
        Ok(())
    }

    /// Appends float samples (-1..1), interleaved as the file's channels.
    pub fn write_f32(&mut self, samples: &[f32]) -> Result<()> {
        let v: Vec<i16> = samples.iter().map(|&x| to_i16(x)).collect();
        self.write_i16(&v)
    }

    /// Makes the header true and pushes the data to the disk.
    pub fn sync(&mut self) -> Result<()> {
        self.since_sync = 0;
        self.out.flush()?;
        let data = (self.frames * 2 * u64::from(self.channels)).min(u64::from(u32::MAX - 40));
        self.out.seek(SeekFrom::Start(0))?;
        self.out
            .write_all(&pcm16_header(self.rate, self.channels, data as u32))?;
        self.out.seek(SeekFrom::End(0))?;
        self.out.flush()?;
        Ok(())
    }

    /// Writes the final header and returns the sink.
    pub fn finish(mut self) -> Result<W> {
        self.sync()?;
        Ok(self.out)
    }
}

/// Audio read from a WAV file.
#[derive(Debug, Clone, PartialEq)]
pub struct WavAudio {
    pub rate: u32,
    pub channels: u16,
    /// Interleaved samples, -1..1.
    pub samples: Vec<f32>,
}

impl WavAudio {
    /// Frames (samples per channel).
    pub fn frames(&self) -> usize {
        self.samples.len() / usize::from(self.channels.max(1))
    }
    pub fn seconds(&self) -> f64 {
        if self.rate == 0 {
            0.0
        } else {
            self.frames() as f64 / f64::from(self.rate)
        }
    }
    /// The mean of the channels.
    pub fn mono(&self) -> Vec<f32> {
        let ch = usize::from(self.channels.max(1));
        self.samples
            .chunks(ch)
            .map(|f| f.iter().sum::<f32>() / ch as f32)
            .collect()
    }
    /// The samples as 16-bit PCM.
    pub fn pcm16(&self) -> Vec<i16> {
        self.samples.iter().map(|&x| to_i16(x)).collect()
    }
}

/// The format fields of a WAV file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WavHeader {
    pub rate: u32,
    pub channels: u16,
    pub bits: u16,
    pub float: bool,
    /// Offset and length of the data part.
    pub data_start: u64,
    pub data_len: u64,
}

impl WavHeader {
    pub fn seconds(&self) -> f64 {
        let block = u64::from(self.channels) * u64::from(self.bits / 8);
        if block == 0 || self.rate == 0 {
            0.0
        } else {
            (self.data_len / block) as f64 / f64::from(self.rate)
        }
    }
}

/// Reads the header of a WAV file from a byte reader of length `len`.
pub fn parse_header<R: Read + Seek>(r: &mut R, len: u64) -> Result<WavHeader> {
    let bad = |s: &str| Error::Format(format!("WAV: {s}"));
    let mut h = [0u8; 12];
    r.read_exact(&mut h).map_err(|_| bad("too short"))?;
    if &h[0..4] != b"RIFF" || &h[8..12] != b"WAVE" {
        return Err(bad("no RIFF/WAVE header"));
    }
    let mut fmt: Option<(u16, u16, u32, u16)> = None;
    let mut pos = 12u64;
    while pos + 8 <= len {
        let mut c = [0u8; 8];
        r.seek(SeekFrom::Start(pos))?;
        r.read_exact(&mut c)?;
        let size = u64::from(u32::from_le_bytes([c[4], c[5], c[6], c[7]]));
        let body = pos + 8;
        match &c[0..4] {
            b"fmt " => {
                let mut f = [0u8; 16];
                if size < 16 {
                    return Err(bad("short fmt chunk"));
                }
                r.read_exact(&mut f)?;
                let mut tag = u16::from_le_bytes([f[0], f[1]]);
                let ch = u16::from_le_bytes([f[2], f[3]]);
                let rate = u32::from_le_bytes([f[4], f[5], f[6], f[7]]);
                let bits = u16::from_le_bytes([f[14], f[15]]);
                if tag == 0xFFFE && size >= 26 {
                    // WAVE_FORMAT_EXTENSIBLE: the real tag is the start of the sub-format GUID
                    let mut e = [0u8; 10];
                    r.read_exact(&mut e)?;
                    tag = u16::from_le_bytes([e[8], e[9]]);
                }
                fmt = Some((tag, ch, rate, bits));
            }
            b"data" => {
                let (tag, channels, rate, bits) = fmt.ok_or_else(|| bad("data before fmt"))?;
                let float = match (tag, bits) {
                    (1, 8 | 16 | 24 | 32) => false,
                    (3, 32) => true,
                    _ => return Err(bad(&format!("format {tag} with {bits} bits"))),
                };
                if channels == 0 || rate == 0 {
                    return Err(bad("no channels or rate"));
                }
                // a writer that stopped early leaves 0 or a too-large size: use what is there
                let data_len = if size == 0 || body + size > len {
                    len.saturating_sub(body)
                } else {
                    size
                };
                return Ok(WavHeader {
                    rate,
                    channels,
                    bits,
                    float,
                    data_start: body,
                    data_len,
                });
            }
            _ => {}
        }
        pos = body + size + (size & 1);
    }
    Err(bad("no data chunk"))
}

/// The header of a WAV file on disk.
pub fn wav_info(path: impl AsRef<Path>) -> Result<WavHeader> {
    let mut f = File::open(path)?;
    let len = f.metadata()?.len();
    parse_header(&mut f, len)
}

/// Reads a whole WAV file. Files over `max_bytes` of data are refused.
pub fn read_wav_limited(path: impl AsRef<Path>, max_bytes: u64) -> Result<WavAudio> {
    let mut f = File::open(path)?;
    let len = f.metadata()?.len();
    let h = parse_header(&mut f, len)?;
    if h.data_len > max_bytes {
        return Err(Error::Unsupported(format!(
            "WAV data of {} bytes is too large",
            h.data_len
        )));
    }
    f.seek(SeekFrom::Start(h.data_start))?;
    let mut raw = Vec::with_capacity(h.data_len as usize);
    f.take(h.data_len).read_to_end(&mut raw)?;
    Ok(WavAudio {
        rate: h.rate,
        channels: h.channels,
        samples: decode(&raw, &h),
    })
}

/// Reads a whole WAV file (at most 1 GB of data).
pub fn read_wav(path: impl AsRef<Path>) -> Result<WavAudio> {
    read_wav_limited(path, 1 << 30)
}

fn decode(raw: &[u8], h: &WavHeader) -> Vec<f32> {
    match (h.bits, h.float) {
        (8, _) => raw
            .iter()
            .map(|&b| (f32::from(b) - 128.0) / 128.0)
            .collect(),
        (16, _) => raw
            .chunks_exact(2)
            .map(|b| f32::from(i16::from_le_bytes([b[0], b[1]])) / 32768.0)
            .collect(),
        (24, _) => raw
            .chunks_exact(3)
            .map(|b| (i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8) as f32 / 8_388_608.0)
            .collect(),
        (32, false) => raw
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f32 / 2_147_483_648.0)
            .collect(),
        (32, true) => raw
            .chunks_exact(4)
            .map(|b| {
                let v = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                if v.is_finite() { v } else { 0.0 }
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// `base` with "_2", "_3" ... put before the extension for the n-th file.
pub fn nth_path(base: &Path, n: u32) -> PathBuf {
    if n <= 1 {
        return base.to_path_buf();
    }
    let stem = base
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let name = match base.extension() {
        Some(e) => format!("{stem}_{n}.{}", e.to_string_lossy()),
        None => format!("{stem}_{n}"),
    };
    base.with_file_name(name)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn write_and_read_back() {
        let dir = std::env::temp_dir().join(format!("rusty-air-sdr-wav-{}", std::process::id()));
        let p = dir.join("a.wav");
        let mut w = WavWriter::create(&p, 8000, 2).unwrap();
        let x: Vec<f32> = (0..16000)
            .map(|i| ((i / 2) as f32 * 0.01).sin() * 0.5)
            .collect();
        w.write_f32(&x).unwrap();
        assert_eq!(w.frames(), 8000);
        w.finish().unwrap();
        let a = read_wav(&p).unwrap();
        assert_eq!((a.rate, a.channels, a.frames()), (8000, 2, 8000));
        for (u, v) in x.iter().zip(&a.samples) {
            assert!((u - v).abs() < 1.0 / 16000.0);
        }
        let h = wav_info(&p).unwrap();
        assert!((h.seconds() - 1.0).abs() < 1e-9);
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 44 + 32000);
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn header_is_true_while_writing() {
        let mut w = WavWriter::new(Cursor::new(Vec::new()), 1000, 1).unwrap();
        w.write_i16(&[1; 1500]).unwrap(); // more than a second: synced
        let bytes = w.out.get_ref().clone();
        assert_eq!(u32::from_le_bytes(bytes[40..44].try_into().unwrap()), 3000);
    }

    #[test]
    fn clip_and_nan() {
        assert_eq!(to_i16(2.0), 32767);
        assert_eq!(to_i16(-2.0), -32767);
        assert_eq!(to_i16(f32::NAN), 0);
    }

    #[test]
    fn reads_float_and_odd_chunks() {
        // a LIST chunk of odd size before data, float samples
        let mut v = Vec::new();
        v.extend_from_slice(b"RIFF\0\0\0\0WAVEfmt ");
        v.extend_from_slice(&16u32.to_le_bytes());
        v.extend_from_slice(&3u16.to_le_bytes());
        v.extend_from_slice(&1u16.to_le_bytes());
        v.extend_from_slice(&48000u32.to_le_bytes());
        v.extend_from_slice(&192000u32.to_le_bytes());
        v.extend_from_slice(&4u16.to_le_bytes());
        v.extend_from_slice(&32u16.to_le_bytes());
        v.extend_from_slice(b"LIST\x03\0\0\0abc\0");
        v.extend_from_slice(b"data");
        v.extend_from_slice(&8u32.to_le_bytes());
        v.extend_from_slice(&0.5f32.to_le_bytes());
        v.extend_from_slice(&f32::NAN.to_le_bytes());
        let len = v.len() as u64;
        let h = parse_header(&mut Cursor::new(&v), len).unwrap();
        assert!(h.float);
        let s = decode(&v[h.data_start as usize..], &h);
        assert_eq!(s, vec![0.5, 0.0]);
    }

    #[test]
    fn bad_files_do_not_panic() {
        for data in [
            &b""[..],
            b"RIFF",
            b"RIFF\0\0\0\0WAVE",
            b"RIFF\0\0\0\0WAVEdata\xff\xff\xff\xff",
        ] {
            assert!(parse_header(&mut Cursor::new(data), data.len() as u64).is_err());
        }
    }

    #[test]
    fn nth_names() {
        assert_eq!(
            nth_path(Path::new("/a/b.wav"), 1),
            PathBuf::from("/a/b.wav")
        );
        assert_eq!(
            nth_path(Path::new("/a/b.wav"), 3),
            PathBuf::from("/a/b_3.wav")
        );
        assert_eq!(nth_path(Path::new("/a/b"), 2), PathBuf::from("/a/b_2"));
    }
}
