// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Two-channel (I, Q) WAV recordings as SDR programs write them.

use crate::format::IqFormat;
use rusty_air_sdr_core::{Error, Result};
use std::io::{Read, Seek, SeekFrom};

/// What the header of an IQ WAV file says.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WavInfo {
    pub format: IqFormat,
    /// Sample rate from the `fmt ` chunk.
    pub rate: f64,
    /// File offset of the first sample.
    pub data_offset: u64,
    /// File offset after the last sample, or None for "until the end of the file"
    /// (streaming writers leave the length 0 or 0xFFFFFFFF).
    pub data_end: Option<u64>,
    /// Centre frequency from the `auxi` chunk (SDR#, HDSDR), if present and not 0.
    pub center: Option<f64>,
}

const MAX_CHUNKS: usize = 4096;

/// True when the first 12 bytes are a RIFF/WAVE header.
pub fn has_wav_magic(head: &[u8]) -> bool {
    head.len() >= 12 && &head[0..4] == b"RIFF" && &head[8..12] == b"WAVE"
}

fn le16(b: &[u8], i: usize) -> u32 {
    u32::from(b.get(i).copied().unwrap_or(0)) | (u32::from(b.get(i + 1).copied().unwrap_or(0)) << 8)
}

fn le32(b: &[u8], i: usize) -> u32 {
    le16(b, i) | (le16(b, i + 2) << 16)
}

/// Reads the chunks of a WAV file. `file_size` bounds the data chunk.
pub fn parse<R: Read + Seek>(r: &mut R, file_size: u64) -> Result<WavInfo> {
    let mut head = [0u8; 12];
    r.read_exact(&mut head)
        .map_err(|_| Error::Format("not a WAV file (too short)".into()))?;
    if !has_wav_magic(&head) {
        return Err(Error::Format("not a WAV file".into()));
    }
    let mut pos: u64 = 12;
    let mut fmt: Option<(u32, u32, u32, u32)> = None; // tag, channels, rate, bits
    let mut data: Option<(u64, Option<u64>)> = None;
    let mut center = None;
    for _ in 0..MAX_CHUNKS {
        let mut ck = [0u8; 8];
        if r.read_exact(&mut ck).is_err() {
            break;
        }
        pos += 8;
        let id = [ck[0], ck[1], ck[2], ck[3]];
        let len = le32(&ck, 4);
        let pad = u64::from(len & 1);
        match &id {
            b"fmt " | b"auxi" => {
                // small chunks: read them (bounded)
                let take = len.min(1 << 16) as usize;
                let mut body = vec![0u8; take];
                r.read_exact(&mut body).map_err(|_| {
                    Error::Format(format!(
                        "WAV {} chunk is cut short",
                        String::from_utf8_lossy(&id)
                    ))
                })?;
                if &id == b"fmt " {
                    let mut tag = le16(&body, 0);
                    if tag == 0xFFFE && len >= 26 {
                        tag = le16(&body, 24);
                    }
                    fmt = Some((tag, le16(&body, 2), le32(&body, 4), le16(&body, 14)));
                } else {
                    // SDR# / HDSDR: SYSTEMTIME start (16 bytes), SYSTEMTIME stop (16), centre frequency (u32 Hz)
                    let f = le32(&body, 32);
                    if body.len() >= 36 && f > 0 {
                        center = Some(f64::from(f));
                    }
                }
                let skip = u64::from(len) - take as u64 + pad;
                pos += u64::from(len) + pad;
                if skip > 0 {
                    r.seek(SeekFrom::Start(pos))?;
                }
            }
            b"data" => {
                if fmt.is_none() {
                    return Err(Error::Format(
                        "WAV data comes before its format chunk".into(),
                    ));
                }
                let end = pos.checked_add(u64::from(len));
                let end = match end {
                    Some(e) if len != 0 && len != u32::MAX && e <= file_size => Some(e),
                    _ => None,
                };
                data = Some((pos, end));
                match end {
                    // look on for an auxi chunk behind the data
                    Some(e) => {
                        pos = e + pad;
                        if pos >= file_size {
                            break;
                        }
                        r.seek(SeekFrom::Start(pos))?;
                    }
                    None => break,
                }
            }
            _ => {
                pos = pos.saturating_add(u64::from(len) + pad);
                if pos >= file_size {
                    break;
                }
                r.seek(SeekFrom::Start(pos))?;
            }
        }
    }
    let (tag, channels, rate, bits) =
        fmt.ok_or_else(|| Error::Format("WAV file has no format chunk".into()))?;
    let (data_offset, data_end) =
        data.ok_or_else(|| Error::Format("WAV file has no data chunk".into()))?;
    if channels != 2 {
        return Err(Error::Unsupported(format!(
            "a WAV needs two channels (I and Q) to play as IQ, this one has {channels}"
        )));
    }
    let format = match (tag, bits) {
        (1, 8) => IqFormat::Cu8,
        (1, 16) => IqFormat::CI16,
        (3, 32) => IqFormat::CF32,
        _ => {
            return Err(Error::Unsupported(format!(
                "WAV sample format (tag {tag}, {bits} bits) is not supported (8-bit, 16-bit PCM or 32-bit float are)"
            )));
        }
    };
    if rate == 0 {
        return Err(Error::Format("WAV sample rate is 0".into()));
    }
    Ok(WavInfo {
        format,
        rate: f64::from(rate),
        data_offset,
        data_end,
        center,
    })
}

/// Builds a WAV header for `samples` IQ samples (for tests and recorders).
/// `format` must be Cu8, CI16 or CF32 (little endian); others return Unsupported.
pub fn header(format: IqFormat, rate: u32, samples: u64, center: Option<u32>) -> Result<Vec<u8>> {
    let (tag, bits): (u16, u16) = match format {
        IqFormat::Cu8 => (1, 8),
        IqFormat::Ci16 { big_endian: false } => (1, 16),
        IqFormat::Cf32 { big_endian: false } => (3, 32),
        other => return Err(Error::Unsupported(format!("WAV cannot hold {other}"))),
    };
    let block = 2 * bits / 8;
    let data_len = u32::try_from(samples * u64::from(block)).unwrap_or(u32::MAX);
    let mut h = Vec::with_capacity(44 + 72);
    let aux_len: u32 = if center.is_some() { 8 + 64 } else { 0 };
    h.extend_from_slice(b"RIFF");
    h.extend_from_slice(
        &(4 + 24 + aux_len)
            .saturating_add(data_len.saturating_add(8))
            .to_le_bytes(),
    );
    h.extend_from_slice(b"WAVE");
    h.extend_from_slice(b"fmt ");
    h.extend_from_slice(&16u32.to_le_bytes());
    h.extend_from_slice(&tag.to_le_bytes());
    h.extend_from_slice(&2u16.to_le_bytes());
    h.extend_from_slice(&rate.to_le_bytes());
    h.extend_from_slice(&(rate.saturating_mul(u32::from(block))).to_le_bytes());
    h.extend_from_slice(&block.to_le_bytes());
    h.extend_from_slice(&bits.to_le_bytes());
    if let Some(f) = center {
        h.extend_from_slice(b"auxi");
        h.extend_from_slice(&64u32.to_le_bytes());
        let mut body = [0u8; 64];
        body[32..36].copy_from_slice(&f.to_le_bytes());
        h.extend_from_slice(&body);
    }
    h.extend_from_slice(b"data");
    h.extend_from_slice(&data_len.to_le_bytes());
    Ok(h)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn parses_own_header() {
        let mut f = header(IqFormat::CI16, 250_000, 10, Some(100_000_000)).unwrap();
        let off = f.len() as u64;
        f.extend(std::iter::repeat_n(0u8, 40));
        let size = f.len() as u64;
        let w = parse(&mut Cursor::new(f), size).unwrap();
        assert_eq!(w.format, IqFormat::CI16);
        assert_eq!(w.rate, 250_000.0);
        assert_eq!(w.center, Some(100e6));
        assert_eq!(w.data_offset, off);
        assert_eq!(w.data_end, Some(off + 40));
    }

    #[test]
    fn float_and_streaming_length() {
        let mut f = header(IqFormat::CF32, 48_000, 0, None).unwrap();
        f.extend(std::iter::repeat_n(0u8, 16));
        let size = f.len() as u64;
        let w = parse(&mut Cursor::new(f), size).unwrap();
        assert_eq!(w.format, IqFormat::CF32);
        assert_eq!(w.data_end, None);
        assert_eq!(w.center, None);
    }

    #[test]
    fn rejects_mono_and_garbage() {
        let mut f = header(IqFormat::CI16, 8000, 1, None).unwrap();
        f[22] = 1; // channels
        f.extend([0u8; 4]);
        let size = f.len() as u64;
        assert!(matches!(
            parse(&mut Cursor::new(f), size),
            Err(Error::Unsupported(_))
        ));
        for junk in [
            &b""[..],
            b"RIFF",
            b"RIFF\0\0\0\0WAVE",
            b"RIFF\0\0\0\0WAVEdata\xff\xff\xff\xff",
            b"RIFF\0\0\0\0WAVEfmt \xff\xff\xff\xff",
        ] {
            assert!(parse(&mut Cursor::new(junk.to_vec()), junk.len() as u64).is_err());
        }
    }
}
