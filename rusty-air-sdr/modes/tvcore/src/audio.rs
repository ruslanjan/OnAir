// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio of the player: the elementary stream is cut into frames (MPEG audio headers, ADTS) and decoded with
//! `symphonia` (pure Rust: MPEG-1/2 layer I, II, III and AAC-LC), then resampled to 48 kHz mono or stereo.
//! AC-3, E-AC-3, AC-4, DTS, DRA, LATM / LOAS AAC and HE-AAC's SBR part have no pure Rust decoder here (see README).

use rusty_air_sdr_dsp::AudioResampler;
use symphonia::core::audio::Channels;
use symphonia::core::codecs::audio::well_known::{
    CODEC_ID_AAC, CODEC_ID_MP1, CODEC_ID_MP2, CODEC_ID_MP3,
};
use symphonia::core::codecs::audio::{
    AudioCodecParameters, AudioDecoder as SymDecoder, AudioDecoderOptions,
};
use symphonia::core::packet::Packet;
use symphonia::core::units::{Duration, Timestamp};
use symphonia::default::codecs::{AacDecoder, MpaDecoder};

/// Output rate of the player.
pub const OUT_RATE: u32 = 48_000;

/// What the elementary stream is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioCodec {
    /// MPEG-1 / MPEG-2 audio (layer I, II, III): stream types 0x03, 0x04.
    Mpeg,
    /// AAC in ADTS: stream type 0x0F, descriptor 0x7C.
    AdtsAac,
    /// Anything else (AC-3, E-AC-3, LATM AAC, DTS, DRA, AC-4): not decoded.
    Unsupported,
}

impl AudioCodec {
    /// From the codec name of a PMT stream.
    pub fn from_codec_name(name: &str) -> AudioCodec {
        match name {
            "MPEG-1 audio" | "MPEG audio" => AudioCodec::Mpeg,
            "AAC" => AudioCodec::AdtsAac,
            _ => AudioCodec::Unsupported,
        }
    }
}

/// An MPEG audio frame header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MpaHeader {
    /// 1, 2 or 3.
    pub layer: u8,
    /// 1 MPEG-1, 2 MPEG-2, 25 MPEG-2.5.
    pub version: u8,
    pub rate: u32,
    pub kbps: u32,
    pub channels: u8,
    /// Bytes of the whole frame.
    pub frame_len: usize,
}

/// Parse an MPEG audio frame header (4 bytes); free format and reserved values give `None`.
pub fn mpa_header(h: &[u8]) -> Option<MpaHeader> {
    if h.len() < 4 || h[0] != 0xFF || h[1] & 0xE0 != 0xE0 {
        return None;
    }
    let ver = (h[1] >> 3) & 3;
    let layer = match (h[1] >> 1) & 3 {
        3 => 1,
        2 => 2,
        1 => 3,
        _ => return None,
    };
    let bi = (h[2] >> 4) as usize;
    let si = ((h[2] >> 2) & 3) as usize;
    if ver == 1 || bi == 0 || bi == 15 || si == 3 {
        return None;
    }
    const V1: [[u32; 15]; 3] = [
        [
            0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448,
        ],
        [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384,
        ],
        [
            0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320,
        ],
    ];
    const V2: [[u32; 15]; 2] = [
        [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 144, 160, 176, 192, 224, 256,
        ],
        [0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160],
    ];
    let (version, kbps) = match ver {
        3 => (1, V1[layer as usize - 1][bi]),
        2 => (2, V2[(layer != 1) as usize][bi]),
        _ => (25, V2[(layer != 1) as usize][bi]),
    };
    let rate = [44100, 48000, 32000][si]
        >> match version {
            1 => 0,
            2 => 1,
            _ => 2,
        };
    let pad = ((h[2] >> 1) & 1) as usize;
    let br = kbps as usize * 1000;
    let frame_len = match layer {
        1 => (12 * br / rate as usize + pad) * 4,
        3 if version != 1 => 72 * br / rate as usize + pad,
        _ => 144 * br / rate as usize + pad,
    };
    Some(MpaHeader {
        layer,
        version,
        rate,
        kbps,
        channels: if h[3] >> 6 == 3 { 1 } else { 2 },
        frame_len,
    })
}

/// An ADTS header: (frame length, header length, AudioSpecificConfig, sample rate, channels, raw blocks).
fn adts_header(h: &[u8]) -> Option<(usize, usize, [u8; 2], u32, u8, u8)> {
    if h.len() < 7 || h[0] != 0xFF || h[1] & 0xF6 != 0xF0 {
        return None;
    }
    let hdr = if h[1] & 1 != 0 { 7 } else { 9 };
    let ot = (h[2] >> 6) + 1;
    let sfi = (h[2] >> 2) & 15;
    let cc = ((h[2] & 1) << 2) | (h[3] >> 6);
    let len = (((h[3] & 3) as usize) << 11) | ((h[4] as usize) << 3) | (h[5] >> 5) as usize;
    const RATES: [u32; 13] = [
        96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350,
    ];
    if sfi as usize >= RATES.len() || len < hdr || cc == 0 {
        return None;
    }
    let asc = [(ot << 3) | (sfi >> 1), ((sfi & 1) << 7) | (cc << 3)];
    Some((len, hdr, asc, RATES[sfi as usize], cc, (h[6] & 3) + 1))
}

/// Frames, decodes and resamples one audio elementary stream.
pub struct AudioDecoder {
    codec: AudioCodec,
    buf: Vec<u8>,
    dec: Option<Box<dyn SymDecoder>>,
    dec_key: (u32, u8, u8),
    rs: Vec<AudioResampler>,
    rs_rate: u32,
    channels: u16,
    out: Vec<f32>,
    scratch: Vec<f32>,
    /// Frames decoded.
    pub frames: u64,
    /// Frames the decoder refused.
    pub errors: u64,
    /// Rate and channels of the stream, once known.
    pub stream_rate: u32,
    pub stream_channels: u8,
    /// PTS (seconds) of the newest frame decoded.
    pub pts: Option<f64>,
}

/// Most output samples held (about 4 s of stereo).
const MAX_OUT: usize = OUT_RATE as usize * 2 * 4;

impl AudioDecoder {
    pub fn new(codec: AudioCodec) -> Self {
        AudioDecoder {
            codec,
            buf: Vec::new(),
            dec: None,
            dec_key: (0, 0, 0),
            rs: Vec::new(),
            rs_rate: 0,
            channels: 0,
            out: Vec::new(),
            scratch: Vec::new(),
            frames: 0,
            errors: 0,
            stream_rate: 0,
            stream_channels: 0,
            pts: None,
        }
    }

    pub fn codec(&self) -> AudioCodec {
        self.codec
    }

    /// Data was lost: drop the partial frame.
    pub fn loss(&mut self) {
        self.buf.clear();
    }

    /// Elementary stream bytes of one PES packet, with its PTS.
    pub fn push(&mut self, es: &[u8], pts: Option<f64>) {
        if self.codec == AudioCodec::Unsupported {
            return;
        }
        if pts.is_some() {
            self.pts = pts;
        }
        self.buf.extend_from_slice(es);
        if self.buf.len() > 1 << 20 {
            self.buf.clear();
            return;
        }
        let mut pos = 0;
        loop {
            let rest = &self.buf[pos..];
            if rest.len() < 9 {
                break;
            }
            let found = match self.codec {
                AudioCodec::Mpeg => {
                    mpa_header(rest).map(|h| (h.frame_len, 0, None, (h.rate, h.channels, h.layer)))
                }
                _ => adts_header(rest)
                    .map(|(l, hdr, asc, r, c, blocks)| (l, hdr, Some((asc, blocks)), (r, c, 0))),
            };
            let Some((len, hdr, asc, key)) = found else {
                pos += 1;
                continue;
            };
            if !(4..=8192).contains(&len) {
                pos += 1;
                continue;
            }
            if rest.len() < len {
                break;
            }
            // the next frame must follow (when it is already here)
            if rest.len() >= len + 2 && !(rest[len] == 0xFF && rest[len + 1] & 0xE0 == 0xE0) {
                pos += 1;
                continue;
            }
            let frame = rest[..len].to_vec();
            pos += len;
            match asc {
                Some((asc, blocks)) => {
                    if blocks == 1 {
                        self.decode(&frame[hdr..], key, Some(asc));
                    }
                }
                None => self.decode(&frame, key, None),
            }
        }
        self.buf.drain(..pos);
    }

    fn decode(&mut self, data: &[u8], key: (u32, u8, u8), asc: Option<[u8; 2]>) {
        if self.dec.is_none() || self.dec_key != key {
            let mut p = AudioCodecParameters::new();
            p.sample_rate = Some(key.0);
            p.channels = Some(if key.1 == 1 {
                Channels::Positioned(symphonia::core::audio::Position::FRONT_CENTER)
            } else {
                stereo()
            });
            let opts = AudioDecoderOptions::default();
            let d: Option<Box<dyn SymDecoder>> = match asc {
                Some(a) => {
                    p.codec = CODEC_ID_AAC;
                    p.extra_data = Some(Box::new(a));
                    AacDecoder::try_new(&p, &opts)
                        .ok()
                        .map(|d| Box::new(d) as Box<dyn SymDecoder>)
                }
                None => {
                    p.codec = match key.2 {
                        1 => CODEC_ID_MP1,
                        3 => CODEC_ID_MP3,
                        _ => CODEC_ID_MP2,
                    };
                    MpaDecoder::try_new(&p, &opts)
                        .ok()
                        .map(|d| Box::new(d) as Box<dyn SymDecoder>)
                }
            };
            self.dec = d;
            self.dec_key = key;
            if self.dec.is_none() {
                self.errors += 1;
                return;
            }
        }
        let Some(dec) = self.dec.as_mut() else { return };
        let pkt = Packet::new(0, Timestamp::new(0), Duration::new(0), data.to_vec());
        let (rate, ch) = match dec.decode(&pkt) {
            Ok(buf) => {
                let rate = buf.spec().rate();
                let ch = buf.spec().channels().count();
                buf.copy_to_vec_interleaved::<f32>(&mut self.scratch);
                (rate, ch)
            }
            Err(_) => {
                self.errors += 1;
                return;
            }
        };
        if ch == 0 || rate == 0 {
            return;
        }
        self.frames += 1;
        self.stream_rate = rate;
        self.stream_channels = ch.min(255) as u8;
        let out_ch: u16 = if ch == 1 { 1 } else { 2 };
        if out_ch != self.channels || rate != self.rs_rate {
            self.out.clear();
            self.channels = out_ch;
            self.rs_rate = rate;
            self.rs = (0..out_ch)
                .map(|_| AudioResampler::new(rate as f64, OUT_RATE as f64))
                .collect();
        }
        // down-mix to mono or stereo (more channels: front left / right with the centre)
        let frames = self.scratch.len() / ch;
        let mut planes: Vec<Vec<f32>> = vec![Vec::with_capacity(frames); out_ch as usize];
        for f in self.scratch.chunks_exact(ch) {
            let clean = |v: f32| {
                if v.is_finite() {
                    v.clamp(-1.0, 1.0)
                } else {
                    0.0
                }
            };
            if ch == 1 {
                planes[0].push(clean(f[0]));
            } else if ch == 2 {
                planes[0].push(clean(f[0]));
                planes[1].push(clean(f[1]));
            } else {
                let c = f[2] * 0.707;
                planes[0].push(clean((f[0] + c) * 0.7));
                planes[1].push(clean((f[1] + c) * 0.7));
            }
        }
        let mut res: Vec<Vec<f32>> = Vec::with_capacity(planes.len());
        for (k, pl) in planes.iter().enumerate() {
            let mut o = Vec::new();
            if rate == OUT_RATE {
                o.extend_from_slice(pl);
            } else {
                self.rs[k].process(pl, &mut o);
            }
            res.push(o);
        }
        let n = res.iter().map(|v| v.len()).min().unwrap_or(0);
        for i in 0..n {
            for r in &res {
                self.out.push(r[i]);
            }
        }
        if self.out.len() > MAX_OUT {
            let cut = (self.out.len() - MAX_OUT) / out_ch as usize * out_ch as usize;
            self.out.drain(..cut);
        }
    }

    /// Output channels (1 or 2; 0 before the first frame).
    pub fn channels(&self) -> u16 {
        self.channels
    }

    /// Take the 48 kHz interleaved samples decoded so far.
    pub fn take(&mut self) -> Vec<f32> {
        std::mem::take(&mut self.out)
    }

    /// Samples waiting.
    pub fn pending(&self) -> usize {
        self.out.len()
    }
}

fn stereo() -> Channels {
    use symphonia::core::audio::Position;
    Channels::Positioned(Position::FRONT_LEFT | Position::FRONT_RIGHT)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mpa_headers() {
        // MPEG-1 layer II, 128 kbps, 48 kHz, mono
        let h = mpa_header(&[0xFF, 0xFD, 0x84, 0xC0]).unwrap();
        assert_eq!(
            (h.layer, h.version, h.rate, h.kbps, h.channels, h.frame_len),
            (2, 1, 48000, 128, 1, 384)
        );
        assert!(mpa_header(&[0xFF, 0xFD, 0xF4, 0xC0]).is_none());
        assert!(mpa_header(&[0, 0, 0, 0]).is_none());
        let (len, hdr, asc, rate, cc, blocks) =
            adts_header(&[0xFF, 0xF1, 0x4C, 0x80, 0x2E, 0x7F, 0xFC]).unwrap();
        assert_eq!((hdr, rate, cc, blocks), (7, 48000, 2, 1));
        assert_eq!(asc, [0x11, 0x90]);
        assert_eq!(len, 0x2E << 3 | 3);
    }

    #[test]
    fn junk_does_not_panic() {
        for c in [AudioCodec::Mpeg, AudioCodec::AdtsAac] {
            let mut d = AudioDecoder::new(c);
            let mut x = 12345u32;
            let junk: Vec<u8> = (0..100_000)
                .map(|_| {
                    x ^= x << 13;
                    x ^= x >> 17;
                    x ^= x << 5;
                    if x.is_multiple_of(7) { 0xFF } else { x as u8 }
                })
                .collect();
            for ch in junk.chunks(1000) {
                d.push(ch, None);
            }
            let _ = d.take();
        }
    }
}
