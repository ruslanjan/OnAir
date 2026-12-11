// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DRM audio: the audio super frames of an audio stream split into their frames (AAC: clause 5.4, xHE-AAC: clause 5.3.1). No pure Rust decoder
//! reads the DRM variants of these codecs (AAC with a 960 sample transform, error resilient syntax and codeword reordering; HE-AAC SBR; USAC),
//! so no sound is made: what comes out is the metadata of every frame (size, CRC result), which the receiver counts and reports.

use crate::msg::{crc8_bytes, crc16_bytes};
use rusty_air_sdr_drm::aac::{AacInfo, MAX_FRAMES, num_frames, super_frame_parse};

/// One audio frame of a super frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AudioFrame {
    pub bytes: Vec<u8>,
    /// AAC: the CRC byte of the super frame (it covers side information this port does not parse, so it is not checked); xHE-AAC: the CRC-16 result.
    pub crc: u8,
    pub crc_ok: Option<bool>,
}

/// AAC: split a logical frame (`len_a` bytes in part A) into its audio frames. `None` when the super frame structure is broken.
pub fn aac_frames(lf: &[u8], len_a: usize, mode_e: bool, rate_hz: i32) -> Option<Vec<AudioFrame>> {
    let n = num_frames(mode_e, rate_hz);
    if n <= 0 || n as usize > MAX_FRAMES {
        return None;
    }
    let mut info = AacInfo::default();
    let mut buf = vec![0u8; lf.len()];
    if !super_frame_parse(lf, len_a as i32, n, &mut info, &mut buf) {
        return None;
    }
    let mut at = 0usize;
    let mut out = Vec::with_capacity(n as usize);
    for i in 0..n as usize {
        let l = info.frame_len[i] as usize;
        out.push(AudioFrame {
            bytes: buf.get(at..at + l)?.to_vec(),
            crc: info.crc[i],
            crc_ok: None,
        });
        at += l;
    }
    Some(out)
}

/// The xHE-AAC audio super frame parser (clause 5.3.1): header (border count, reservoir, CRC-8), payload, directory of frame borders at the end.
/// It keeps the bytes of the frame in progress across super frames.
#[derive(Default)]
pub struct XheParser {
    buf: Vec<u8>,
    in_frame: bool,
    tail: Vec<u8>,
}

impl XheParser {
    pub fn reset(&mut self) {
        *self = XheParser::default();
    }

    /// The frames that complete; `None` when the header CRC or the directory is broken (the frame in progress is dropped).
    pub fn parse(&mut self, d: &[u8]) -> Option<Vec<AudioFrame>> {
        let len = d.len();
        if len < 2 || crc8_bytes(&d[..1]) != d[1] {
            self.reset();
            return None;
        }
        let b = (d[0] >> 4) as usize;
        let Some(payload) = len.checked_sub(2 + 2 * b) else {
            self.reset();
            return None;
        };
        let mut raw = Vec::new();
        let mut reps = Vec::new();
        for k in 0..b {
            let off = len - 2 * (k + 1);
            let e = ((d[off] as usize) << 8) | d[off + 1] as usize;
            raw.push(e >> 4);
            reps.push(e & 15);
        }
        if reps.contains(&b) {
            raw = raw
                .iter()
                .zip(&reps)
                .filter(|(_, r)| **r == b)
                .map(|(v, _)| *v)
                .collect();
        }
        let mut comb = if self.in_frame {
            std::mem::take(&mut self.buf)
        } else {
            self.tail.clone()
        };
        let base = comb.len() as i64;
        comb.extend_from_slice(&d[2..2 + payload]);
        let mut border = Vec::new();
        let mut prev = -1i64;
        for v in raw {
            let pos = match v {
                0xFFF => base - 1,
                0xFFE => base - 2,
                _ => base + v as i64,
            };
            if pos < 0 {
                continue;
            }
            if pos > comb.len() as i64 || pos <= prev {
                self.reset();
                return None;
            }
            border.push(pos as usize);
            prev = pos;
        }
        self.tail = comb[comb.len().saturating_sub(2)..].to_vec();
        let mut frames = Vec::new();
        let emit = |from: usize, to: usize, frames: &mut Vec<AudioFrame>| {
            if to < from + 3 {
                return;
            }
            let au = comb[from..to - 2].to_vec();
            let ok = crc16_bytes(&au) == ((comb[to - 2] as u16) << 8 | comb[to - 1] as u16);
            frames.push(AudioFrame {
                bytes: au,
                crc: 0,
                crc_ok: Some(ok),
            });
        };
        if border.is_empty() {
            if self.in_frame {
                self.buf = comb;
                if self.buf.len() > 8192 {
                    self.buf.clear();
                    self.in_frame = false;
                }
            }
            return Some(frames);
        }
        if self.in_frame {
            emit(0, border[0], &mut frames);
        }
        for w in border.windows(2) {
            emit(w[0], w[1], &mut frames);
        }
        self.buf = comb[*border.last()?..].to_vec();
        self.in_frame = true;
        Some(frames)
    }
}

/// The transmitter side of the xHE-AAC super frame: access units in, super frames of a fixed length out.
#[derive(Default)]
pub struct XhePacker {
    q: Vec<u8>,
    starts: Vec<usize>,
    delayed: usize,
}

impl XhePacker {
    pub fn push(&mut self, au: &[u8]) {
        if au.is_empty() {
            return;
        }
        self.starts.push(self.q.len());
        self.q.extend_from_slice(au);
        self.q.extend_from_slice(&crc16_bytes(au).to_be_bytes());
    }
    pub fn queued(&self) -> usize {
        self.q.len()
    }
    /// A super frame of `len` bytes, `None` when not enough is queued or no directory fits.
    pub fn pack(&mut self, len: usize) -> Option<Vec<u8>> {
        if len < 4 || self.q.len() < len {
            return None;
        }
        for b in 0..=15usize {
            let Some(payload) = len.checked_sub(2 + 2 * b) else {
                break;
            };
            if !(2..0xFFE).contains(&payload) {
                break;
            }
            let mut now = Vec::new();
            let mut last = None;
            for &s in &self.starts {
                if s >= payload {
                    break;
                }
                if s < payload - 2 {
                    now.push(s);
                } else {
                    last = Some(s);
                }
            }
            let base = (self.delayed > 0) as usize + now.len();
            let declare_last = if base == b {
                false
            } else if last.is_some() && base + 1 == b {
                true
            } else {
                continue;
            };
            if declare_last {
                now.extend(last);
            }
            let mut out = vec![(b << 4) as u8];
            out.push(crc8_bytes(&out));
            out.extend_from_slice(&self.q[..payload]);
            let mut idx = Vec::new();
            if self.delayed > 0 {
                idx.push(if self.delayed == 1 { 0xFFF } else { 0xFFE });
            }
            idx.extend(now.iter().copied());
            for &v in idx.iter().rev() {
                let e = ((v << 4) | b) as u16;
                out.extend_from_slice(&e.to_be_bytes());
            }
            self.delayed = match (declare_last, last) {
                (false, Some(l)) => payload - l,
                _ => 0,
            };
            self.q.drain(..payload);
            self.starts = self
                .starts
                .iter()
                .filter(|&&s| s >= payload)
                .map(|s| s - payload)
                .collect();
            return Some(out);
        }
        None
    }
}
