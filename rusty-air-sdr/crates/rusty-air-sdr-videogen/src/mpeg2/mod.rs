// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A small MPEG-2 video encoder (ISO/IEC 13818-2, Main Profile, progressive 4:2:0) in pure Rust, made for test
//! pictures on small computers. There is no motion search: an I-picture starts each GOP, and a P-picture sends only
//! the macroblocks that changed, intra coded. A still picture thus costs almost nothing between the I-pictures, and
//! the rows of an I-picture that did not change are taken from a cache. The rate control keeps to the bitrate with
//! the quantiser, and when that is not enough it repeats the last picture.

mod bits;
mod dct;
mod slice;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_ffmpeg;
mod vlc;

use crate::picture::Yuv;
use bits::BitWriter;
use slice::{Quant, RowJob, encode_row};

/// The coarsest step of the rate control: quantiser_scale_code 31 and the DC coefficients only.
pub const MAX_LEVEL: u8 = 32;
/// The encoder may run this far ahead of the bitrate (seconds of video bitrate); the muxer delays the pictures
/// longer than this, so a large I-picture arrives in time.
pub const BUFFER_SECONDS: f64 = 0.5;

#[derive(Clone, Debug, PartialEq)]
pub struct EncoderConfig {
    pub width: usize,
    pub height: usize,
    /// frame_rate_code and the extension n, d (see `params::mpeg2_frame_rate`), and the rate they give.
    pub rate_code: (u8, u8, u8),
    pub fps: f64,
    /// bit/s.
    pub bitrate: f64,
    /// Pictures from one sequence header to the next (an I-picture starts each).
    pub gop_frames: u32,
    /// Every picture is an I-picture.
    pub intra_only: bool,
}

/// One coded picture.
#[derive(Clone, Debug, Default)]
pub struct Encoded {
    pub data: Vec<u8>,
    /// An I-picture with a sequence header in front.
    pub key: bool,
    /// The step of the rate control that was used (1 = finest .. 32).
    pub level: u8,
    /// The picture did not fit: the last one is shown again.
    pub repeated: bool,
}

struct CachedRow {
    hash: u64,
    level: u8,
    bytes: Vec<u8>,
}

pub struct Encoder {
    cfg: EncoderConfig,
    reference: Yuv,
    have_ref: bool,
    /// The step of a key picture after P-pictures that changed little (a still picture).
    level: u8,
    /// The step of every other picture.
    level_p: u8,
    /// The last P-picture changed most of the picture (always true when every picture is an I-picture).
    moving: bool,
    /// Bits made that the bitrate has not carried yet.
    backlog: f64,
    gop_pos: u32,
    temporal: u32,
    frames: u64,
    cache: Vec<Option<CachedRow>>,
    #[cfg(test)]
    pub(crate) escape_only: bool,
    /// Tests: this step for every picture, whatever its size.
    #[cfg(test)]
    pub(crate) fixed_level: Option<u8>,
}

fn row_hash(f: &Yuv, row: usize) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |d: &[u8]| {
        let mut c = d.chunks_exact(8);
        for k in &mut c {
            let v = u64::from_le_bytes(k.try_into().unwrap_or([0; 8]));
            h = (h ^ v).wrapping_mul(0x0000_0100_0000_01B3).rotate_left(29);
        }
        for b in c.remainder() {
            h = (h ^ *b as u64).wrapping_mul(0x0000_0100_0000_01B3);
        }
    };
    let (y0, y1) = (row * 16, (row * 16 + 16).min(f.h));
    eat(&f.y[y0 * f.w..y1 * f.w]);
    let cw = f.w / 2;
    eat(&f.u[y0 / 2 * cw..y1 / 2 * cw]);
    eat(&f.v[y0 / 2 * cw..y1 / 2 * cw]);
    h
}

impl Encoder {
    pub fn new(cfg: EncoderConfig) -> Self {
        let rows = cfg.height.div_ceil(16);
        Encoder {
            reference: Yuv::new(cfg.width, cfg.height),
            have_ref: false,
            level: 6,
            level_p: 6,
            moving: cfg.intra_only,
            backlog: 0.0,
            gop_pos: 0,
            temporal: 0,
            frames: 0,
            cache: (0..rows).map(|_| None).collect(),
            #[cfg(test)]
            escape_only: false,
            #[cfg(test)]
            fixed_level: None,
            cfg,
        }
    }

    pub fn config(&self) -> &EncoderConfig {
        &self.cfg
    }

    fn escape(&self) -> bool {
        #[cfg(test)]
        return self.escape_only;
        #[cfg(not(test))]
        false
    }

    fn sequence_headers(&self, w: &mut BitWriter) {
        let c = &self.cfg;
        let (level, vbv) =
            if c.width <= 720 && c.height <= 576 && c.fps <= 30.0 && c.bitrate <= 15e6 {
                (0x8, 112u32) // Main Level
            } else if c.width <= 1440 && c.height <= 1152 && c.bitrate <= 60e6 {
                (0x6, 448) // High 1440 Level
            } else {
                (0x4, 597) // High Level
            };
        let rate = ((c.bitrate / 400.0).ceil() as u32).max(1);
        w.start_code(0xB3);
        w.put(c.width as u32 & 0xFFF, 12);
        w.put(c.height as u32 & 0xFFF, 12);
        w.put(1, 4); // square samples
        w.put(c.rate_code.0 as u32, 4);
        w.put(rate & 0x3FFFF, 18);
        w.put(1, 1);
        w.put(vbv & 0x3FF, 10);
        w.put(0, 3); // constrained_parameters_flag, no quantiser matrices
        w.start_code(0xB5);
        w.put(1, 4); // sequence extension
        w.put(0x40 | level, 8); // Main Profile
        w.put(1, 1); // progressive_sequence
        w.put(1, 2); // 4:2:0
        w.put((c.width >> 12) as u32, 2);
        w.put((c.height >> 12) as u32, 2);
        w.put(rate >> 18, 12);
        w.put(1, 1);
        w.put(vbv >> 10, 8);
        w.put(0, 1); // low_delay
        w.put(c.rate_code.1 as u32, 2);
        w.put(c.rate_code.2 as u32, 5);
        // group of pictures header with the time code of this picture
        let per_sec = (c.fps.round() as u64).max(1);
        let secs = self.frames / per_sec;
        w.start_code(0xB8);
        w.put(0, 1);
        w.put((secs / 3600 % 24) as u32, 5);
        w.put((secs / 60 % 60) as u32, 6);
        w.put(1, 1);
        w.put((secs % 60) as u32, 6);
        w.put((self.frames % per_sec).min(59) as u32, 6);
        w.put(1, 1); // closed_gop
        w.put(0, 1);
    }

    fn picture_headers(&self, w: &mut BitWriter, intra: bool) {
        w.start_code(0x00);
        w.put(self.temporal & 0x3FF, 10);
        w.put(if intra { 1 } else { 2 }, 3);
        w.put(0xFFFF, 16); // vbv_delay: variable bitrate
        if !intra {
            w.put(0b0111, 4); // full_pel_forward_vector 0, forward_f_code 7
        }
        w.put(0, 1);
        w.start_code(0xB5);
        w.put(8, 4); // picture coding extension
        w.put(if intra { 0xFF } else { 0x11 }, 8); // forward f_codes
        w.put(0xFF, 8); // backward f_codes
        w.put(0, 2); // intra_dc_precision: 8 bits
        w.put(3, 2); // frame picture
        w.put(0, 1); // top_field_first
        w.put(1, 1); // frame_pred_frame_dct
        w.put(0, 4); // concealment vectors, q_scale_type, intra_vlc_format, alternate_scan
        w.put(0, 1); // repeat_first_field
        w.put(1, 1); // chroma_420_type
        w.put(1, 1); // progressive_frame
        w.put(0, 1); // composite_display_flag
    }

    /// The picture at `level`: (bytes, intra coded macroblocks).
    fn code(
        &mut self,
        f: &Yuv,
        intra: bool,
        key: bool,
        repeat: bool,
        level: u8,
    ) -> (Vec<u8>, usize) {
        let mut w = BitWriter::with_capacity(f.w * f.h / 8);
        if key {
            self.sequence_headers(&mut w);
        }
        self.picture_headers(&mut w, intra);
        let quant = Quant::new(level);
        let escape_only = self.escape();
        let mut coded = 0;
        for row in 0..f.h.div_ceil(16) {
            let hash = if intra { row_hash(f, row) } else { 0 };
            if intra
                && let Some(c) = &self.cache[row]
                && c.hash == hash
                && c.level == level
            {
                w.align();
                w.buf.extend_from_slice(&c.bytes);
                coded += f.w.div_ceil(16);
                continue;
            }
            let reference = if intra || repeat {
                None
            } else {
                Some(&self.reference)
            };
            let start = {
                w.align();
                w.buf.len()
            };
            coded += encode_row(
                &RowJob {
                    cur: f,
                    reference,
                    repeat,
                    row,
                    quant: &quant,
                    escape_only,
                },
                &mut w,
            );
            if intra {
                self.cache[row] = Some(CachedRow {
                    hash,
                    level,
                    bytes: w.buf[start..].to_vec(),
                });
            }
        }
        (w.buf, coded)
    }

    /// The next picture. `f` must have the size of the configuration.
    pub fn encode(&mut self, f: &Yuv) -> Encoded {
        assert!(
            f.w == self.cfg.width && f.h == self.cfg.height,
            "picture size"
        );
        let c = self.cfg.clone();
        let key = !self.have_ref || self.gop_pos == 0;
        let intra = key || c.intra_only;
        if key {
            self.temporal = 0;
        }
        let avg = c.bitrate / c.fps;
        let room = c.bitrate * BUFFER_SECONDS;
        // A key picture of a picture that stands still may use the room that is free (it then gets most of the
        // bits); every other picture gets its share of the bitrate.
        let burst = key && !self.moving;
        let target = if burst {
            avg.max(0.8 * room - self.backlog)
        } else {
            avg
        };
        let allowed = avg.max(room - self.backlog + avg);
        #[cfg(test)]
        let allowed = if self.fixed_level.is_some() {
            f64::MAX
        } else {
            allowed
        };
        let total_mbs = f.w.div_ceil(16) * f.h.div_ceil(16);
        let mut level = if burst {
            self.level
        } else {
            self.level_p.max(self.level)
        };
        #[cfg(test)]
        if let Some(l) = self.fixed_level {
            level = l;
        }
        let (mut data, mut coded) = self.code(f, intra, key, false, level);
        let mut repeated = false;
        while data.len() as f64 * 8.0 > allowed {
            if level >= MAX_LEVEL {
                if self.have_ref {
                    // nothing fits: show the last picture again, and send this one when there is room
                    (data, coded) = self.code(f, false, false, true, level);
                    repeated = true;
                }
                break;
            }
            let bits = data.len() as f64 * 8.0;
            level =
                ((level as f64 * bits / (0.9 * allowed)).ceil() as u8).clamp(level + 1, MAX_LEVEL);
            (data, coded) = self.code(f, intra, key, false, level);
        }
        let bits = data.len() as f64 * 8.0;
        self.backlog = (self.backlog + bits - avg).max(0.0);
        self.frames += 1;
        self.temporal += 1;
        if repeated {
            // the GOP position stays, so a key picture that did not fit is tried again
            return Encoded {
                data,
                key: false,
                level,
                repeated,
            };
        }
        // follow the target with the next picture of this kind: finer when there is room, coarser when not
        let mut next = level;
        if coded * 2 >= total_mbs {
            let ratio = bits / target;
            if !(0.6..=1.0).contains(&ratio) {
                next = ((level as f64 * ratio / 0.8).ceil() as u8).clamp(1, MAX_LEVEL);
            }
        } else if bits < 0.5 * allowed {
            next = level.saturating_sub(1).max(1); // a small change: back towards the step of the key pictures
        }
        if burst {
            self.level = next;
        } else {
            self.level_p = next;
        }
        if !intra {
            self.moving = coded * 2 >= total_mbs;
        }
        self.reference.y.copy_from_slice(&f.y);
        self.reference.u.copy_from_slice(&f.u);
        self.reference.v.copy_from_slice(&f.v);
        self.have_ref = true;
        self.gop_pos = (self.gop_pos + 1) % c.gop_frames.max(1);
        Encoded {
            data,
            key,
            level,
            repeated,
        }
    }
}
