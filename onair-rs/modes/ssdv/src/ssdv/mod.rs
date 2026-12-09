// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSDV pictures (port of C++ core/src/ssdv): 256-byte SSDV packets from balloons and small satellites, checked with
//! their CRC-32 and Reed-Solomon code, the JPEG rebuilt as packets arrive. The packet codec is a translation of
//! fsphil/ssdv (Philip Heron, GPL-3.0-or-later; `codec.rs`) with Phil Karn's Reed-Solomon code (`rs8.rs`).

pub mod codec;
pub mod rs8;
pub mod rx;
pub mod synth;

#[cfg(test)]
mod tests;

use codec::{PKT_SIZE, header};
use std::collections::BTreeMap;

pub use rx::{ID, RATE, SsdvRx};

/// At most this many packets in one picture (2 MB; a 640x480 picture takes about 300).
pub const MAX_PACKETS: usize = 8192;

/// The packets of one picture, by packet id.
#[derive(Clone, Debug, Default)]
pub struct Assembler {
    pk: BTreeMap<u16, [u8; PKT_SIZE]>,
    w: u32,
    h: u32,
    q: u8,
    mcu_count: u32,
    eoi_id: Option<u16>,
}

impl Assembler {
    /// Add a checked packet; false when it is already there.
    pub fn add(&mut self, p: &[u8; PKT_SIZE]) -> bool {
        let i = header(p);
        if self.pk.contains_key(&i.packet_id) || self.pk.len() >= MAX_PACKETS {
            return false;
        }
        self.pk.insert(i.packet_id, *p);
        self.w = i.width;
        self.h = i.height;
        self.q = i.quality;
        self.mcu_count = i.mcu_count;
        if i.eoi {
            self.eoi_id = Some(i.packet_id);
        }
        true
    }
    pub fn width(&self) -> u32 {
        self.w
    }
    pub fn height(&self) -> u32 {
        self.h
    }
    pub fn quality(&self) -> u8 {
        self.q
    }
    pub fn packets(&self) -> usize {
        self.pk.len()
    }
    pub fn last_packet_id(&self) -> Option<u16> {
        self.pk.keys().next_back().copied()
    }
    /// Packets missing up to the last one (the end-of-image one when it came).
    pub fn missing(&self) -> usize {
        let Some(&last) = self.eoi_id.as_ref().or(self.pk.keys().next_back()) else {
            return 0;
        };
        last as usize + 1 - self.pk.range(..=last).count()
    }
    pub fn complete(&self) -> bool {
        self.eoi_id.is_some() && self.missing() == 0
    }
    /// MCU ranges [first, last] that lost packets may have left grey.
    pub fn gap_mcus(&self) -> Vec<(u32, u32)> {
        let mut v = Vec::new();
        if self.pk.is_empty() || self.mcu_count == 0 {
            return v;
        }
        let mut prev: i64 = -1;
        let mut last_mcu = 0u32;
        for (&id, p) in &self.pk {
            let m = u16::from_be_bytes([p[13], p[14]]);
            if id as i64 != prev + 1 && m != 0xFFFF && m as u32 > last_mcu {
                v.push((last_mcu, m as u32 - 1));
            }
            if m != 0xFFFF {
                last_mcu = m as u32;
            }
            prev = id as i64;
        }
        if (self.eoi_id.is_none() || Some(prev as u16) != self.eoi_id)
            && last_mcu + 1 < self.mcu_count
        {
            v.push((last_mcu, self.mcu_count - 1));
        }
        v
    }
    /// The JPEG as far as it goes (missing MCUs grey).
    pub fn jpeg(&self) -> Vec<u8> {
        codec::decode_packets(self.pk.values())
    }
}

/// An RGB picture.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rgb {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
}

/// Decode a JPEG to RGB.
pub fn decode_jpeg(data: &[u8]) -> Option<Rgb> {
    let mut d = jpeg_decoder::Decoder::new(data);
    let px = d.decode().ok()?;
    let info = d.info()?;
    let (w, h) = (info.width as usize, info.height as usize);
    let rgb = match info.pixel_format {
        jpeg_decoder::PixelFormat::RGB24 => px,
        jpeg_decoder::PixelFormat::L8 => px.iter().flat_map(|&v| [v, v, v]).collect(),
        _ => return None,
    };
    (rgb.len() == w * h * 3).then_some(Rgb { w, h, rgb })
}

/// Fill the MCUs lost packets left grey (flat) from the rows above and below, column by column. Returns the count of
/// MCUs filled. `mcu` is the MCU size in pixels.
pub fn fill_gaps(im: &mut Rgb, gaps: &[(u32, u32)], mcu: usize) -> usize {
    if im.w == 0 || im.h == 0 || mcu == 0 || im.rgb.len() != im.w * im.h * 3 {
        return 0;
    }
    let (cols, rows) = (im.w / mcu, im.h / mcu);
    if cols == 0 || rows == 0 {
        return 0;
    }
    let mut hole = vec![false; rows * cols];
    let mut n = 0;
    let at = |x: usize, y: usize| (y * im.w + x) * 3;
    for &(a, b) in gaps {
        for m in a as usize..=(b as usize).min(rows * cols - 1) {
            let (cx, cy) = (m % cols, m / cols);
            // only what the decoder really left empty: flat (a damaged neighbour keeps its detail)
            let (mut sum, mut sq, mut c) = (0.0, 0.0, 0.0);
            for y in cy * mcu..(cy + 1) * mcu {
                for x in cx * mcu..(cx + 1) * mcu {
                    let p = &im.rgb[at(x, y)..at(x, y) + 3];
                    let v = 0.3 * p[0] as f64 + 0.6 * p[1] as f64 + 0.1 * p[2] as f64;
                    sum += v;
                    sq += v * v;
                    c += 1.0;
                }
            }
            if sq / c - (sum / c) * (sum / c) < 9.0 && !hole[cy * cols + cx] {
                hole[cy * cols + cx] = true;
                n += 1;
            }
        }
    }
    for cx in 0..cols {
        for cy in 0..rows {
            if !hole[cy * cols + cx] {
                continue;
            }
            let mut top = cy as i64;
            while top >= 0 && hole[top as usize * cols + cx] {
                top -= 1;
            }
            let mut bot = cy;
            while bot < rows && hole[bot * cols + cx] {
                bot += 1;
            }
            let y0 = if top >= 0 {
                Some((top as usize + 1) * mcu - 1)
            } else {
                None
            };
            let y1 = if bot < rows { Some(bot * mcu) } else { None };
            for x in cx * mcu..(cx + 1) * mcu {
                for y in cy * mcu..(cy + 1) * mcu {
                    for k in 0..3 {
                        let v = match (y0, y1) {
                            (Some(y0), Some(y1)) => {
                                let f = (y - y0) as f64 / (y1 - y0) as f64;
                                (im.rgb[at(x, y0) + k] as f64 * (1.0 - f)
                                    + im.rgb[at(x, y1) + k] as f64 * f)
                                    .round() as u8
                            }
                            (Some(y0), None) => im.rgb[at(x, y0) + k],
                            (None, Some(y1)) => im.rgb[at(x, y1) + k],
                            (None, None) => continue,
                        };
                        im.rgb[at(x, y) + k] = v;
                    }
                }
            }
        }
    }
    n
}

/// The test picture of the C++ generator: colour ramps, a sine pattern, a yellow disc and a blue bar, as JPEG.
pub fn test_jpeg(w: u16, h: u16) -> Vec<u8> {
    let (wu, hu) = (w.max(2) as usize, h.max(2) as usize);
    let mut px = vec![0u8; wu * hu * 3];
    for y in 0..hu {
        for x in 0..wu {
            let p = &mut px[(y * wu + x) * 3..(y * wu + x) * 3 + 3];
            p[0] = (255 * x / (wu - 1)) as u8;
            p[1] = (255 * y / (hu - 1)) as u8;
            p[2] = (128.0 + 100.0 * (0.3 * x as f64).sin() * (0.25 * y as f64).cos()) as u8;
            let (dx, dy) = (x as f64 - 0.65 * wu as f64, y as f64 - 0.4 * hu as f64);
            if dx * dx + dy * dy < (0.2 * hu as f64).powi(2) {
                p.copy_from_slice(&[250, 230, 40]);
            }
            if x > wu / 8 && x < wu / 4 && y > hu / 2 && y < hu * 7 / 8 {
                p.copy_from_slice(&[20, 40, 200]);
            }
        }
    }
    let mut out = Vec::new();
    let mut e = jpeg_encoder::Encoder::new(&mut out, 80);
    e.set_sampling_factor(jpeg_encoder::SamplingFactor::F_2_2);
    if e.encode(&px, wu as u16, hu as u16, jpeg_encoder::ColorType::Rgb)
        .is_err()
    {
        return Vec::new();
    }
    out
}
