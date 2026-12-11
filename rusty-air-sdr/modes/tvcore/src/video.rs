// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pictures of the player. H.264 is decoded with the `openh264` crate behind the cargo feature `video` (it builds
//! Cisco's bundled C source). MPEG-2, HEVC and AVS video have no workable pure Rust decoder and are not decoded.
//! Pictures come out as RGBA [`ImageOut`]s (key "video") of at most [`MAX_WIDTH`] pixels and about
//! [`MAX_FPS`] frames per second.

use rusty_air_sdr_core::ImageOut;

/// Widest picture handed out (larger ones are scaled down).
pub const MAX_WIDTH: u32 = 960;
/// Pictures per second handed out at most.
pub const MAX_FPS: f64 = 10.0;

/// The codecs the player knows of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VideoCodec {
    H264,
    Hevc,
    Mpeg2,
    Other,
}

impl VideoCodec {
    pub fn from_codec_name(n: &str) -> VideoCodec {
        match n {
            "H.264" => VideoCodec::H264,
            "HEVC" => VideoCodec::Hevc,
            "MPEG-2" | "MPEG-1 video" => VideoCodec::Mpeg2,
            _ => VideoCodec::Other,
        }
    }
}

/// True when this build decodes `codec`.
pub fn can_decode(codec: VideoCodec) -> bool {
    cfg!(feature = "video") && codec == VideoCodec::H264
}

/// Decodes one video elementary stream into pictures.
pub struct VideoDecoder {
    codec: VideoCodec,
    #[cfg(feature = "video")]
    dec: Option<openh264::decoder::Decoder>,
    last_out: Option<f64>,
    au_count: u64,
    /// Pictures decoded.
    pub frames: u64,
    /// Access units the decoder refused.
    pub errors: u64,
    /// Size of the last decoded picture.
    pub width: u32,
    pub height: u32,
}

impl VideoDecoder {
    pub fn new(codec: VideoCodec) -> Self {
        VideoDecoder {
            codec,
            #[cfg(feature = "video")]
            dec: if codec == VideoCodec::H264 {
                openh264::decoder::Decoder::new().ok()
            } else {
                None
            },
            last_out: None,
            au_count: 0,
            frames: 0,
            errors: 0,
            width: 0,
            height: 0,
        }
    }

    pub fn codec(&self) -> VideoCodec {
        self.codec
    }

    /// One access unit (a PES payload) with its PTS; a picture when one is due.
    pub fn push(&mut self, au: &[u8], pts: Option<f64>, title: &str) -> Option<ImageOut> {
        self.au_count += 1;
        #[cfg(feature = "video")]
        {
            let dec = self.dec.as_mut()?;
            let pic = match dec.decode(au) {
                Ok(Some(yuv)) => {
                    use openh264::formats::YUVSource;
                    let (w, h) = yuv.dimensions();
                    if w == 0 || h == 0 || w > 8192 || h > 8192 {
                        return None;
                    }
                    self.frames += 1;
                    self.width = w as u32;
                    self.height = h as u32;
                    let due = match (pts, self.last_out) {
                        (Some(p), Some(l)) => !(0.0..1.0 / MAX_FPS - 0.005).contains(&(p - l)),
                        _ => true,
                    };
                    if !due {
                        return None;
                    }
                    let mut rgba = vec![0u8; w * h * 4];
                    yuv.write_rgba8(&mut rgba);
                    Some((w, h, rgba))
                }
                Ok(None) => None,
                Err(_) => {
                    self.errors += 1;
                    None
                }
            };
            let (w, h, rgba) = pic?;
            self.last_out = pts.or(self.last_out);
            let (ow, oh, out) = scale(w, h, &rgba);
            Some(ImageOut {
                key: "video".into(),
                title: title.into(),
                width: ow,
                height: oh,
                rgba: out,
                partial: false,
            })
        }
        #[cfg(not(feature = "video"))]
        {
            let _ = (au, pts, title, self.last_out);
            None
        }
    }
}

/// Scale an RGBA picture down to at most [`MAX_WIDTH`] wide (box filter), keeping the aspect.
pub fn scale(w: usize, h: usize, rgba: &[u8]) -> (u32, u32, Vec<u8>) {
    if w <= MAX_WIDTH as usize || w == 0 || h == 0 {
        return (w as u32, h as u32, rgba.to_vec());
    }
    let ow = MAX_WIDTH as usize;
    let oh = (h * ow / w).max(1);
    let mut out = vec![0u8; ow * oh * 4];
    for y in 0..oh {
        let y0 = y * h / oh;
        let y1 = ((y + 1) * h / oh).max(y0 + 1).min(h);
        for x in 0..ow {
            let x0 = x * w / ow;
            let x1 = ((x + 1) * w / ow).max(x0 + 1).min(w);
            let mut acc = [0u32; 4];
            let mut n = 0u32;
            for yy in y0..y1 {
                for xx in x0..x1 {
                    let i = (yy * w + xx) * 4;
                    if i + 4 <= rgba.len() {
                        for c in 0..4 {
                            acc[c] += rgba[i + c] as u32;
                        }
                        n += 1;
                    }
                }
            }
            let n = n.max(1);
            let o = (y * ow + x) * 4;
            for c in 0..4 {
                out[o + c] = (acc[c] / n) as u8;
            }
        }
    }
    (ow as u32, oh as u32, out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaling() {
        let (w, h, p) = scale(1920, 1080, &vec![200u8; 1920 * 1080 * 4]);
        assert_eq!((w, h), (960, 540));
        assert!(p.iter().all(|&v| v == 200));
        assert_eq!(scale(640, 480, &[1u8; 640 * 480 * 4]).0, 640);
        assert!(!can_decode(VideoCodec::Mpeg2));
    }
}
