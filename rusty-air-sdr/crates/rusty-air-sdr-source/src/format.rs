// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sample formats of IQ files and their conversion to and from `Complex32`.

use rusty_air_sdr_core::Complex32;
use std::fmt;

/// The sample format of an IQ file. Each sample is an I value followed by a Q value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IqFormat {
    /// Unsigned 8-bit (RTL-SDR, rtl_sdr output), 127.5 is zero.
    Cu8,
    /// Signed 8-bit (HackRF).
    Cs8,
    /// Signed 16-bit.
    Ci16 { big_endian: bool },
    /// Unsigned 16-bit, 32767.5 is zero.
    Cu16 { big_endian: bool },
    /// 32-bit float.
    Cf32 { big_endian: bool },
}

impl IqFormat {
    pub const CI16: IqFormat = IqFormat::Ci16 { big_endian: false };
    pub const CU16: IqFormat = IqFormat::Cu16 { big_endian: false };
    pub const CF32: IqFormat = IqFormat::Cf32 { big_endian: false };

    /// Bytes of one complex sample.
    pub fn bytes_per_sample(self) -> usize {
        match self {
            IqFormat::Cu8 | IqFormat::Cs8 => 2,
            IqFormat::Ci16 { .. } | IqFormat::Cu16 { .. } => 4,
            IqFormat::Cf32 { .. } => 8,
        }
    }

    /// Short name, as in file extensions ("cu8", "ci16", "cf32_be", ...).
    pub fn name(self) -> &'static str {
        match self {
            IqFormat::Cu8 => "cu8",
            IqFormat::Cs8 => "cs8",
            IqFormat::Ci16 { big_endian: false } => "ci16",
            IqFormat::Ci16 { big_endian: true } => "ci16_be",
            IqFormat::Cu16 { big_endian: false } => "cu16",
            IqFormat::Cu16 { big_endian: true } => "cu16_be",
            IqFormat::Cf32 { big_endian: false } => "cf32",
            IqFormat::Cf32 { big_endian: true } => "cf32_be",
        }
    }

    /// The SigMF `core:datatype` of this format.
    pub fn sigmf_datatype(self) -> &'static str {
        match self {
            IqFormat::Cu8 => "cu8",
            IqFormat::Cs8 => "ci8",
            IqFormat::Ci16 { big_endian: false } => "ci16_le",
            IqFormat::Ci16 { big_endian: true } => "ci16_be",
            IqFormat::Cu16 { big_endian: false } => "cu16_le",
            IqFormat::Cu16 { big_endian: true } => "cu16_be",
            IqFormat::Cf32 { big_endian: false } => "cf32_le",
            IqFormat::Cf32 { big_endian: true } => "cf32_be",
        }
    }

    /// Parses a SigMF `core:datatype` ("cf32_le", "ci16_be", "cu8", ...). Real
    /// types (`r...`) are not IQ and return None.
    pub fn from_sigmf_datatype(dt: &str) -> Option<IqFormat> {
        let d = dt.trim().to_ascii_lowercase();
        let (base, be) = if let Some(b) = d.strip_suffix("_be") {
            (b, true)
        } else if let Some(b) = d.strip_suffix("_le") {
            (b, false)
        } else {
            (d.as_str(), false)
        };
        match base {
            "cu8" => Some(IqFormat::Cu8),
            "ci8" | "cs8" => Some(IqFormat::Cs8),
            "ci16" | "cs16" => Some(IqFormat::Ci16 { big_endian: be }),
            "cu16" => Some(IqFormat::Cu16 { big_endian: be }),
            "cf32" | "fc32" => Some(IqFormat::Cf32 { big_endian: be }),
            _ => None,
        }
    }

    /// The format that a file extension names (case ignored), little endian.
    pub fn from_extension(ext: &str) -> Option<IqFormat> {
        match ext.to_ascii_lowercase().as_str() {
            "cu8" | "u8" => Some(IqFormat::Cu8),
            "cs8" | "ci8" | "s8" => Some(IqFormat::Cs8),
            "cs16" | "ci16" | "s16" => Some(IqFormat::CI16),
            "cu16" | "u16" => Some(IqFormat::CU16),
            "cf32" | "fc32" | "cfile" => Some(IqFormat::CF32),
            _ => None,
        }
    }

    /// Converts whole samples of `raw` into `out`. Converts
    /// `min(raw.len() / bytes_per_sample, out.len())` samples and returns that count.
    pub fn decode(self, raw: &[u8], out: &mut [Complex32]) -> usize {
        let bps = self.bytes_per_sample();
        let n = (raw.len() / bps).min(out.len());
        let chunks = raw.chunks_exact(bps).take(n);
        match self {
            IqFormat::Cu8 => {
                for (o, c) in out.iter_mut().zip(chunks) {
                    *o = Complex32::new(
                        (f32::from(c[0]) - 127.5) / 127.5,
                        (f32::from(c[1]) - 127.5) / 127.5,
                    );
                }
            }
            IqFormat::Cs8 => {
                for (o, c) in out.iter_mut().zip(chunks) {
                    *o = Complex32::new(
                        f32::from(c[0] as i8) / 128.0,
                        f32::from(c[1] as i8) / 128.0,
                    );
                }
            }
            IqFormat::Ci16 { big_endian } => {
                let rd = if big_endian {
                    i16::from_be_bytes
                } else {
                    i16::from_le_bytes
                };
                for (o, c) in out.iter_mut().zip(chunks) {
                    *o = Complex32::new(
                        f32::from(rd([c[0], c[1]])) / 32768.0,
                        f32::from(rd([c[2], c[3]])) / 32768.0,
                    );
                }
            }
            IqFormat::Cu16 { big_endian } => {
                let rd = if big_endian {
                    u16::from_be_bytes
                } else {
                    u16::from_le_bytes
                };
                for (o, c) in out.iter_mut().zip(chunks) {
                    *o = Complex32::new(
                        (f32::from(rd([c[0], c[1]])) - 32767.5) / 32767.5,
                        (f32::from(rd([c[2], c[3]])) - 32767.5) / 32767.5,
                    );
                }
            }
            IqFormat::Cf32 { big_endian } => {
                let rd = if big_endian {
                    f32::from_be_bytes
                } else {
                    f32::from_le_bytes
                };
                for (o, c) in out.iter_mut().zip(chunks) {
                    let i = rd([c[0], c[1], c[2], c[3]]);
                    let q = rd([c[4], c[5], c[6], c[7]]);
                    *o = Complex32::new(i, q);
                }
            }
        }
        n
    }

    /// Appends the bytes of `samples` to `out`. Values are clipped to the
    /// range of the format; NaN and infinities are written as 0.
    pub fn encode(self, samples: &[Complex32], out: &mut Vec<u8>) {
        out.reserve(samples.len() * self.bytes_per_sample());
        let clean = |v: f32| if v.is_finite() { v } else { 0.0 };
        for s in samples {
            let (i, q) = (clean(s.re), clean(s.im));
            match self {
                IqFormat::Cu8 => {
                    let f = |v: f32| (v * 127.5 + 127.5).round().clamp(0.0, 255.0) as u8;
                    out.extend_from_slice(&[f(i), f(q)]);
                }
                IqFormat::Cs8 => {
                    let f = |v: f32| (v * 128.0).round().clamp(-128.0, 127.0) as i8 as u8;
                    out.extend_from_slice(&[f(i), f(q)]);
                }
                IqFormat::Ci16 { big_endian } => {
                    let f = |v: f32| (v * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
                    for v in [f(i), f(q)] {
                        out.extend_from_slice(&if big_endian {
                            v.to_be_bytes()
                        } else {
                            v.to_le_bytes()
                        });
                    }
                }
                IqFormat::Cu16 { big_endian } => {
                    let f = |v: f32| (v * 32767.5 + 32767.5).round().clamp(0.0, 65535.0) as u16;
                    for v in [f(i), f(q)] {
                        out.extend_from_slice(&if big_endian {
                            v.to_be_bytes()
                        } else {
                            v.to_le_bytes()
                        });
                    }
                }
                IqFormat::Cf32 { big_endian } => {
                    for v in [i, q] {
                        out.extend_from_slice(&if big_endian {
                            v.to_be_bytes()
                        } else {
                            v.to_le_bytes()
                        });
                    }
                }
            }
        }
    }
}

impl fmt::Display for IqFormat {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}
