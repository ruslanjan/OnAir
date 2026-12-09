// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Frames: decoding the bits after the sync word into a frame (descramble, deinterleave, FEC,
//! length), the check value, the fields with their units and the display template. Port of
//! core/src/modebuilder/frames.cpp.

use crate::def::{CrcKind, Definition, FieldType, LenMode, PayloadKind, parse_fmt};
use crate::stage;

/// One field's value in a decoded frame.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FieldValue {
    pub name: String,
    pub text: String,
    pub units: String,
    /// The scaled value (numbers).
    pub num: f64,
    pub raw: i64,
    pub numeric: bool,
}

/// A decoded frame.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Frame {
    /// From the first sample fed.
    pub time_sec: f64,
    /// The decoded frame (after the sync word), check value included.
    pub bytes: Vec<u8>,
    pub has_crc: bool,
    pub crc_ok: bool,
    pub sync_errors: u32,
    pub fec_corrected: usize,
    pub fec_failed: bool,
    pub payload: String,
    pub snr_db: f64,
    pub fields: Vec<FieldValue>,
    pub display: String,
}

impl Frame {
    pub fn good(&self) -> bool {
        self.crc_ok && !self.fec_failed
    }
}

fn get_bits(b: &[u8], off: usize, w: usize) -> Option<u64> {
    if w == 0 || w > 64 || off + w > b.len() * 8 {
        return None;
    }
    let mut v = 0u64;
    for p in off..off + w {
        v = (v << 1) | u64::from((b[p >> 3] >> (7 - (p & 7))) & 1);
    }
    Some(v)
}

/// Write `w` bits of `v` at bit `off` (big-endian); bits past the end are dropped.
pub fn set_bits(b: &mut [u8], off: usize, w: usize, v: u64) {
    for i in 0..w {
        let p = off + i;
        if p >> 3 >= b.len() {
            return;
        }
        let m = 0x80u8 >> (p & 7);
        if (v >> (w - 1 - i)) & 1 != 0 {
            b[p >> 3] |= m;
        } else {
            b[p >> 3] &= !m;
        }
    }
}

/// (pos, from, to) of the check value in a frame of `len` bytes.
fn crc_geometry(d: &Definition, len: usize) -> (i64, usize, usize) {
    let cb = d.crc_bytes() as i64;
    let len = len as i64;
    let pos = if d.crc_position >= 0 {
        i64::from(d.crc_position)
    } else {
        len - cb
    };
    let to = if !d.crc_to_set || d.crc_to == 0 {
        pos
    } else if d.crc_to > 0 {
        i64::from(d.crc_to)
    } else {
        pos + i64::from(d.crc_to)
    };
    let to = to.clamp(0, len);
    let from = (d.crc_from as i64).clamp(0, to);
    (pos, from as usize, to as usize)
}

fn crc_over(d: &Definition, p: &[u8]) -> u32 {
    match d.crc_kind {
        CrcKind::Sum8 => p.iter().fold(0u32, |s, &b| s + u32::from(b)) & 0xFF,
        CrcKind::Xor8 => u32::from(p.iter().fold(0u8, |s, &b| s ^ b)),
        _ => stage::crc_compute(&d.crc, p),
    }
}

/// (present, ok) of the check value of frame bytes.
pub fn check_crc(d: &Definition, bytes: &[u8]) -> (bool, bool) {
    if d.crc_kind == CrcKind::None {
        return (false, true);
    }
    let cb = d.crc_bytes();
    let (pos, from, to) = crc_geometry(d, bytes.len());
    if pos < 0 || pos as usize + cb > bytes.len() {
        return (true, false);
    }
    let pos = pos as usize;
    let mut got = 0u32;
    for i in 0..cb {
        let v = bytes[pos + if d.crc_little { cb - 1 - i } else { i }];
        got = (got << 8) | u32::from(v);
    }
    (true, got == crc_over(d, &bytes[from..to]))
}

/// Writes the check value into the frame (generator).
pub fn fill_crc(d: &Definition, bytes: &mut [u8]) {
    if d.crc_kind == CrcKind::None {
        return;
    }
    let cb = d.crc_bytes();
    let (pos, from, to) = crc_geometry(d, bytes.len());
    if pos < 0 || pos as usize + cb > bytes.len() {
        return;
    }
    let pos = pos as usize;
    let v = crc_over(d, &bytes[from..to]);
    for i in 0..cb {
        let byte = (v >> (8 * (cb - 1 - i))) as u8;
        bytes[pos + if d.crc_little { cb - 1 - i } else { i }] = byte;
    }
}

/// Decode the frame that starts at `start` (the first bit after the sync word) of line-decoded
/// channel bits. Returns the frame and the bits it took, or None when more bits are needed (and
/// `final` is false).
pub fn decode_frame_bits(
    d: &Definition,
    bits: &[u8],
    start: usize,
    fin: bool,
) -> Option<(Frame, usize)> {
    let decode_len = |bytes: usize| -> Option<(Frame, usize)> {
        let data_bits = bytes * 8;
        let cb = stage::coded_bits(d, data_bits);
        let wb = stage::chip_bits(d, cb);
        if start + wb > bits.len() && !fin {
            return None;
        }
        let mut chunk = vec![0u8; wb];
        for (i, c) in chunk.iter_mut().enumerate() {
            if let Some(&b) = bits.get(start + i) {
                *c = b;
            }
        }
        if d.walsh_k >= 2 {
            chunk = stage::walsh_decode(&chunk, d.walsh_k, cb);
        }
        stage::scramble(&mut chunk, d, false);
        stage::interleave(&mut chunk, d.il_rows, d.il_cols, false);
        let (data, corr, ok) = crate::fec::decode(d, &chunk, data_bits);
        let f = Frame {
            bytes: stage::bits_to_bytes(&data, d.lsb_first),
            fec_corrected: corr,
            fec_failed: !ok,
            ..Frame::default()
        };
        Some((f, wb))
    };
    let (mut out, used) = match d.len_mode {
        LenMode::Fixed => decode_len(d.fixed_bytes)?,
        LenMode::LengthField => {
            let (first, u1) = decode_len(d.max_bytes)?;
            let v = get_bits(
                &first.bytes,
                d.len_offset_bits as usize,
                d.len_width_bits as usize,
            )
            .unwrap_or(0);
            let l = ((v as f64 * d.len_multiplier).round() as i64 + i64::from(d.len_adjust))
                .clamp(d.min_bytes as i64, d.max_bytes as i64) as usize;
            if l == d.max_bytes {
                (first, u1)
            } else {
                decode_len(l)?
            }
        }
        LenMode::EndFlag => {
            let max_raw = d.max_bytes * 8
                + if d.bit_stuffing {
                    d.max_bytes * 8 / 5 + 1
                } else {
                    0
                }
                + d.flag.bits as usize * 9;
            if start + max_raw > bits.len() && !fin {
                return None;
            }
            let lo = start.min(bits.len());
            let hi = bits.len().min(start + max_raw);
            let mut raw = bits[lo..hi].to_vec();
            stage::scramble(&mut raw, d, false);
            let fl = d.flag.to_bits();
            let mut body = Vec::new();
            let mut run = 0;
            let mut found = None;
            let mut i0 = 0; // several flags (HDLC): the frame starts after the last
            while i0 + fl.len() <= raw.len() && raw[i0..i0 + fl.len()] == fl[..] {
                i0 += fl.len();
            }
            let mut i = i0;
            while i + fl.len() <= raw.len() {
                if body.len() >= d.min_bytes * 8 && raw[i..i + fl.len()] == fl[..] {
                    found = Some(i + fl.len());
                    break;
                }
                let b = raw[i] & 1;
                i += 1;
                if d.bit_stuffing && run == 5 {
                    run = 0;
                    if b == 0 {
                        continue; // the stuffed 0
                    }
                }
                body.push(b);
                run = if b != 0 { run + 1 } else { 0 };
                if body.len() > d.max_bytes * 8 {
                    break;
                }
            }
            let Some(used) = found else {
                return Some((
                    Frame {
                        fec_failed: true,
                        ..Frame::default()
                    },
                    1,
                ));
            };
            body.truncate(body.len() / 8 * 8);
            (
                Frame {
                    bytes: stage::bits_to_bytes(&body, d.lsb_first),
                    ..Frame::default()
                },
                used,
            )
        }
    };
    let (has, ok) = check_crc(d, &out.bytes);
    out.has_crc = has;
    out.crc_ok = ok;
    interpret_frame(d, &mut out);
    Some((out, used))
}

fn fmt_num(v: f64, f: &str) -> String {
    if let Some(dec) = parse_fmt(f) {
        format!("{v:.dec$}")
    } else if f == "%.6g" {
        let s = format!("{v:.6}");
        trim_zeros(&s)
    } else if v.floor() == v && v.abs() < 1e15 {
        format!("{v:.0}")
    } else {
        let s = format!("{v:.6}");
        trim_zeros(&s)
    }
}

fn trim_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    } else {
        s.to_owned()
    }
}

pub fn hex_bytes(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

/// The payload part of a frame: from the payload offset up to the check value (when at the end).
fn payload_text(d: &Definition, f: &Frame) -> String {
    let from = f.bytes.len().min(d.payload_offset);
    let mut to = f.bytes.len();
    if d.crc_kind != CrcKind::None && d.crc_position < 0 && to >= d.crc_bytes() {
        to -= d.crc_bytes();
    }
    let to = to.max(from);
    let p = &f.bytes[from..to];
    if d.payload_kind == PayloadKind::Hex {
        return hex_bytes(p);
    }
    let end = p.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1);
    p[..end]
        .iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

/// The fields and the display line of a decoded frame (bytes, has_crc, crc_ok filled in).
pub fn interpret_frame(d: &Definition, f: &mut Frame) {
    f.fields.clear();
    f.payload = if d.payload_kind == PayloadKind::None {
        String::new()
    } else {
        payload_text(d, f)
    };
    for fd in &d.fields {
        let mut v = FieldValue {
            name: fd.name.clone(),
            units: fd.units.clone(),
            ..FieldValue::default()
        };
        let off = fd.offset_bits as usize;
        let w = fd.width_bits as usize;
        if matches!(fd.ty, FieldType::Ascii | FieldType::Hex) {
            if off + w > f.bytes.len() * 8 {
                f.fields.push(v);
                continue;
            }
            let bs: Vec<u8> = (0..w / 8)
                .map(|i| get_bits(&f.bytes, off + i * 8, 8).unwrap_or(0) as u8)
                .collect();
            if fd.ty == FieldType::Hex {
                v.text = hex_bytes(&bs);
            } else {
                let s: String = bs
                    .iter()
                    .filter(|&&c| c != 0)
                    .map(|&c| {
                        if (32..127).contains(&c) {
                            c as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                v.text = s.trim_end_matches(' ').to_owned();
            }
            f.fields.push(v);
            continue;
        }
        let raw = if fd.little {
            let mut r = Some(0u64);
            for i in (0..w / 8).rev() {
                r = r.and_then(|r| get_bits(&f.bytes, off + i * 8, 8).map(|b| (r << 8) | b));
            }
            r
        } else {
            get_bits(&f.bytes, off, w)
        };
        let Some(raw) = raw else {
            f.fields.push(v);
            continue;
        };
        let sign = matches!(fd.ty, FieldType::Int | FieldType::Lat | FieldType::Lon);
        let mut sraw = raw as i64;
        if sign && w < 64 && (raw >> (w - 1)) & 1 != 0 {
            sraw = (raw | (!0u64 << w)) as i64;
        }
        v.raw = if sign { sraw } else { raw as i64 };
        match fd.ty {
            FieldType::Uint | FieldType::Int => {
                v.numeric = true;
                v.num = v.raw as f64 * fd.scale + fd.offset;
                v.text = if fd.format == "hex" {
                    format!("0x{:0width$X}", raw, width = w.div_ceil(4))
                } else {
                    fmt_num(v.num, &fd.format)
                };
            }
            FieldType::Bool => {
                v.numeric = true;
                v.num = if raw != 0 { 1.0 } else { 0.0 };
                v.text = if raw != 0 { "true" } else { "false" }.into();
            }
            FieldType::Enum => {
                v.numeric = true;
                v.num = raw as f64;
                v.text = fd
                    .enum_table
                    .iter()
                    .find(|e| e.0 == raw as i64)
                    .map_or_else(|| format!("unknown ({raw})"), |e| e.1.clone());
            }
            FieldType::Bitflags => {
                v.numeric = true;
                v.num = raw as f64;
                let names: Vec<String> = (0..w as u32)
                    .filter(|b| (raw >> b) & 1 != 0)
                    .map(|b| {
                        fd.flags
                            .iter()
                            .find(|fl| fl.0 == b)
                            .map_or_else(|| format!("bit {b}"), |fl| fl.1.clone())
                    })
                    .collect();
                v.text = if names.is_empty() {
                    "-".into()
                } else {
                    names.join(", ")
                };
            }
            FieldType::Bcd => {
                let mut n = 0.0;
                let mut valid = true;
                for k in (0..w / 4).rev() {
                    let dg = ((raw >> (k * 4)) & 15) as u32;
                    if dg > 9 {
                        valid = false;
                        v.text.push('?');
                    } else {
                        v.text.push(char::from(b'0' + dg as u8));
                    }
                    n = n * 10.0 + f64::from(dg);
                }
                if valid {
                    v.numeric = true;
                    v.num = n * fd.scale + fd.offset;
                    if fd.scale != 1.0 || fd.offset != 0.0 || !fd.format.is_empty() {
                        v.text = fmt_num(v.num, &fd.format);
                    }
                }
            }
            FieldType::Float32 => {
                let x = f32::from_bits(raw as u32);
                v.numeric = x.is_finite();
                v.num = f64::from(x) * fd.scale + fd.offset;
                v.text = if v.numeric {
                    fmt_num(
                        v.num,
                        if fd.format.is_empty() {
                            "%.6g"
                        } else {
                            &fd.format
                        },
                    )
                } else {
                    "NaN".into()
                };
            }
            FieldType::Lat | FieldType::Lon => {
                v.numeric = true;
                v.num = sraw as f64 * fd.scale + fd.offset;
                let h = if fd.ty == FieldType::Lat {
                    if v.num < 0.0 { 'S' } else { 'N' }
                } else if v.num < 0.0 {
                    'W'
                } else {
                    'E'
                };
                v.text = format!("{:.5} {h}", v.num.abs());
            }
            FieldType::Ascii | FieldType::Hex => {}
        }
        f.fields.push(v);
    }
    // display
    let tmpl = d.display.iter().find_map(|r| {
        if r.when_field.is_empty() {
            return Some(&r.tmpl);
        }
        f.fields
            .iter()
            .find(|x| x.name == r.when_field)
            .filter(|x| x.numeric && (x.raw as f64 - r.equals).abs() < 1e-9)
            .map(|_| &r.tmpl)
    });
    f.display.clear();
    let Some(t) = tmpl else {
        if d.payload_kind != PayloadKind::None && f.fields.is_empty() {
            f.display = f.payload.clone();
            return;
        }
        let parts: Vec<String> = f
            .fields
            .iter()
            .filter(|v| !v.text.is_empty())
            .map(|v| {
                if v.units.is_empty() {
                    format!("{}={}", v.name, v.text)
                } else {
                    format!("{}={} {}", v.name, v.text, v.units)
                }
            })
            .collect();
        f.display = parts.join("  ");
        return;
    };
    let mut out = String::new();
    let mut rest = t.as_str();
    while let Some(p) = rest.find('{') {
        out.push_str(&rest[..p]);
        let Some(e) = rest[p..].find('}') else {
            out.push_str(&rest[p..]);
            rest = "";
            break;
        };
        let key = &rest[p + 1..p + e];
        rest = &rest[p + e + 1..];
        let (key, part) = key.split_once('.').unwrap_or((key, ""));
        match key {
            "_crc" => out.push_str(if !f.has_crc {
                "-"
            } else if f.crc_ok {
                "ok"
            } else {
                "bad"
            }),
            "_len" => out.push_str(&f.bytes.len().to_string()),
            "_hex" => out.push_str(&hex_bytes(&f.bytes)),
            "_payload" => out.push_str(&f.payload),
            _ => match f.fields.iter().find(|x| x.name == key) {
                None => {
                    out.push('{');
                    out.push_str(key);
                    out.push('}');
                }
                Some(fv) => match part {
                    "units" => out.push_str(&fv.units),
                    "raw" => out.push_str(&fv.raw.to_string()),
                    _ => out.push_str(&fv.text),
                },
            },
        }
    }
    out.push_str(rest);
    f.display = out;
}
