// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the reverse of src/frame.c,
// src/pids.c and src/output.c. Port of the encoder half of `core/src/hdr/hdr_l2_enc.cpp`.

//! HD Radio Layer 2, the encoder side (for the test signal): HDLC framing, AAS packets, ID3 tags, the station information guide, LOT
//! fragments, audio PDUs, the fixed data region and the SIS encoder. Everything here builds exactly what `l2.rs` reads.

use super::fec::*;
use super::l2::{CHARS5, SigService, loc_bits};

/// Escaped frame and a closing flag.
pub fn hdlc_append(out: &mut Vec<u8>, frame: &[u8]) {
    for &b in frame {
        if b == 0x7E || b == 0x7D {
            out.push(0x7D);
            out.push(b ^ 0x20);
        } else {
            out.push(b);
        }
    }
    out.push(0x7E);
}

/// 0x21, port, seq, payload, FCS.
pub fn aas_frame(port: u16, seq: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(payload.len() + 7);
    f.push(0x21);
    f.extend_from_slice(&port.to_le_bytes());
    f.extend_from_slice(&seq.to_le_bytes());
    f.extend_from_slice(payload);
    append_fcs(&mut f);
    f
}

pub fn id3_tag(
    title: &str,
    artist: &str,
    album: &str,
    genre: &str,
    xhdr_lot: i32,
    xhdr_mime: u32,
) -> Vec<u8> {
    let mut fr = Vec::new();
    let mut frame = |id: &[u8; 4], data: &[u8]| {
        fr.extend_from_slice(id);
        fr.extend_from_slice(&(data.len() as u32).to_be_bytes());
        fr.extend_from_slice(&[0, 0]);
        fr.extend_from_slice(data);
    };
    let latin = |s: &str| -> Vec<u8> {
        let mut d = vec![0u8]; // ISO-8859-1
        d.extend(
            s.chars()
                .map(|c| if (c as u32) < 256 { c as u8 } else { b'?' }),
        );
        d
    };
    for (id, s) in [
        (b"TIT2", title),
        (b"TPE1", artist),
        (b"TALB", album),
        (b"TCON", genre),
    ] {
        if !s.is_empty() {
            frame(id, &latin(s));
        }
    }
    if xhdr_lot >= 0 {
        let mut d = xhdr_mime.to_le_bytes().to_vec();
        d.extend_from_slice(&[0, 2, (xhdr_lot & 0xFF) as u8, (xhdr_lot >> 8) as u8]);
        frame(b"XHDR", &d);
    }
    let n = fr.len() as u32;
    let mut t = vec![b'I', b'D', b'3', 3, 0, 0];
    t.extend_from_slice(&[
        ((n >> 21) & 0x7F) as u8,
        ((n >> 14) & 0x7F) as u8,
        ((n >> 7) & 0x7F) as u8,
        (n & 0x7F) as u8,
    ]);
    t.extend_from_slice(&fr);
    t
}

pub fn sig_table(services: &[SigService]) -> Vec<u8> {
    let mut o = Vec::new();
    for s in services {
        o.push(if s.audio { 0x40 } else { 0x41 });
        o.extend_from_slice(&[(s.number & 0xFF) as u8, (s.number >> 8) as u8, 0]);
        if !s.name.is_empty() {
            o.extend_from_slice(&[0x69, (s.name.len() + 2) as u8, 0]);
            o.extend_from_slice(s.name.as_bytes());
        }
        for c in &s.comps {
            if c.audio {
                o.extend_from_slice(&[
                    0x66,
                    12,
                    c.id as u8,
                    c.port as u8,
                    c.ctype as u8,
                    0,
                    0,
                    0,
                    0,
                ]);
            } else {
                o.extend_from_slice(&[
                    0x67,
                    13,
                    c.id as u8,
                    (c.port & 0xFF) as u8,
                    (c.port >> 8) as u8,
                    (c.sd_type & 0xFF) as u8,
                    (c.sd_type >> 8) as u8,
                    c.ctype as u8,
                    0,
                    0,
                ]);
            }
            o.extend_from_slice(&c.mime.to_le_bytes());
        }
    }
    o
}

pub struct LotFile {
    pub lot: i32,
    pub name: String,
    pub mime: u32,
    pub bytes: Vec<u8>,
}

/// The fragments of a LOT file, each the payload of one AAS packet (the header rides on the first).
pub fn lot_fragments(f: &LotFile, repeat: u8) -> Vec<Vec<u8>> {
    let nf = f.bytes.len().div_ceil(256).max(1);
    let name = &f.name.as_bytes()[..f.name.len().min(200)];
    (0..nf)
        .map(|i| {
            let head = i == 0;
            let mut p = vec![(8 + if head { 16 + name.len() } else { 0 }) as u8, repeat];
            p.extend_from_slice(&[(f.lot & 0xFF) as u8, (f.lot >> 8) as u8]);
            p.extend_from_slice(&(i as u32).to_le_bytes());
            if head {
                p.extend_from_slice(&[1, 0, 0, 0]); // version 1
                let (year, mon, mday, hour, min) = (2030u32, 1u32, 1u32, 0u32, 0u32); // expiry, UTC
                p.push((((hour & 3) << 6) | min) as u8);
                p.push(((mday << 3) | (hour >> 2)) as u8);
                p.push((((year & 0xF) << 4) | mon) as u8);
                p.push((year >> 4) as u8);
                p.extend_from_slice(&(f.bytes.len() as u32).to_le_bytes());
                p.extend_from_slice(&f.mime.to_le_bytes());
                p.extend_from_slice(name);
            }
            let a = i * 256;
            let b = f.bytes.len().min(a + 256);
            p.extend_from_slice(&f.bytes[a.min(b)..b]);
            p
        })
        .collect()
}

#[derive(Debug, Clone, Default)]
pub struct AudioPduSpec {
    pub codec_mode: i32,
    pub stream_id: i32,
    pub program: i32,
    pub prog_type: i32,
    pub access: i32,
    pub pdu_seq: i32,
    pub latency: i32,
    pub seq: i32,
    pub packet_bytes: Vec<usize>,
    pub fill: u8,
    pub psd_room: usize,
}

/// Header, locators and header expansion.
pub fn audio_pdu_header_bytes(s: &AudioPduSpec) -> usize {
    14 + (loc_bits(s.codec_mode, s.stream_id) * s.packet_bytes.len() + 4) / 8 + 3
}

/// Builds the PDU; takes up to psd_room bytes from psd (padded with flags when short).
pub fn audio_pdu(s: &AudioPduSpec, psd: &mut Vec<u8>) -> Vec<u8> {
    let nop = s.packet_bytes.len();
    let lcb = loc_bits(s.codec_mode, s.stream_id);
    let hdr = audio_pdu_header_bytes(s);
    let la = hdr + s.psd_room - 1;
    let mut o = vec![0u8; hdr];
    o[8] = ((s.codec_mode & 0xF) | ((s.stream_id & 3) << 4) | ((s.pdu_seq & 3) << 6)) as u8;
    o[9] = ((s.pdu_seq >> 2) & 1) as u8;
    o[10] = ((s.latency & 3) << 6) as u8;
    o[11] = (((s.latency >> 2) & 1) | ((s.seq & 0x1F) << 3)) as u8;
    o[12] = (((s.seq >> 5) & 1) | ((nop as i32 & 0x3F) << 1) | 0x80) as u8;
    o[13] = la as u8;
    let mut end = la;
    for (j, &b) in s.packet_bytes.iter().enumerate() {
        end += b + 1;
        let v = end;
        let l = &mut o[14..];
        if lcb == 16 {
            l[2 * j] = (v & 0xFF) as u8;
            l[2 * j + 1] = (v >> 8) as u8;
        } else if j % 2 == 0 {
            l[j / 2 * 3] = (v & 0xFF) as u8;
            l[j / 2 * 3 + 1] = (l[j / 2 * 3 + 1] & 0xF0) | ((v >> 8) & 0xF) as u8;
        } else {
            l[j / 2 * 3 + 1] = (l[j / 2 * 3 + 1] & 0x0F) | ((v & 0xF) << 4) as u8;
            l[j / 2 * 3 + 2] = (v >> 4) as u8;
        }
    }
    // header expansion: program number, then access and program type
    o[hdr - 3] = (0x80 | 0x10 | ((s.program & 7) << 1)) as u8;
    o[hdr - 2] = (0x80 | 0x20 | ((s.access & 1) << 3) | ((s.prog_type >> 7) & 1)) as u8;
    o[hdr - 1] = (s.prog_type & 0x7F) as u8;
    let take = psd.len().min(s.psd_room);
    o.extend(psd.drain(..take));
    o.resize(o.len() + s.psd_room - take, 0x7E);
    for &b in &s.packet_bytes {
        let st = o.len();
        o.resize(st + b, s.fill);
        let c = crc8(&o[st..]);
        o.push(c);
    }
    if o.len() < 96 {
        o.resize(96, 0);
    }
    if let Ok(h) = <&mut [u8; 96]>::try_from(&mut o[..96]) {
        rs_encode_header(h);
    }
    o
}

/// One fixed-subchannel block (BBM + 255 bytes of HDLC stream taken from hdlc, padded with flags).
pub fn fixed_block(hdlc: &mut Vec<u8>, out: &mut Vec<u8>) {
    out.extend_from_slice(&[0x7D, 0x3A, 0xE2, 0x42]);
    let n = hdlc.len().min(255);
    out.extend(hdlc.drain(..n));
    out.resize(out.len() + 255 - n, 0x7E);
}

/// The fixed data region at the end of a transfer frame: subchannel bytes taken from sub, the CCC bytes and the sync byte.
pub fn fixed_region(sub_len: usize, ccc_width: usize, sub: &mut Vec<u8>, out: &mut Vec<u8>) {
    let take = sub.len().min(sub_len);
    out.extend(sub.drain(..take));
    out.resize(out.len() + sub_len - take, 0x7E);
    let mut ccc = vec![0, 0, 0, (sub_len & 0xFF) as u8, (sub_len >> 8) as u8];
    append_fcs(&mut ccc);
    let mut w = vec![0x7E];
    hdlc_append(&mut w, &ccc);
    let width = ccc_width.max(w.len() + 1);
    let width = 30.min((width + 1) & !1);
    w.resize(width, 0x7E);
    out.extend_from_slice(&w);
    let n = (width / 2) as u8;
    out.push((n << 4) | n);
}

// ---------------------------------------------------------------- SIS encoder (the reverse of nrsc5 pids.c)

#[derive(Debug, Clone, Default)]
pub struct SisConfig {
    pub call_sign: String,
    pub fm_suffix: bool,
    pub name: String,
    pub long_name: String,
    pub slogan: String,
    pub message: String,
    pub country: String,
    pub facility_id: u32,
    pub location: Option<(f64, f64, i32)>,
    /// program, type, access, sound experience
    pub audio: Vec<(u32, u32, u32, u32)>,
    /// type, mime, access
    pub data: Vec<(u32, u32, u32)>,
    /// An emergency alert: (control bytes count as 1 + 2n, text).
    pub alert: Option<String>,
}

fn put_bits(v: &mut Vec<u8>, x: u32, n: usize) {
    for i in (0..n).rev() {
        v.push(((x >> i) & 1) as u8);
    }
}

fn char5(c: u8) -> u32 {
    CHARS5[..31].iter().position(|&x| x == c).unwrap_or(26) as u32
}

fn byte_at(s: &[u8], k: usize) -> u32 {
    s.get(k).copied().unwrap_or(0) as u32
}

/// nrsc5 pids.c crc7(), for the alert text.
fn crc7(a: &[u8]) -> u32 {
    let poly = 0x09u8;
    let mut reg = 0x42u8;
    for bi in (0..a.len()).rev() {
        for b in (0..=6).rev() {
            let mut bit = (a[bi] >> b) & 1;
            if b == 0 && bi > 0 {
                bit ^= a[bi - 1] >> 7;
            }
            reg <<= 1;
            reg ^= bit;
            if reg & 0x80 != 0 {
                reg ^= 0x80 | poly;
            }
        }
    }
    for _ in 0..7 {
        reg <<= 1;
        if reg & 0x80 != 0 {
            reg ^= 0x80 | poly;
        }
    }
    reg as u32
}

/// Makes the PIDS frames: every call gives the next 80-bit frame (in the frame bit order of the decoder, CRC included).
pub struct SisEncoder {
    msgs: Vec<(u32, Vec<u8>)>,
    pos: usize,
}

mod sis_encoder;
