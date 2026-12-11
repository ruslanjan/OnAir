// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CEA-608 and CEA-708 closed captions from the cc_data triplets of the video user data (ATSC A/53): port of
//! `CaptionDecoder` (`core/src/tv/cc_decode.cpp`). CEA-608 channel CC1 (pop-on, roll-up, paint-on) and CEA-708
//! service 1 as a text stream. Also the extraction of cc_data from the video elementary stream (H.264 / HEVC SEI
//! "GA94" user data, MPEG-2 picture user data), which the C++ got from FFmpeg.
/// One caption with its time span (seconds of the presentation clock).
#[derive(Clone, Debug, PartialEq)]
pub struct Cue {
    pub start: f64,
    pub end: f64,
    /// Lines separated by '\n'.
    pub text: String,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Pop,
    Roll,
    Paint,
}

/// Most cues kept.
const MAX_CUES: usize = 512;

/// The caption decoder.
#[derive(Clone, Debug)]
pub struct CaptionDecoder {
    nd: String,
    disp: String,
    cur: String,
    mode: Mode,
    disp_start: f64,
    row_start: f64,
    last: (u8, u8),
    pkt: Vec<u8>,
    pkt_need: usize,
    line708: String,
    line708_start: f64,
    text708: bool,
    cues: Vec<Cue>,
    shown608: Vec<(Cue, bool)>,
    shown708: Vec<Cue>,
    roll_end: bool,
    pairs: u64,
    pkts: u64,
}

impl Default for CaptionDecoder {
    fn default() -> Self {
        CaptionDecoder {
            nd: String::new(),
            disp: String::new(),
            cur: String::new(),
            mode: Mode::Pop,
            disp_start: -1.0,
            row_start: -1.0,
            last: (0, 0),
            pkt: Vec::new(),
            pkt_need: 0,
            line708: String::new(),
            line708_start: -1.0,
            text708: false,
            cues: Vec::new(),
            shown608: Vec::new(),
            shown708: Vec::new(),
            roll_end: false,
            pairs: 0,
            pkts: 0,
        }
    }
}

fn map608(c: u8) -> char {
    match c {
        0x2A => 'á',
        0x5C => 'é',
        0x5E => 'í',
        0x5F => 'ó',
        0x60 => 'ú',
        0x7B => 'ç',
        0x7C => '÷',
        0x7D => 'Ñ',
        0x7E => 'ñ',
        0x7F => '■',
        c => c as char,
    }
}

fn special608(c: u8) -> char {
    const T: [char; 16] = [
        '®', '°', '½', '¿', '™', '¢', '£', '♪', 'à', ' ', 'è', 'â', 'ê', 'î', 'ô', 'û',
    ];
    T[(c.wrapping_sub(0x30) & 15) as usize]
}

fn parity_ok(b: u8) -> bool {
    b.count_ones() % 2 == 1
}

fn push_bounded(s: &mut String, c: char) {
    if s.len() < 2048 {
        s.push(c);
    }
}

/// Remove the emulation prevention bytes (00 00 03) of a NAL unit payload.
pub fn unescape_rbsp(d: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(d.len());
    let mut zeros = 0;
    for &b in d {
        if zeros >= 2 && b == 3 {
            zeros = 0;
            continue;
        }
        zeros = if b == 0 { zeros + 1 } else { 0 };
        o.push(b);
    }
    o
}

/// The NAL units of an Annex B byte stream (start codes removed).
pub fn nal_units(es: &[u8]) -> Vec<&[u8]> {
    let mut starts = Vec::new();
    let mut i = 0;
    while i + 3 <= es.len() {
        if es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1 {
            starts.push(i + 3);
            i += 3;
        } else {
            i += 1;
        }
    }
    let mut out = Vec::new();
    for (k, &s) in starts.iter().enumerate() {
        let mut e = if k + 1 < starts.len() {
            starts[k + 1] - 3
        } else {
            es.len()
        };
        while e > s && es[e - 1] == 0 {
            e -= 1;
        }
        out.push(&es[s..e]);
    }
    out
}

/// The cc_data of an ATSC A/53 "GA94" user data structure (after the country / provider codes for SEI, or after
/// the 0x000001B2 start code for MPEG-2): user_identifier "GA94", type 3, then the triplets.
fn ga94(d: &[u8], out: &mut Vec<u8>) {
    if d.len() < 7 || &d[..4] != b"GA94" || d[4] != 3 {
        return;
    }
    let n = (d[5] & 31) as usize;
    let tr = &d[7..];
    let n = n.min(tr.len() / 3);
    out.extend_from_slice(&tr[..n * 3]);
}

/// cc_data triplets carried in one access unit of an H.264 (`hevc` false) or HEVC video elementary stream.
pub fn cc_from_avc(es: &[u8], hevc: bool) -> Vec<u8> {
    let mut out = Vec::new();
    for nal in nal_units(es) {
        let (is_sei, hdr) = if hevc {
            (nal.len() > 2 && ((nal[0] >> 1) & 0x3F) == 39, 2)
        } else {
            (!nal.is_empty() && nal[0] & 0x1F == 6, 1)
        };
        if !is_sei {
            continue;
        }
        let p = unescape_rbsp(&nal[hdr..]);
        let mut i = 0;
        while i < p.len() && p[i] != 0x80 {
            let mut typ = 0usize;
            while i < p.len() && p[i] == 0xFF {
                typ += 255;
                i += 1;
            }
            if i >= p.len() {
                break;
            }
            typ += p[i] as usize;
            i += 1;
            let mut size = 0usize;
            while i < p.len() && p[i] == 0xFF {
                size += 255;
                i += 1;
            }
            if i >= p.len() {
                break;
            }
            size += p[i] as usize;
            i += 1;
            let end = (i + size).min(p.len());
            // user_data_registered_itu_t_t35: country 0xB5 (USA), provider 0x0031 (ATSC)
            if typ == 4 && end - i >= 3 && p[i] == 0xB5 && p[i + 1] == 0x00 && p[i + 2] == 0x31 {
                ga94(&p[i + 3..end], &mut out);
            }
            i = end;
        }
    }
    out
}

/// cc_data triplets of the picture user data (start code 0x000001B2) of an MPEG-2 video elementary stream.
pub fn cc_from_mpeg2(es: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 4 <= es.len() {
        if es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1 && es[i + 3] == 0xB2 {
            let s = i + 4;
            let mut e = s;
            while e + 3 <= es.len() && !(es[e] == 0 && es[e + 1] == 0 && es[e + 2] == 1) {
                e += 1;
            }
            ga94(&es[s..e.min(es.len())], &mut out);
            i = e;
        } else {
            i += 1;
        }
    }
    out
}

/// cc_data triplets of CEA-608 field 1 pairs (for test signals): bytes with odd parity.
pub fn cc608_triplets(pairs: &[(u8, u8)]) -> Vec<u8> {
    let par = |b: u8| {
        if (b & 0x7F).count_ones().is_multiple_of(2) {
            (b & 0x7F) | 0x80
        } else {
            b & 0x7F
        }
    };
    pairs
        .iter()
        .flat_map(|&(a, b)| [0xFC, par(a), par(b)])
        .collect()
}

/// An H.264 SEI NAL unit (with start code) carrying cc_data triplets as A/53 user data.
pub fn cc_sei_nal(cc: &[u8]) -> Vec<u8> {
    let n = cc.len() / 3;
    let mut payload = vec![
        0xB5,
        0x00,
        0x31,
        b'G',
        b'A',
        b'9',
        b'4',
        3,
        0x40 | n as u8,
        0xFF,
    ];
    payload.extend_from_slice(&cc[..n * 3]);
    payload.push(0xFF);
    let mut rbsp = vec![4u8];
    let mut s = payload.len();
    while s >= 255 {
        rbsp.push(255);
        s -= 255;
    }
    rbsp.push(s as u8);
    rbsp.extend_from_slice(&payload);
    rbsp.push(0x80);
    // emulation prevention
    let mut nal = vec![0, 0, 0, 1, 0x06];
    let mut zeros = 0;
    for b in rbsp {
        if zeros >= 2 && b <= 3 {
            nal.push(3);
            zeros = 0;
        }
        zeros = if b == 0 { zeros + 1 } else { 0 };
        nal.push(b);
    }
    nal
}

mod caption_decoder;

#[cfg(test)]
mod tests;
