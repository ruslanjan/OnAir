// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

//! HD Radio Layer 2 and above, without the audio codec: the transfer frame header (PCI), the audio PDU headers and their packet
//! locators, the HDLC-framed AAS packets (program service data, the station information guide, large objects), the fixed data
//! subchannels, and the station information service (SIS) of the PIDS channel. The audio packets are HDC, a patented codec that is not
//! decoded: they are counted (good and bad CRC) and their bit rate measured.

use super::fec::*;
use std::collections::BTreeMap;

// ---- PCI code words (nrsc5 frame.c)
pub const PCI_AUDIO: u32 = 0x38D8D3;
pub const PCI_AUDIO_OPP: u32 = 0xCE3634;
pub const PCI_AUDIO_FIXED: u32 = 0xE3634C;
pub const PCI_AUDIO_FIXED_OPP: u32 = 0x8D8D33;
pub const PCI_FIXED: u32 = 0x3634CE;

// ---- MIME hashes (nrsc5 nrsc5.h)
pub const MIME_PRIMARY_IMAGE: u32 = 0xBE4B7536;
pub const MIME_STATION_LOGO: u32 = 0xD9C72536;
pub const MIME_HDC: u32 = 0x4DC66C5A;
pub const MIME_TEXT: u32 = 0xBB492AAC;
pub const MIME_JPEG: u32 = 0x1E653E9C;
pub const MIME_PNG: u32 = 0x4F328CA0;
pub const MIME_TTN_TRAFFIC: u32 = 0xFF8422D7;
pub const MIME_TTN_WEATHER: u32 = 0xEF042E96;
/// Limits of one received file (fragments, bytes).
pub const LOT_MAX_FRAGS: usize = 2048;
pub const LOT_MAX_BYTES: u32 = 1 << 20;
const MAX_LOTS: usize = 24;

/// The 5-bit character set of the short station name.
pub const CHARS5: &[u8; 32] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ ?-*$ ";

/// Size of a packet locator by codec mode and stream.
pub fn loc_bits(codec: i32, stream: i32) -> usize {
    match codec {
        1..=3 => {
            if stream == 0 {
                12
            } else {
                16
            }
        }
        10 | 13 => 12,
        _ => 16,
    }
}

pub fn mime_name(m: u32) -> &'static str {
    match m {
        MIME_PRIMARY_IMAGE => "album art (primary image)",
        MIME_STATION_LOGO => "station logo",
        MIME_HDC => "HDC audio",
        MIME_TEXT => "text",
        MIME_JPEG => "JPEG",
        MIME_PNG => "PNG",
        0x2D42AC3E => "NAVTEQ traffic",
        0x82F03DFC => "HERE TPEG traffic",
        0xB7F03DFC => "HERE traffic images",
        0xEECB55B6 => "HD TMC traffic",
        0xB39EBEB2 | 0x4EB03469 | 0x52103469 => "TTN TPEG traffic",
        MIME_TTN_TRAFFIC => "TTN traffic",
        MIME_TTN_WEATHER => "TTN weather",
        _ => "",
    }
}

pub fn program_type_name(t: i32) -> &'static str {
    const NAMES: [&str; 32] = [
        "None",
        "News",
        "Information",
        "Sports",
        "Talk",
        "Rock",
        "Classic rock",
        "Adult hits",
        "Soft rock",
        "Top 40",
        "Country",
        "Oldies",
        "Soft",
        "Nostalgia",
        "Jazz",
        "Classical",
        "Rhythm and blues",
        "Soft rhythm and blues",
        "Foreign language",
        "Religious music",
        "Religious talk",
        "Personality",
        "Public",
        "College",
        "Spanish talk",
        "Spanish music",
        "Hip hop",
        "",
        "",
        "Weather",
        "Emergency test",
        "Emergency",
    ];
    match t {
        0..=31 => NAMES[t as usize],
        65 => "Traffic",
        76 => "Special reading services",
        _ => "",
    }
}

pub fn data_type_name(t: i32) -> &'static str {
    match t {
        0 => "non-specific",
        1 => "News",
        3 => "Sports",
        29 => "Weather",
        31 => "Emergency",
        65 => "Traffic",
        66 => "Image maps",
        80 => "Text",
        256 => "Advertising",
        257 => "Financial",
        258 => "Stock ticker",
        259 => "Navigation",
        260 => "Program guide",
        261 => "Audio",
        262 => "Private data network",
        263 => "Service maintenance",
        264 => "HD Radio system services",
        265 => "Audio-related data",
        511 => "Special tests",
        _ => "",
    }
}

// ---------------------------------------------------------------- transfer frame geometry (nrsc5 frame.c frame_push())

#[derive(Debug, Clone, Copy)]
pub struct FrameGeom {
    pub len: usize,
    pub start: usize,
    pub offset: usize,
    pub pci_len: usize,
}

pub fn frame_geom(len: usize) -> Option<FrameGeom> {
    let g = |start, offset, pci_len| {
        Some(FrameGeom {
            len,
            start,
            offset,
            pci_len,
        })
    };
    match len {
        146_176 => g(146_176 - 30_000, 1248, 24),
        4608 => g(120, 184, 24),
        2304 => g(120, 88, 24),
        3750 => g(120, 160, 22),
        24_000 => g(120, 992, 24),
        30_000 => g(120, 1240, 24),
        _ => None,
    }
}

/// Bytes of the PDU in a transfer frame of that many bits.
pub fn pdu_bytes(len: usize) -> usize {
    frame_geom(len).map_or(0, |g| (len - g.pci_len) / 8)
}

/// The bit of the L1 stream that carries bit i of the frame (the bytes are sent least significant bit first).
fn l1_index(i: usize, len: usize) -> usize {
    let bs = (i >> 3) << 3;
    let bl = 8.min(len - bs);
    bs + bl - 1 - (i & 7)
}

fn is_pci_bit(g: &FrameGeom, i: usize, h: usize) -> bool {
    i >= g.start && (i - g.start).is_multiple_of(g.offset) && h < g.pci_len
}

/// PDU bytes + PCI -> the transfer frame bits in L1 order (before the scrambler).
pub fn pack_transfer(pdu: &[u8], pci: u32, len: usize, bits: &mut [u8]) {
    let Some(g) = frame_geom(len) else { return };
    if bits.len() < len {
        return;
    }
    let (mut h, mut bit) = (0usize, 0usize);
    for i in 0..len {
        let v = if is_pci_bit(&g, i, h) {
            h += 1;
            ((pci >> (23 - (h - 1))) & 1) as u8
        } else {
            let v = pdu.get(bit / 8).map_or(0, |b| (b >> (7 - (bit & 7))) & 1);
            bit += 1;
            v
        };
        bits[l1_index(i, len)] = v;
    }
}

/// L1 bits -> PDU bytes and the received PCI word (24 bits, the missing low bits zero in AM P1).
pub fn unpack_transfer(bits: &[u8], pdu: &mut Vec<u8>) -> Option<u32> {
    let len = bits.len();
    let g = frame_geom(len)?;
    pdu.clear();
    pdu.reserve(len / 8);
    let (mut h, mut j, mut val, mut pci) = (0usize, 0, 0u32, 0u32);
    for i in 0..len {
        let b = (bits[l1_index(i, len)] & 1) as u32;
        if is_pci_bit(&g, i, h) {
            pci |= b << (23 - h);
            h += 1;
        } else {
            val |= b << (7 - j);
            j += 1;
            if j == 8 {
                pdu.push(val as u8);
                val = 0;
                j = 0;
            }
        }
    }
    Some(pci)
}

/// The nearest code word (within 4 bit errors) and the errors.
pub fn match_pci(pci: u32, pci_len: usize) -> Option<(u32, u32)> {
    const CW: [u32; 8] = [
        PCI_AUDIO,
        PCI_AUDIO_OPP,
        PCI_AUDIO_FIXED,
        PCI_AUDIO_FIXED_OPP,
        PCI_FIXED,
        0x8D338D,
        0xD8D338,
        0x634CE3,
    ];
    CW.iter().find_map(|&c| {
        let s = ((pci ^ c) >> (24 - pci_len)).count_ones();
        (s <= 4).then_some((c, s))
    })
}

// ---------------------------------------------------------------- what the decoder reports

/// One audio program: HD1 (number 0) to HD8.
#[derive(Debug, Clone, PartialEq)]
pub struct HdrProgram {
    pub number: i32,
    pub name: String,
    pub ptype: i32,
    pub access: i32,
    pub codec_mode: i32,
    pub blend: i32,
    pub sound_exp: i32,
    pub kbps: f64,
    pub packets_ok: u64,
    pub packets_bad: u64,
    pub in_sis: bool,
    pub in_sig: bool,
    pub on_air: bool,
    pub psd_count: u64,
    pub title: String,
    pub artist: String,
    pub album: String,
    pub genre: String,
    pub comment: String,
    pub ufid: String,
    pub com_price: String,
    pub com_seller: String,
    pub com_desc: String,
    pub com_url: String,
    pub com_valid: String,
    pub xhdr_lot: i32,
    pub xhdr_mime: u32,
    pub logo_port: i32,
    pub art_port: i32,
}

impl HdrProgram {
    fn new(number: i32) -> Self {
        HdrProgram {
            number,
            name: String::new(),
            ptype: -1,
            access: 0,
            codec_mode: -1,
            blend: -1,
            sound_exp: -1,
            kbps: 0.0,
            packets_ok: 0,
            packets_bad: 0,
            in_sis: false,
            in_sig: false,
            on_air: false,
            psd_count: 0,
            title: String::new(),
            artist: String::new(),
            album: String::new(),
            genre: String::new(),
            comment: String::new(),
            ufid: String::new(),
            com_price: String::new(),
            com_seller: String::new(),
            com_desc: String::new(),
            com_url: String::new(),
            com_valid: String::new(),
            xhdr_lot: -1,
            xhdr_mime: 0,
            logo_port: -1,
            art_port: -1,
        }
    }
}

/// A data service: from the SIG (with port and transport) or from the SIS data service descriptors.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdrDataService {
    pub from_sig: bool,
    pub service: i32,
    pub name: String,
    pub program: i32,
    pub port: i32,
    pub aas_type: i32,
    pub mime: u32,
    pub sd_type: i32,
    pub sis_mime: i32,
    pub packets: u64,
    pub bytes: u64,
}

/// A large object (LOT) file seen on a port.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HdrLotInfo {
    pub port: i32,
    pub lot: i32,
    pub name: String,
    pub mime: u32,
    pub size: u32,
    pub have: u32,
    pub complete: bool,
    pub version: u64,
    pub expires: String,
    pub time_sec: f64,
}

/// The station as decoded so far.
#[derive(Debug, Clone, Default)]
pub struct L2View {
    pub call_sign: String,
    pub station_name: String,
    pub long_name: String,
    pub slogan: String,
    pub message: String,
    pub alert: String,
    pub country: String,
    pub facility_id: i32,
    pub location: Option<(f64, f64, i32)>,
    pub programs: Vec<HdrProgram>,
    pub data_services: Vec<HdrDataService>,
    pub lots: Vec<HdrLotInfo>,
    pub lot_version: u64,
    pub pids_ok: u64,
    pub pids_bad: u64,
    pub pdus: u64,
    pub aas_ok: u64,
    pub aas_bad: u64,
    pub psd_seen: bool,
    pub data_seen: bool,
    pub data_valid: bool,
}

// ---------------------------------------------------------------- text helpers

pub fn latin1(p: &[u8]) -> String {
    p.iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as char)
        .collect()
}

fn ucs2(p: &[u8]) -> String {
    let (le, start) = match p {
        [0xFF, 0xFE, ..] => (true, 2),
        [0xFE, 0xFF, ..] => (false, 2),
        _ => (true, 0),
    };
    let mut s = String::new();
    for c in p[start..].chunks_exact(2) {
        let v = if le {
            c[0] as u32 | (c[1] as u32) << 8
        } else {
            (c[0] as u32) << 8 | c[1] as u32
        };
        if v == 0 {
            break;
        }
        s.push(char::from_u32(v).unwrap_or('\u{FFFD}'));
    }
    s
}

fn text_enc(enc: i32, p: &[u8]) -> String {
    if enc == 1 { ucs2(p) } else { latin1(p) }
}

fn cstr_len(s: &[u8], max: usize) -> usize {
    s.iter().take(max).take_while(|&&c| c != 0).count()
}

fn get_bits(bits: &[u8], off: &mut usize, n: usize) -> u32 {
    let mut r = 0u32;
    for _ in 0..n {
        r = (r << 1) | (bits.get(*off).copied().unwrap_or(0) & 1) as u32;
        *off += 1;
    }
    r
}

fn get_signed(bits: &[u8], off: &mut usize, n: usize) -> i32 {
    let r = get_bits(bits, off, n) as i32;
    if r & (1 << (n - 1)) != 0 {
        r - (1 << n)
    } else {
        r
    }
}

/// nrsc5 pids.c crc7() over the alert text.
fn crc7(a: &[u8]) -> i32 {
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
    reg as i32
}

mod decoder;
mod decoder_frame_process;
mod decoder_id3;
mod decoder_view;
mod sis;

pub use sis::*;
