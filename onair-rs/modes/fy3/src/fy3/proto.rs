// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 (Fengyun-3 polar orbit) AHRPT and MPT, the layers above the demodulator, both directions
//! (port of core/src/fy3/fy3_proto.cpp). The instrument formats follow SatDump's fengyun3 plug-in
//! (GPL-3.0-or-later, Aang23 and contributors, https://github.com/SatDump/SatDump,
//! plugins/fengyun3_support): the frame layouts, sync words and field positions are its findings;
//! the code is written for OnAir.
//!
//! Channel coding: each QPSK rail carries its own CCSDS convolutional code (K = 7, r = 1/2, G2
//! inverted); the decoded rail bits (x, y) go through a differential decoder that makes the chain
//! immune to the QPSK phase ambiguity; the bits that come out are CADUs of 1024 bytes (sync word
//! 0x1ACFFC1D, CCSDS randomiser, Reed-Solomon (255,223) interleave 4, dual basis).
//!
//! Instruments ride on the virtual channels of the VCDUs (892 bytes: 10 bytes of headers, 882 of data):
//! VIRR (FY-3A / B / C, virtual channel 5): frames of 26050 bytes on a 60-bit sync word, 10 channels
//! x 2048 pixels of 10 bits, a time stamp. MERSI (virtual channel 3 and others): a bit stream of head
//! frames (48-bit sync) and scan lines (28-bit sync), 12 bits a pixel. MWRI: frames on a sync word,
//! 16-bit pixels. The other instruments are named and counted.

use crate::ccsds;

// ------------------------------------------------------------------ satellites
pub struct Sat {
    pub name: &'static str,
    pub scid: u32,
    pub norad: u32,
}

pub const SATS: [Sat; 8] = [
    Sat {
        name: "FY-3A",
        scid: 49,
        norad: 32958,
    },
    Sat {
        name: "FY-3B",
        scid: 50,
        norad: 37214,
    },
    Sat {
        name: "FY-3C",
        scid: 51,
        norad: 39260,
    },
    Sat {
        name: "FY-3D",
        scid: 52,
        norad: 43010,
    },
    Sat {
        name: "FY-3E",
        scid: 56,
        norad: 49008,
    },
    Sat {
        name: "FY-3F",
        scid: 60,
        norad: 57490,
    },
    Sat {
        name: "FY-3G",
        scid: 64,
        norad: 56232,
    },
    Sat {
        name: "FY-3H",
        scid: 68,
        norad: 65815,
    },
];

pub fn sat_index_by_scid(scid: u32) -> Option<usize> {
    SATS.iter().position(|s| s.scid == scid)
}

// ------------------------------------------------------------------ instruments
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Inst {
    Virr,
    Mersi1,
    Mersi2,
    MersiLL,
    Mersi3,
    MersiRM,
    Mwri,
    Mwri2,
    MwriRM,
    Mwhs,
    Mwts,
    Erm,
    Gas,
    Waai,
    Xeuvi,
    WindRad,
    Pmr,
}

impl Inst {
    pub fn name(self) -> &'static str {
        match self {
            Inst::Virr => "VIRR",
            Inst::Mersi1 => "MERSI",
            Inst::Mersi2 => "MERSI-II",
            Inst::MersiLL => "MERSI-LL",
            Inst::Mersi3 => "MERSI-3",
            Inst::MersiRM => "MERSI-RM",
            Inst::Mwri => "MWRI",
            Inst::Mwri2 => "MWRI-2",
            Inst::MwriRM => "MWRI-RM",
            Inst::Mwhs => "MWHS",
            Inst::Mwts => "MWTS",
            Inst::Erm => "ERM",
            Inst::Gas => "GAS",
            Inst::Waai => "WAAI",
            Inst::Xeuvi => "X-EUVI",
            Inst::WindRad => "WindRad",
            Inst::Pmr => "PMR",
        }
    }
    pub fn key(self) -> &'static str {
        match self {
            Inst::Virr => "virr",
            Inst::Mersi1 => "mersi",
            Inst::Mersi2 => "mersi2",
            Inst::MersiLL => "mersill",
            Inst::Mersi3 => "mersi3",
            Inst::MersiRM => "mersirm",
            Inst::Mwri => "mwri",
            Inst::Mwri2 => "mwri2",
            _ => "other",
        }
    }
    pub fn is_mersi(self) -> bool {
        matches!(
            self,
            Inst::Mersi1 | Inst::Mersi2 | Inst::MersiLL | Inst::Mersi3 | Inst::MersiRM
        )
    }
    pub fn is_mwri(self) -> bool {
        matches!(self, Inst::Mwri | Inst::Mwri2)
    }
    /// A picture is built for it.
    pub fn is_image(self) -> bool {
        self == Inst::Virr || self.is_mersi() || self.is_mwri()
    }
    /// Channels of the picture as the instrument sends them.
    pub fn channels(self) -> usize {
        if self == Inst::Virr {
            VIRR_CHANNELS
        } else if self.is_mwri() {
            mwri_cfg(self).channels
        } else if self.is_mersi() {
            let c = mersi_cfg(self);
            c.ch250 + c.ch1000
        } else {
            0
        }
    }
    /// Pixels of a picture row.
    pub fn width(self) -> usize {
        if self == Inst::Virr {
            VIRR_WIDTH
        } else if self.is_mwri() {
            mwri_cfg(self).width
        } else if self.is_mersi() {
            mersi_cfg(self).width250 / 4
        } else {
            0
        }
    }
    /// Channels kept in the picture (MERSI: the 250 m ones and the first six of 1 km), as the C++.
    pub fn kept(self) -> usize {
        if self.is_mersi() {
            let m = mersi_cfg(self);
            self.channels()
                .min(if m.ch250 > 0 { m.ch250 + 6 } else { 8 })
        } else {
            self.channels()
        }
    }
    /// The channels of the colour view (red, green, blue), None when the instrument has none.
    pub fn colour(self) -> Option<[usize; 3]> {
        match self {
            Inst::Virr => Some([0, 8, 6]),
            Inst::Mersi1 | Inst::Mersi2 | Inst::Mersi3 => Some([2, 1, 0]),
            _ => None,
        }
    }
    pub fn channel_name(self, ch: usize) -> String {
        match self {
            Inst::Virr => [
                "1 (0.63 um red)",
                "2 (0.865 um)",
                "3 (3.74 um)",
                "4 (10.8 um)",
                "5 (12 um)",
                "6 (1.6 um)",
                "7 (0.455 um blue)",
                "8 (0.505 um)",
                "9 (0.555 um green)",
                "10 (1.36 um)",
            ]
            .get(ch)
            .copied()
            .unwrap_or("?")
            .into(),
            Inst::Mwri | Inst::Mwri2 => format!("{} (microwave)", ch + 1),
            Inst::Mersi1 => match ch {
                0..=4 => [
                    "1 (0.47 um blue)",
                    "2 (0.55 um green)",
                    "3 (0.65 um red)",
                    "4 (0.865 um)",
                    "5 (10.8 um)",
                ][ch]
                    .into(),
                _ => format!("{} (1 km)", ch + 1),
            },
            Inst::Mersi2 | Inst::Mersi3 => match ch {
                0..=5 => [
                    "1 (0.47 um blue)",
                    "2 (0.55 um green)",
                    "3 (0.65 um red)",
                    "4 (0.865 um)",
                    "24 (10.8 um)",
                    "25 (12 um)",
                ][ch]
                    .into(),
                _ => format!("{} (1 km)", ch - 6 + 5),
            },
            _ => {
                let c = mersi_cfg(self);
                if ch < c.ch250 {
                    format!("{} (250 m)", ch + 1)
                } else {
                    format!("{} (1 km)", ch - c.ch250 + 1)
                }
            }
        }
    }
}

/// The instrument a virtual channel carries on a satellite (`product` 0 AHRPT, 1 MPT); None when not
/// known. Virtual channel 12 carries several (by APID: see `packet_inst`).
pub fn inst_for_vcid(scid: u32, vcid: u32, product: u8) -> Option<Inst> {
    match scid {
        49..=51 => match (vcid, product) {
            (5, 0) => Some(Inst::Virr),
            (3, 1) => Some(Inst::Mersi1),
            _ => None,
        },
        52 => match vcid {
            3 => Some(Inst::Mersi2),
            9 => Some(Inst::Gas),
            5 => Some(Inst::Waai),
            10 => Some(Inst::Mwri),
            _ => None,
        },
        56 => match vcid {
            3 => Some(Inst::MersiLL),
            5 => Some(Inst::Xeuvi),
            10 | 18 => Some(Inst::WindRad),
            _ => None,
        },
        60 | 68 => match vcid {
            3 => Some(Inst::Mersi3),
            42 => Some(Inst::Mwri2),
            _ => None,
        },
        64 => match vcid {
            38 | 47 => Some(Inst::Pmr),
            42 => Some(Inst::MwriRM),
            35 => Some(Inst::MersiRM),
            _ => None,
        },
        // an unknown spacecraft: the virtual channel numbers of the commonest layouts
        _ => match (vcid, product) {
            (5, 0) => Some(Inst::Virr),
            (3, 1) => Some(Inst::Mersi1),
            (3, _) => Some(Inst::Mersi2),
            _ => None,
        },
    }
}

/// The instrument of a source packet on virtual channel 12.
pub fn packet_inst(apid: u16) -> Option<Inst> {
    match apid {
        16 => Some(Inst::Mwhs),
        2 | 7 => Some(Inst::Mwts),
        5 => Some(Inst::Erm),
        _ => None,
    }
}

// ------------------------------------------------------------------ differential coding
/// The receiver's side: the rail bits (x, y) of this step give the data pair (hi, lo), hi first.
#[derive(Clone, Copy, Debug, Default)]
pub struct DiffDecoder {
    xp: u8,
    yp: u8,
}

impl DiffDecoder {
    #[inline]
    pub fn push(&mut self, x: u8, y: u8) -> (u8, u8) {
        let r = if (x ^ y) & 1 == 1 {
            (y ^ self.yp, x ^ self.xp)
        } else {
            (x ^ self.xp, y ^ self.yp)
        };
        self.xp = x;
        self.yp = y;
        r
    }
    pub fn reset(&mut self) {
        *self = DiffDecoder::default();
    }
}

/// The test signal's side: the data pair (hi, lo) gives the rail bits (x, y) that `DiffDecoder`
/// turns back into it.
#[derive(Clone, Copy, Debug, Default)]
pub struct DiffEncoder {
    xp: u8,
    yp: u8,
}

impl DiffEncoder {
    #[inline]
    pub fn push(&mut self, hi: u8, lo: u8) -> (u8, u8) {
        let (x, y) = if (self.xp ^ self.yp ^ hi ^ lo) & 1 == 0 {
            (self.xp ^ hi, self.yp ^ lo)
        } else {
            (self.xp ^ lo, self.yp ^ hi)
        };
        self.xp = x;
        self.yp = y;
        (x, y)
    }
}

// ------------------------------------------------------------------ frames
pub const CADU_BYTES: usize = 1024;
pub const CODED_BYTES: usize = 1020;
pub const VCDU_BYTES: usize = 892;
pub const ZONE: usize = 882;
pub const FILL_VCID: u32 = 63;

#[derive(Clone, Debug)]
pub struct Cadu {
    pub scid: u32,
    pub vcid: u32,
    pub fhp: usize,
    pub counter: u32,
    pub data: Vec<u8>,
    pub rs_errors: usize,
}

/// The AOS header of a decoded VCDU (the first header pointer is not checked: instrument virtual
/// channels carry bit streams).
pub fn parse_vcdu(v: &[u8]) -> Option<Cadu> {
    if v.len() < VCDU_BYTES {
        return None;
    }
    Some(Cadu {
        scid: ((v[0] as u32 & 0x3F) << 2) | (v[1] as u32 >> 6),
        vcid: v[1] as u32 & 0x3F,
        counter: (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32,
        fhp: ((v[8] as usize & 7) << 8) | v[9] as usize,
        data: v[10..VCDU_BYTES].to_vec(),
        rs_errors: 0,
    })
}

/// The 1020 bytes after the sync word: derandomise, Reed-Solomon. None: a codeword failed.
pub fn decode_cadu(coded: &[u8]) -> Option<Cadu> {
    let mut v = [0u8; VCDU_BYTES];
    let e = ccsds::decode_frame(coded, 4, true, &mut v)?;
    let mut c = parse_vcdu(&v)?;
    c.rs_errors = e;
    Some(c)
}

/// The AOS header (version 1) of a VCDU.
pub fn vcdu_header(v: &mut [u8], scid: u32, vcid: u32, counter: u32, fhp: usize) {
    v[0] = (1 << 6) | (scid >> 2 & 0x3F) as u8;
    v[1] = ((scid & 3) << 6) as u8 | (vcid & 0x3F) as u8;
    v[2] = (counter >> 16) as u8;
    v[3] = (counter >> 8) as u8;
    v[4] = counter as u8;
    v[5] = 0;
    v[6] = 0;
    v[7] = 0;
    v[8] = (fhp >> 8 & 7) as u8;
    v[9] = fhp as u8;
}

/// A CADU (sync word, RS, randomised) of a VCDU with 882 bytes of data.
pub fn encode_vcdu(scid: u32, vcid: u32, counter: u32, fhp: usize, data: &[u8]) -> Vec<u8> {
    let mut v = [0u8; VCDU_BYTES];
    vcdu_header(&mut v, scid, vcid, counter, fhp);
    let n = data.len().min(ZONE);
    v[10..10 + n].copy_from_slice(&data[..n]);
    ccsds::encode_frame(&v, 4, true)
}

// ------------------------------------------------------------------ bits
/// `n` (<= 32) bits at `pos`, MSB first; bits past the end read as zero.
#[inline]
pub fn get_bits(d: &[u8], pos: usize, n: usize) -> u32 {
    let byte = pos >> 3;
    let off = pos & 7;
    let mut w = 0u64;
    for i in 0..5 {
        w = w << 8 | d.get(byte + i).copied().unwrap_or(0) as u64;
    }
    if n + off <= 40 {
        ((w >> (40 - off - n)) & ((1u64 << n) - 1)) as u32
    } else {
        let hi = get_bits(d, pos, 16);
        let lo = get_bits(d, pos + 16, n - 16);
        hi << (n - 16) | lo
    }
}

/// Writes `n` bits of `v` at `pos`, MSB first (bits past the end are dropped).
pub fn put_bits(d: &mut [u8], mut pos: usize, n: usize, v: u32) {
    for i in (0..n).rev() {
        let m = 0x80u8 >> (pos & 7);
        if let Some(b) = d.get_mut(pos >> 3) {
            if v >> i & 1 != 0 {
                *b |= m;
            } else {
                *b &= !m;
            }
        }
        pos += 1;
    }
}

/// Bits appended MSB first (the instrument streams are not byte aligned).
#[derive(Clone, Debug, Default)]
pub struct BitWriter {
    pub bytes: Vec<u8>,
    pub nbit: usize,
    acc: u8,
}

impl BitWriter {
    pub fn put(&mut self, v: u64, n: usize) {
        for i in (0..n).rev() {
            self.acc = self.acc << 1 | (v >> i & 1) as u8;
            self.nbit += 1;
            if self.nbit == 8 {
                self.bytes.push(self.acc);
                self.nbit = 0;
                self.acc = 0;
            }
        }
    }
    pub fn pad_to_byte(&mut self) {
        while self.nbit != 0 {
            self.put(0, 1);
        }
    }
}

// ------------------------------------------------------------------ VIRR
pub const VIRR_FRAME_BYTES: usize = 26050;
pub const VIRR_CHANNELS: usize = 10;
pub const VIRR_WIDTH: usize = 2048;
pub const VIRR_WORD_BIT: usize = 436 * 8 + 2;
pub const VIRR_LINE_MS: f64 = 1000.0 / 6.0;
pub const VIRR_SYNC: u64 =
    0b1010_0001_0001_0110_1111_1101_0111_0001_1001_1101_1000_0011_1100_1001_0101;
const VIRR_TIME: usize = 26041 * 8 + 2;

#[derive(Clone, Debug)]
pub struct VirrLine {
    pub days: u32,
    pub ms: u32,
    /// VIRR_CHANNELS x VIRR_WIDTH, channel major, 10 bit.
    pub px: Vec<u16>,
}

impl Default for VirrLine {
    fn default() -> Self {
        VirrLine {
            days: 0,
            ms: 0,
            px: vec![0; VIRR_CHANNELS * VIRR_WIDTH],
        }
    }
}

pub fn decode_virr_frame(f: &[u8]) -> Option<VirrLine> {
    if f.len() < VIRR_FRAME_BYTES - 8 {
        return None;
    }
    let mut o = VirrLine::default();
    for i in 0..VIRR_WIDTH {
        for c in 0..VIRR_CHANNELS {
            o.px[c * VIRR_WIDTH + i] =
                get_bits(f, VIRR_WORD_BIT + (i * VIRR_CHANNELS + c) * 10, 10) as u16;
        }
    }
    let mut t = [0u32; 8];
    for (k, v) in t.iter_mut().enumerate() {
        *v = get_bits(f, VIRR_TIME + k * 8, 8);
    }
    o.days = (t[1] & 3) << 10 | t[2] << 2 | t[3] >> 6;
    o.ms = (t[3] & 3) << 24 | t[4] << 16 | t[5] << 8 | t[6];
    Some(o)
}

pub fn encode_virr_frame(l: &VirrLine) -> Vec<u8> {
    let mut f = vec![0u8; VIRR_FRAME_BYTES];
    put_bits(&mut f, 0, 30, (VIRR_SYNC >> 30) as u32);
    put_bits(&mut f, 30, 30, (VIRR_SYNC & 0x3FFF_FFFF) as u32);
    // header bytes that are not all zero (the real ones carry housekeeping)
    for (i, b) in f.iter_mut().enumerate().take(400).skip(8) {
        *b = (0x35 + i * 7) as u8;
    }
    for i in 0..VIRR_WIDTH {
        for c in 0..VIRR_CHANNELS {
            put_bits(
                &mut f,
                VIRR_WORD_BIT + (i * VIRR_CHANNELS + c) * 10,
                10,
                (l.px[c * VIRR_WIDTH + i] & 0x3FF) as u32,
            );
        }
    }
    let t = [
        0u32,
        l.days >> 10 & 3,
        (l.days >> 2) & 0xFF,
        (l.days & 3) << 6 | (l.ms >> 24 & 3),
        (l.ms >> 16) & 0xFF,
        (l.ms >> 8) & 0xFF,
        l.ms & 0xFF,
    ];
    for (k, &v) in t.iter().enumerate().skip(1) {
        put_bits(&mut f, VIRR_TIME + k * 8, 8, v);
    }
    f
}

// ------------------------------------------------------------------ MWRI
/// MWRI (FY-3D virtual channel 10) and MWRI-2 (FY-3F / FY-3H virtual channel 42): frames on a sync
/// word, channels of 16-bit pixels scanned right to left, a time stamp.
pub struct MwriCfg {
    pub channels: usize,
    pub width: usize,
    pub sync: u64,
    pub sync_bits: usize,
    pub frame_bytes: usize,
    pub data_byte: usize,
    pub ch_stride: usize,
    pub little_endian: bool,
    pub period_sec: f64,
}

static MWRI: MwriCfg = MwriCfg {
    channels: 10,
    width: 266,
    sync: 0xEB90_1ACF_FC1D,
    sync_bits: 48,
    frame_bytes: 7546,
    data_byte: 200,
    ch_stride: 727,
    little_endian: true,
    period_sec: 1.7,
};
static MWRI2: MwriCfg = MwriCfg {
    channels: 26,
    width: 492,
    sync: 0xA7F8_AAAA_EB90_352E,
    sync_bits: 64,
    frame_bytes: 43000,
    data_byte: 1008,
    ch_stride: 1604,
    little_endian: false,
    period_sec: 1.8,
};

pub fn mwri_cfg(inst: Inst) -> &'static MwriCfg {
    if inst == Inst::Mwri2 { &MWRI2 } else { &MWRI }
}

#[derive(Clone, Debug, Default)]
pub struct MwriLine {
    /// Seconds since 1970 (0: not plausible).
    pub time: f64,
    /// channels x width, channel major, left to right.
    pub px: Vec<u16>,
}

const EPOCH_2000_DAYS: f64 = 10957.0;

pub fn decode_mwri_frame(inst: Inst, f: &[u8]) -> Option<MwriLine> {
    let c = mwri_cfg(inst);
    if f.len() < c.frame_bytes {
        return None;
    }
    let mut px = vec![0u16; c.channels * c.width];
    for ch in 0..c.channels {
        for i in 0..c.width {
            let p = c.data_byte + ch * c.ch_stride + i * 2;
            let v = if c.little_endian {
                (f[p + 1] as u16) << 8 | f[p] as u16
            } else {
                (f[p] as u16) << 8 | f[p + 1] as u16
            };
            px[ch * c.width + (c.width - 1 - i)] = v;
        }
    }
    let t = if inst == Inst::Mwri2 {
        let days = (f[18] as u32) << 8 | f[19] as u32;
        let ms = (f[20] as u64) << 24
            | (f[21] as u64) << 16
            | (f[22] as u64) << 8
            | (f[23] & 0xF0) as u64;
        (EPOCH_2000_DAYS + days as f64) * 86400.0 + ms as f64 / 1e4 + 12.0 * 3600.0
    } else {
        let days = (f[14] as u32) << 8 | f[15] as u32;
        let ms = (f[16] as u64) << 24
            | (f[17] as u64) << 16
            | (f[18] as u64) << 8
            | (f[19] & 0xF0) as u64;
        let sub = ((f[20] & 3) as u32) << 8 | f[21] as u32;
        (EPOCH_2000_DAYS + days as f64) * 86400.0
            + ms as f64 / 1e3
            + sub as f64 / 512.0
            + 12.0 * 3600.0
    };
    Some(MwriLine {
        time: if t > 1.1e9 && t < 3.0e9 { t } else { 0.0 },
        px,
    })
}

pub fn encode_mwri_frame(inst: Inst, l: &MwriLine) -> Vec<u8> {
    let c = mwri_cfg(inst);
    let mut out = vec![0u8; c.frame_bytes];
    for i in 0..c.sync_bits / 8 {
        out[i] = (c.sync >> (c.sync_bits - 8 - 8 * i)) as u8;
    }
    for (i, b) in out.iter_mut().enumerate().take(200).skip(c.sync_bits / 8) {
        *b = (0x3C + i * 11) as u8;
    }
    for ch in 0..c.channels {
        for i in 0..c.width {
            let p = c.data_byte + ch * c.ch_stride + i * 2;
            let v =
                l.px.get(ch * c.width + (c.width - 1 - i))
                    .copied()
                    .unwrap_or(0);
            if c.little_endian {
                out[p] = v as u8;
                out[p + 1] = (v >> 8) as u8;
            } else {
                out[p] = (v >> 8) as u8;
                out[p + 1] = v as u8;
            }
        }
    }
    let tt = l.time - 12.0 * 3600.0 - EPOCH_2000_DAYS * 86400.0;
    let days = (tt / 86400.0).floor().max(0.0) as u32;
    let rem = tt - days as f64 * 86400.0;
    if inst == Inst::Mwri2 {
        let ms = ((rem * 1e4).round() as u64) & !0xF;
        out[18] = (days >> 8) as u8;
        out[19] = days as u8;
        out[20] = (ms >> 24) as u8;
        out[21] = (ms >> 16) as u8;
        out[22] = (ms >> 8) as u8;
        out[23] = ms as u8;
    } else {
        // the low four bits of the field are not part of the time (16 ms steps)
        let ms = ((rem * 1e3).floor() as u64) & !0xF;
        out[14] = (days >> 8) as u8;
        out[15] = days as u8;
        out[16] = (ms >> 24) as u8;
        out[17] = (ms >> 16) as u8;
        out[18] = (ms >> 8) as u8;
        out[19] = ms as u8;
        out[20] = 0;
        out[21] = 0;
    }
    out
}

// ------------------------------------------------------------------ frame sync
/// A bit stream cut into frames: a sync word (exact), then a fixed length. Frames include the sync.
#[derive(Clone, Debug)]
pub struct FrameSync {
    sync: u64,
    sync_bits: usize,
    frame_bits: usize,
    mask: u64,
    shift: u64,
    inside: bool,
    cur: Vec<u8>,
    nbits: usize,
    acc: u8,
}

impl FrameSync {
    pub fn new(sync: u64, sync_bits: usize, frame_bits: usize) -> Self {
        FrameSync {
            sync,
            sync_bits,
            frame_bits,
            mask: if sync_bits >= 64 {
                !0
            } else {
                (1u64 << sync_bits) - 1
            },
            shift: 0,
            inside: false,
            cur: Vec::new(),
            nbits: 0,
            acc: 0,
        }
    }
    #[inline]
    fn bit(&mut self, bit: u8) {
        self.acc = self.acc << 1 | bit;
        self.nbits += 1;
        if self.nbits.is_multiple_of(8) {
            self.cur.push(self.acc);
        }
    }
    /// Bytes in; each complete frame to `cb`. A new sync word inside a frame ends the old one padded.
    pub fn push(&mut self, d: &[u8], cb: &mut impl FnMut(&[u8])) {
        for &byte in d {
            for k in (0..8).rev() {
                let bit = byte >> k & 1;
                self.shift = (self.shift << 1 | bit as u64) & self.mask;
                if self.inside {
                    self.bit(bit);
                    if self.nbits == self.frame_bits {
                        cb(&self.cur);
                        self.inside = false;
                        self.cur.clear();
                    }
                }
                if self.shift == self.sync {
                    if self.inside {
                        self.cur.resize(self.frame_bits / 8, 0);
                        cb(&self.cur);
                    }
                    self.inside = true;
                    self.cur.clear();
                    self.nbits = 0;
                    self.acc = 0;
                    for s in (0..self.sync_bits).rev() {
                        self.bit((self.sync >> s & 1) as u8);
                    }
                }
            }
        }
    }
    /// Lost data: zeros stand in for it, so a frame in progress stays the right length.
    pub fn gap(&mut self, bytes: usize, cb: &mut impl FnMut(&[u8])) {
        self.shift = 0;
        if !self.inside {
            return;
        }
        let room = self.frame_bits - self.nbits;
        if bytes * 8 >= room {
            self.cur.resize(self.frame_bits / 8, 0);
            cb(&self.cur);
            self.inside = false;
            self.cur.clear();
            self.nbits = 0;
            return;
        }
        for _ in 0..bytes * 8 {
            self.bit(0);
        }
    }
}

// ------------------------------------------------------------------ MERSI
pub struct MersiCfg {
    pub ch250: usize,
    pub ch1000: usize,
    pub width250: usize,
    pub head_bits: usize,
    pub scan250_bits: usize,
    pub scan1000_bits: usize,
    /// Pixel data starts at this byte / bit of a scan frame (after its sync word).
    pub img_byte: usize,
    pub img_bit: usize,
    pub ms_scale: f64,
    pub time3g: bool,
}

#[allow(clippy::too_many_arguments)]
const fn mc(
    ch250: usize,
    ch1000: usize,
    width250: usize,
    head_bits: usize,
    scan250_bits: usize,
    scan1000_bits: usize,
    img_byte: usize,
    ms_scale: f64,
    time3g: bool,
) -> MersiCfg {
    MersiCfg {
        ch250,
        ch1000,
        width250,
        head_bits,
        scan250_bits,
        scan1000_bits,
        img_byte,
        img_bit: 6,
        ms_scale,
        time3g,
    }
}

static MERSI1: MersiCfg = mc(5, 15, 8192, 206_048, 99_120, 25_392, 92, 1e3, false);
static MERSI2: MersiCfg = mc(6, 19, 8192, 1_329_256, 98_856, 25_128, 59, 1e3, false);
static MERSI3: MersiCfg = mc(6, 19, 8192, 1_329_256, 98_904, 25_176, 65, 1e4, false);
static MERSILL: MersiCfg = mc(2, 16, 6144, 419_176, 74_976, 19_680, 146, 1e4, false);
static MERSIRM: MersiCfg = mc(0, 8, 1560 * 4, 42_864, 18_816, 18_816, 2, 1e4, true);

pub fn mersi_cfg(inst: Inst) -> &'static MersiCfg {
    match inst {
        Inst::Mersi2 => &MERSI2,
        Inst::Mersi3 => &MERSI3,
        Inst::MersiLL => &MERSILL,
        Inst::MersiRM => &MERSIRM,
        _ => &MERSI1,
    }
}

pub const MERSI_HEAD_SYNC: u64 = 0x55AA_55AA_55AA;
pub const MERSI_SCAN_SYNC: u32 = 0b0111_1111_1111_1000_0000_0000_0100;
/// Seconds between two scans (10 rows of the 1 km grid).
pub const MERSI_SCAN_SEC: f64 = 1.5;

/// One row of one channel of the picture (1 km grid, 8 bit), as it grows: a 250 m channel's row is
/// the average of the lines of its four that arrived so far.
#[derive(Clone, Debug)]
pub struct MersiRow {
    /// Scan counted from the first heard by this reader.
    pub scan: u64,
    /// Seconds since 1970 of the scan's head frame (on-board clock; 0 when unknown).
    pub time: f64,
    /// Row 0 .. 9 in the scan.
    pub row: usize,
    pub ch: usize,
    pub px: Vec<u8>,
}

/// Reads the MERSI bit stream of a virtual channel (882 bytes a VCDU) into picture rows.
pub struct MersiReader {
    cfg: &'static MersiCfg,
    sh_head: u64,
    sh_scan: u32,
    cur: Vec<u8>,
    cur_bits: usize,
    cur_size: usize,
    byte_acc: u8,
    inside: bool,
    was_head: bool,
    last_time: f64,
    scan: Option<u64>,
    scan_time: f64,
    acc: Vec<u32>,
    cnt: Vec<u8>,
    pub scans: u64,
    pub lines: u64,
}

impl MersiReader {
    pub fn new(inst: Inst) -> Self {
        let cfg = mersi_cfg(inst);
        let w = cfg.width250 / 4;
        MersiReader {
            cfg,
            sh_head: 0,
            sh_scan: 0,
            cur: Vec::new(),
            cur_bits: 0,
            cur_size: 0,
            byte_acc: 0,
            inside: false,
            was_head: false,
            last_time: 0.0,
            scan: None,
            scan_time: 0.0,
            acc: vec![0; cfg.ch250 * 10 * w],
            cnt: vec![0; cfg.ch250 * 10],
            scans: 0,
            lines: 0,
        }
    }

    fn grid(&self) -> usize {
        self.cfg.width250 / 4
    }

    #[inline]
    fn take_bit(&mut self, bit: u8, out: &mut Vec<MersiRow>) {
        self.byte_acc = self.byte_acc << 1 | bit;
        self.cur_bits += 1;
        if self.cur_bits.is_multiple_of(8) {
            self.cur.push(self.byte_acc);
        }
        if self.cur_bits == 80 && !self.was_head && self.cur.len() >= 2 {
            // the marker says which kind of scan line this is: its length
            let marker = (self.cur[0] as usize) << 2 | (self.cur[1] as usize) >> 6;
            self.cur_size = if self.cfg.ch250 > 0 && marker < self.cfg.ch250 * 40 {
                self.cfg.scan250_bits
            } else {
                self.cfg.scan1000_bits
            };
        }
        if self.cur_bits >= self.cur_size {
            self.frame_done(out);
        }
    }

    /// Payload bytes of the virtual channel; the rows that changed go to `out`.
    pub fn push(&mut self, d: &[u8], out: &mut Vec<MersiRow>) {
        for &byte in d {
            for k in (0..8).rev() {
                let bit = byte >> k & 1;
                self.sh_head = (self.sh_head << 1 | bit as u64) & 0xFFFF_FFFF_FFFF;
                self.sh_scan = (self.sh_scan << 1 | bit as u32) & 0x0FFF_FFFF;
                if self.inside {
                    // the frames have fixed lengths: no sync search inside one (12-bit pixels hold
                    // the 28-bit scan sync now and then; the C++ restarted the frame there)
                    self.take_bit(bit, out);
                    continue;
                }
                if self.sh_head == MERSI_HEAD_SYNC {
                    self.start(true, self.cfg.head_bits);
                } else if self.sh_scan == MERSI_SCAN_SYNC {
                    let n = if self.cfg.ch250 > 0 {
                        self.cfg.scan250_bits
                    } else {
                        self.cfg.scan1000_bits
                    };
                    self.start(false, n);
                }
            }
        }
    }

    fn start(&mut self, head: bool, size: usize) {
        self.inside = true;
        self.was_head = head;
        self.cur.clear();
        self.cur_bits = 0;
        self.cur_size = size;
        self.byte_acc = 0;
    }

    /// Lost data: zeros stand in for the lost bits; a frame that would end inside the gap ends there.
    pub fn gap(&mut self, bytes: usize, out: &mut Vec<MersiRow>) {
        self.sh_head = 0;
        self.sh_scan = 0;
        let mut n = bytes * 8;
        while self.inside && n > 0 {
            self.take_bit(0, out);
            n -= 1;
        }
    }

    fn frame_done(&mut self, out: &mut Vec<MersiRow>) {
        self.inside = false;
        if self.was_head {
            self.head();
        } else {
            self.scan_line(out);
        }
        self.cur.clear();
    }

    fn head(&mut self) {
        if self.cur.len() < 24 {
            return;
        }
        let f = &self.cur;
        let c = self.cfg;
        let t = if !c.time3g {
            let n = |a: u8, b: u8| ((a & 15) << 4) | (b >> 4);
            let t0 = n(f[12], f[13]);
            let t1 = n(f[13], f[11]);
            let t2 = n(f[11], f[12]);
            let t3 = n(f[9], f[10]);
            let t4 = n(f[10], f[8]);
            let t5 = n(f[8], f[9]);
            let days = (t0 as u32) << 8 | t1 as u32;
            let ms = (t2 as u64) << 24 | (t3 as u64) << 16 | (t4 as u64) << 8 | t5 as u64;
            let sub = ((f[19] & 15) as u32) << 8 | f[17] as u32;
            (EPOCH_2000_DAYS + days as f64) * 86400.0
                + ms as f64 / c.ms_scale
                + sub as f64 / 3950.0
                + 12.0 * 3600.0
        } else {
            let days = (f[9] as u32) << 8 | f[10] as u32;
            let ms =
                (f[11] as u64) << 24 | (f[12] as u64) << 16 | (f[13] as u64) << 8 | f[14] as u64;
            (EPOCH_2000_DAYS + days as f64) * 86400.0 + ms as f64 / c.ms_scale + 12.0 * 3600.0
        };
        self.last_time = if t > 1.1e9 && t < 3.0e9 { t } else { 0.0 };
    }

    fn scan_line(&mut self, out: &mut Vec<MersiRow>) {
        if self.cur.len() < 4 {
            return;
        }
        let c = self.cfg;
        let marker = (self.cur[0] as usize) << 2 | (self.cur[1] as usize) >> 6;
        let c250end = c.ch250 * 40;
        if marker >= c250end + c.ch1000 * 10 {
            return;
        }
        if marker == 0 {
            self.scan = Some(self.scan.map_or(0, |s| s + 1));
            self.scan_time = self.last_time;
            self.acc.fill(0);
            self.cnt.fill(0);
            self.scans += 1;
        }
        let Some(scan) = self.scan else { return };
        let w = self.grid();
        let base = c.img_byte * 8 + c.img_bit;
        let f = &self.cur;
        let (ch, row, px) = if marker < c250end {
            let ch = marker / 40;
            let row = (marker % 40) / 4;
            let a = &mut self.acc[(ch * 10 + row) * w..(ch * 10 + row + 1) * w];
            let mut x = 0;
            while x < c.width250 {
                let b = get_bits(f, base + x * 12, 24);
                a[x / 4] += b >> 12;
                a[(x + 1) / 4] += b & 0xFFF;
                x += 2;
            }
            let k = &mut self.cnt[ch * 10 + row];
            *k = k.saturating_add(1);
            let d = 4 * *k as u32;
            let px: Vec<u8> = a.iter().map(|&v| ((v / d) >> 4).min(255) as u8).collect();
            (ch, row, px)
        } else {
            let m = marker - c250end;
            let px: Vec<u8> = (0..w)
                .map(|x| (get_bits(f, base + x * 12, 12) >> 4) as u8)
                .collect();
            (c.ch250 + m / 10, m % 10, px)
        };
        self.lines += 1;
        out.push(MersiRow {
            scan,
            time: self.scan_time,
            row,
            ch,
            px,
        });
    }
}

/// A scan for the test signal: a head frame and the lines of every channel. `pixel(ch, x, y)` is the
/// 12-bit value at the 250 m or 1 km grid position of that channel, y counted in lines of that grid.
pub fn encode_mersi_scan(
    inst: Inst,
    scan: usize,
    time: f64,
    pixel: &dyn Fn(usize, usize, usize) -> u16,
    out: &mut BitWriter,
) {
    let c = mersi_cfg(inst);
    let w = c.width250 / 4;
    out.put(MERSI_HEAD_SYNC, 48);
    let mut head = vec![0u8; c.head_bits / 8];
    let tt = time - 12.0 * 3600.0 - EPOCH_2000_DAYS * 86400.0;
    let days = (tt / 86400.0).floor().max(0.0) as u32;
    let rem = tt - days as f64 * 86400.0;
    let ms = (rem * c.ms_scale).round() as u64;
    if !c.time3g {
        let (t0, t1) = ((days >> 8) as u8, days as u8);
        let (t2, t3, t4, t5) = (
            (ms >> 24) as u8,
            (ms >> 16) as u8,
            (ms >> 8) as u8,
            ms as u8,
        );
        head[8] = ((t4 & 15) << 4) | (t5 >> 4);
        head[9] = ((t5 & 15) << 4) | (t3 >> 4);
        head[10] = ((t3 & 15) << 4) | (t4 >> 4);
        head[11] = ((t1 & 15) << 4) | (t2 >> 4);
        head[12] = ((t2 & 15) << 4) | (t0 >> 4);
        head[13] = ((t0 & 15) << 4) | (t1 >> 4);
    } else {
        head[9] = (days >> 8) as u8;
        head[10] = days as u8;
        head[11] = (ms >> 24) as u8;
        head[12] = (ms >> 16) as u8;
        head[13] = (ms >> 8) as u8;
        head[14] = ms as u8;
    }
    for (i, b) in head.iter_mut().enumerate().take(4000).skip(24) {
        *b = (0x20 + i * 13) as u8;
    }
    for &b in &head {
        out.put(b as u64, 8);
    }
    let base = c.img_byte * 8 + c.img_bit;
    let mut scan_line = |marker: usize, bits: usize, npx: usize, ch: usize, y: usize| {
        out.put(MERSI_SCAN_SYNC as u64, 28);
        let mut body = vec![0u8; bits / 8 + 2];
        put_bits(&mut body, 0, 10, marker as u32);
        for x in 0..npx {
            put_bits(
                &mut body,
                base + x * 12,
                12,
                (pixel(ch, x, y) & 0xFFF) as u32,
            );
        }
        for i in 0..bits {
            out.put((body[i >> 3] >> (7 - (i & 7)) & 1) as u64, 1);
        }
    };
    for ch in 0..c.ch250 {
        for l in 0..40 {
            scan_line(ch * 40 + l, c.scan250_bits, c.width250, ch, scan * 40 + l);
        }
    }
    for ch in 0..c.ch1000 {
        for l in 0..10 {
            scan_line(
                c.ch250 * 40 + ch * 10 + l,
                c.scan1000_bits,
                w,
                c.ch250 + ch,
                scan * 10 + l,
            );
        }
    }
}

// ------------------------------------------------------------------ test picture
/// The test pictures' 10-bit pixel of a channel at (x, y) (the C++ constants, 6.283 included).
#[allow(clippy::approx_constant)]
pub fn test_pixel(c: usize, x: usize, y: usize) -> u16 {
    let fx = x as f64 / 2048.0;
    let fy = (y % 64) as f64 / 64.0;
    let mut v = match c % 3 {
        0 => 100.0 + 700.0 * fx + 100.0 * (fy * 6.283).sin(),
        1 => 200.0 + 600.0 * fy + 100.0 * (fx * 25.13).cos(),
        _ => {
            let dx = x as f64 - 1024.0;
            let dy = ((y % 64) * 8) as f64 - 256.0;
            512.0 + 350.0 * ((dx * dx + dy * dy).sqrt() / 60.0).cos()
        }
    };
    if c >= 7 {
        v = 1023.0 - v;
    }
    if x % 256 < 3 || y % 16 < 1 {
        v = 940.0;
    }
    v.round().clamp(0.0, 1023.0) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diff_coder_round_trip_under_ambiguity() {
        let mut e = DiffEncoder::default();
        let mut d = DiffDecoder::default();
        let data: Vec<(u8, u8)> = (0..200u32)
            .map(|i| ((i * 7 % 3 == 0) as u8, (i % 5 < 2) as u8))
            .collect();
        let rails: Vec<(u8, u8)> = data.iter().map(|&(h, l)| e.push(h, l)).collect();
        // straight
        let back: Vec<(u8, u8)> = rails.iter().map(|&(x, y)| d.push(x, y)).collect();
        assert_eq!(back, data);
        // both rails inverted (a half turn): the same data after the first pair
        let mut d = DiffDecoder::default();
        let back: Vec<(u8, u8)> = rails.iter().map(|&(x, y)| d.push(x ^ 1, y ^ 1)).collect();
        assert_eq!(back[1..], data[1..]);
    }

    #[test]
    fn bits_round_trip() {
        let mut b = vec![0u8; 16];
        put_bits(&mut b, 5, 27, 0x5AB_CDEF);
        assert_eq!(get_bits(&b, 5, 27), 0x5AB_CDEF);
        assert_eq!(get_bits(&b, 120, 24), 0);
        put_bits(&mut b, 125, 10, 0x3FF);
        assert_eq!(get_bits(&b, 125, 3), 7);
    }

    #[test]
    fn virr_frame_round_trip() {
        let mut l = VirrLine {
            days: 3000,
            ms: 36_123_456,
            ..Default::default()
        };
        for c in 0..VIRR_CHANNELS {
            for x in 0..VIRR_WIDTH {
                l.px[c * VIRR_WIDTH + x] = test_pixel(c, x, 5);
            }
        }
        let f = encode_virr_frame(&l);
        assert_eq!(get_bits(&f, 0, 30) as u64, VIRR_SYNC >> 30);
        let o = decode_virr_frame(&f).unwrap();
        assert_eq!(o.days, 3000);
        assert_eq!(o.ms, 36_123_456);
        assert_eq!(o.px, l.px);
        assert!(decode_virr_frame(&f[..100]).is_none());
    }

    #[test]
    fn mwri_frames_round_trip() {
        for inst in [Inst::Mwri, Inst::Mwri2] {
            let c = mwri_cfg(inst);
            let l = MwriLine {
                time: 1.7e9 + 36000.0,
                px: (0..c.channels * c.width).map(|i| (i * 37) as u16).collect(),
            };
            let f = encode_mwri_frame(inst, &l);
            let o = decode_mwri_frame(inst, &f).unwrap();
            assert_eq!(o.px, l.px);
            assert!((o.time - l.time).abs() < 0.02, "{} {}", o.time, l.time);
            let mut fs = FrameSync::new(c.sync, c.sync_bits, c.frame_bytes * 8);
            let mut n = 0;
            let mut stream = vec![0x11u8; 100];
            stream.extend_from_slice(&f);
            stream.extend_from_slice(&f);
            fs.push(&stream, &mut |fr: &[u8]| {
                assert_eq!(fr, &f[..]);
                n += 1;
            });
            assert_eq!(n, 2);
        }
    }

    #[test]
    fn mersi_scans_round_trip() {
        for inst in [
            Inst::Mersi1,
            Inst::Mersi2,
            Inst::Mersi3,
            Inst::MersiLL,
            Inst::MersiRM,
        ] {
            let pix = |ch: usize, x: usize, y: usize| test_pixel(ch, x, y) << 2;
            let mut bw = BitWriter::default();
            bw.put(0x1234, 13);
            encode_mersi_scan(inst, 0, 1.7e9, &pix, &mut bw);
            encode_mersi_scan(inst, 1, 1.7e9 + 1.5, &pix, &mut bw);
            bw.pad_to_byte();
            let mut r = MersiReader::new(inst);
            let mut rows = Vec::new();
            for z in bw.bytes.chunks(ZONE) {
                r.push(z, &mut rows);
            }
            let c = mersi_cfg(inst);
            assert_eq!(
                r.lines as usize,
                2 * (c.ch250 * 40 + c.ch1000 * 10),
                "{inst:?}"
            );
            let w = inst.width();
            // the last version of each row of scan 1
            let last = |ch: usize, row: usize| {
                rows.iter()
                    .rev()
                    .find(|m| m.scan == 1 && m.ch == ch && m.row == row)
                    .unwrap()
            };
            let m = last(c.ch250, 3);
            assert!((m.time - (1.7e9 + 1.5)).abs() < 0.01, "{inst:?} {}", m.time);
            for x in 0..w {
                assert_eq!(m.px[x], (pix(c.ch250, x, 13) >> 4) as u8);
            }
            if c.ch250 > 0 {
                let m = last(0, 2);
                for x in (0..w).step_by(97) {
                    let s: u32 = (0..4)
                        .flat_map(|dy| (0..4).map(move |dx| (dx, dy)))
                        .map(|(dx, dy)| pix(0, 4 * x + dx, 40 + 8 + dy) as u32)
                        .sum();
                    assert_eq!(m.px[x], ((s / 16) >> 4) as u8, "{inst:?} x {x}");
                }
            }
        }
    }

    #[test]
    fn cadu_round_trip() {
        let data: Vec<u8> = (0..ZONE).map(|i| (i * 3) as u8).collect();
        let mut c = encode_vcdu(51, 5, 0x123456, 0x7FF, &data);
        assert_eq!(&c[..4], &[0x1A, 0xCF, 0xFC, 0x1D]);
        c[50] ^= 0x40;
        let d = decode_cadu(&c[4..]).unwrap();
        assert_eq!((d.scid, d.vcid, d.counter, d.fhp), (51, 5, 0x123456, 0x7FF));
        assert_eq!(d.data, data);
        assert_eq!(d.rs_errors, 1);
        assert_eq!(inst_for_vcid(51, 5, 0), Some(Inst::Virr));
        assert_eq!(inst_for_vcid(64, 35, 1), Some(Inst::MersiRM));
        assert_eq!(sat_index_by_scid(51), Some(2));
    }
}
