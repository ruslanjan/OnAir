// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 (Fengyun-3 polar orbit) AHRPT and MPT, the layers above the demodulator, both directions
// (port of core/src/fy3/fy3_proto.cpp). The instrument formats follow SatDump's fengyun3 plug-in
// (GPL-3.0-or-later, Aang23 and contributors, https://github.com/SatDump/SatDump,
// plugins/fengyun3_support): the frame layouts, sync words and field positions are its findings;
// the code is written for RustyAirSDR.

use super::*;

pub fn sat_index_by_scid(scid: u32) -> Option<usize> {
    SATS.iter().position(|s| s.scid == scid)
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

pub fn mwri_cfg(inst: Inst) -> &'static MwriCfg {
    if inst == Inst::Mwri2 { &MWRI2 } else { &MWRI }
}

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
