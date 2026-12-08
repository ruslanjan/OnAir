// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CubeSat framings without any radio, both directions (the test signals are built with the code they are checked by):
//!
//! * GOMspace NanoCom AX100 Mode 5: ASM 0x930B51DE, a Golay (24,12) length field (low 8 bits the length, 0x100 convolutional code,
//!   0x200 CCSDS scrambler, 0x400 Reed-Solomon (255,223)), the CSP packet.
//! * AX100 Mode 6: a Reed-Solomon (255,223) coded CSP packet inside a G3RUH scrambled HDLC frame (no FCS).
//! * CCSDS: ASM 0x1ACFFC1D, a randomised dual basis RS (255,223) block of a fixed length.
//! * GOMspace U482C: sync 0xC3AA6655, Golay length field, optional K = 7 convolutional code (terminated), scrambler and RS.
//! * CCSDS concatenated: the convolutional code running over the ASM and the RS block (interleave, basis, NRZ-M as configured).
//! * USP (SPUTNIX): a 64 bit sync word, a 64 symbol PLS code (48 or 223 data bytes), the CCSDS convolutional code over the scrambled,
//!   dual basis RS block holding a little endian length and the AX.25 frame.
//! * NGHam: sync 0x5DE62A7E, a 24 bit size tag, a scrambled RS code word (16 or 32 parity bytes) of a header byte, the payload and CRC-16.
//! * Mobitex / Mobitex-NX (BEESAT, TECHNOSAT): sync 0x5765 / 0x0EF0, control bytes with a (12,8) FEC byte, a callsign with CRC-16, then
//!   blocks of 18 data bytes + CRC in the (12,8) code, interleaved and scrambled.
//! * CSP v1 header (CubeSat Space Protocol).
//!
//! Port of `core/src/cubesat/cubesat_proto.cpp` and `cubesat_more.cpp`, re-implemented there after gr-satellites (Daniel Estevez EA4GPZ
//! and contributors, GPL-3.0-or-later: u482c_decode, ccsds_concatenated_deframer, usp_deframer, ngham_deframer, mobitex_deframer,
//! tubix20_reframer) and ngham.c of the NGHam reference code (Jon Petter Skagmo LA3JPA, LGPL-3.0).

use crate::fec::*;

/// The framings (the C++ `cubesat::Framing`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Framing {
    Ax25Afsk1200 = 0,
    Ax25G3ruh,
    Ax100Mode5,
    Ax100Mode6,
    CcsdsRs,
    U482c,
    CcsdsConcat,
    Usp,
    Ngham,
    Mobitex,
}

pub const NUM_FRAMINGS: usize = 10;
pub const ALL_FRAMINGS: [Framing; NUM_FRAMINGS] = [
    Framing::Ax25Afsk1200,
    Framing::Ax25G3ruh,
    Framing::Ax100Mode5,
    Framing::Ax100Mode6,
    Framing::CcsdsRs,
    Framing::U482c,
    Framing::CcsdsConcat,
    Framing::Usp,
    Framing::Ngham,
    Framing::Mobitex,
];

impl Framing {
    pub fn name(self) -> &'static str {
        match self {
            Framing::Ax25Afsk1200 => "AX.25 AFSK 1200",
            Framing::Ax25G3ruh => "AX.25 G3RUH FSK",
            Framing::Ax100Mode5 => "AX100 Mode 5 (ASM + Golay)",
            Framing::Ax100Mode6 => "AX100 Mode 6 (HDLC + RS)",
            Framing::CcsdsRs => "CCSDS RS (255,223)",
            Framing::U482c => "GOMspace U482C",
            Framing::CcsdsConcat => "CCSDS concatenated (Viterbi + RS)",
            Framing::Usp => "USP (SPUTNIX)",
            Framing::Ngham => "NGHam",
            Framing::Mobitex => "Mobitex / BEESAT",
        }
    }
    pub fn short(self) -> &'static str {
        match self {
            Framing::Ax25Afsk1200 => "AFSK",
            Framing::Ax25G3ruh => "G3RUH",
            Framing::Ax100Mode5 => "AX100 M5",
            Framing::Ax100Mode6 => "AX100 M6",
            Framing::CcsdsRs => "CCSDS",
            Framing::U482c => "U482C",
            Framing::CcsdsConcat => "CCSDS conc",
            Framing::Usp => "USP",
            Framing::Ngham => "NGHam",
            Framing::Mobitex => "Mobitex",
        }
    }
    pub fn from_index(i: usize) -> Option<Framing> {
        ALL_FRAMINGS.get(i).copied()
    }
}

pub const ASM_AX100: u32 = 0x930B_51DE;
pub const ASM_CCSDS: u32 = 0x1ACF_FC1D;
pub const RS_PARITY: usize = 32;
pub const RS_MAX_DATA: usize = 223;
pub const AX100_VITERBI: u32 = 0x100;
pub const AX100_SCRAMBLER: u32 = 0x200;
pub const AX100_RS: u32 = 0x400;

fn put_u32(v: &mut Vec<u8>, a: u32) {
    v.extend_from_slice(&a.to_be_bytes());
}

fn put_golay(v: &mut Vec<u8>, field: u32) {
    let g = golay_encode(field);
    v.extend_from_slice(&[(g >> 16) as u8, (g >> 8) as u8, g as u8]);
}

fn rs_block(d: &[u8]) -> Vec<u8> {
    let mut b = d[..d.len().min(RS_MAX_DATA)].to_vec();
    let p = rs_parity(&b);
    b.extend(p);
    b
}

// ---------------------------------------------------------------- AX100, CCSDS

/// Mode 5: ASM, Golay field, scrambled RS block.
pub fn ax100_mode5_encode(csp: &[u8]) -> Vec<u8> {
    let mut b = rs_block(csp);
    ccsds_randomize(&mut b);
    let mut v = Vec::new();
    put_u32(&mut v, ASM_AX100);
    put_golay(&mut v, (b.len() as u32 & 0xFF) | AX100_SCRAMBLER | AX100_RS);
    v.extend(b);
    v
}

/// Mode 6: the RS block that goes into the HDLC frame.
pub fn ax100_mode6_encode(csp: &[u8]) -> Vec<u8> {
    rs_block(csp)
}

/// CCSDS: ASM and the randomised dual basis block of `frame_len` bytes (33 ..= 255; data zero padded).
pub fn ccsds_encode(data: &[u8], frame_len: usize) -> Vec<u8> {
    let fl = frame_len.clamp(RS_PARITY + 1, 255);
    let mut d = data[..data.len().min(fl - RS_PARITY)].to_vec();
    d.resize(fl - RS_PARITY, 0);
    let p = rs_parity_dual(&d);
    d.extend(p);
    ccsds_randomize(&mut d);
    let mut v = Vec::new();
    put_u32(&mut v, ASM_CCSDS);
    v.extend(d);
    v
}

/// Mode 5 body after the Golay field. The CSP packet and the RS byte errors (None: no RS code). None: refused.
pub fn ax100_mode5_decode(body: &[u8], flags: u32) -> Option<(Vec<u8>, Option<usize>)> {
    if flags & AX100_VITERBI != 0 {
        return None; // the convolutional code is not used by any known AX100 transmitter in Mode 5
    }
    let mut b = body.to_vec();
    if flags & AX100_SCRAMBLER != 0 {
        ccsds_randomize(&mut b);
    }
    let (csp, e) = if flags & AX100_RS != 0 {
        if b.len() <= RS_PARITY {
            return None;
        }
        let e = rs_decode(&mut b)?;
        b.truncate(b.len() - RS_PARITY);
        (b, Some(e))
    } else {
        (b, None)
    };
    (csp.len() >= 4).then_some((csp, e))
}

/// Mode 6: the bytes of an HDLC frame (no FCS) as an RS block.
pub fn ax100_mode6_decode(h: &[u8]) -> Option<(Vec<u8>, usize)> {
    if h.len() <= RS_PARITY + 4 || h.len() > 255 {
        return None;
    }
    let mut b = h.to_vec();
    let e = rs_decode(&mut b)?;
    b.truncate(b.len() - RS_PARITY);
    Some((b, e))
}

/// CCSDS block after the ASM.
pub fn ccsds_decode(block: &[u8]) -> Option<(Vec<u8>, usize)> {
    if block.len() <= RS_PARITY || block.len() > 255 {
        return None;
    }
    let mut b = block.to_vec();
    ccsds_randomize(&mut b);
    let e = rs_decode_dual(&mut b)?;
    b.truncate(b.len() - RS_PARITY);
    Some((b, e))
}

// ---------------------------------------------------------------- CSP

/// CSP v1 header: priority 2, source 5, destination 5, destination port 6, source port 6, flags 8 bits, big endian.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CspHeader {
    pub prio: u8,
    pub src: u8,
    pub dst: u8,
    pub dport: u8,
    pub sport: u8,
    pub flags: u8,
}

pub fn parse_csp(p: &[u8]) -> Option<CspHeader> {
    if p.len() < 4 {
        return None;
    }
    let v = u32::from_be_bytes([p[0], p[1], p[2], p[3]]);
    Some(CspHeader {
        prio: (v >> 30) as u8,
        src: ((v >> 25) & 31) as u8,
        dst: ((v >> 20) & 31) as u8,
        dport: ((v >> 14) & 63) as u8,
        sport: ((v >> 8) & 63) as u8,
        flags: v as u8,
    })
}

pub fn build_csp(h: &CspHeader, payload: &[u8]) -> Vec<u8> {
    let v = ((h.prio as u32 & 3) << 30)
        | ((h.src as u32 & 31) << 25)
        | ((h.dst as u32 & 31) << 20)
        | ((h.dport as u32 & 63) << 14)
        | ((h.sport as u32 & 63) << 8)
        | h.flags as u32;
    let mut o = v.to_be_bytes().to_vec();
    o.extend_from_slice(payload);
    o
}

impl CspHeader {
    /// "2: 1 -> 10, port 31 <- 0, flags 0x00"
    pub fn text(&self) -> String {
        let mut f = Vec::new();
        for (bit, n) in [(8u8, "HMAC"), (4, "XTEA"), (2, "RDP"), (1, "CRC32")] {
            if self.flags & bit != 0 {
                f.push(n);
            }
        }
        format!(
            "prio {}, {} -> {}, port {} -> {}{}",
            self.prio,
            self.src,
            self.dst,
            self.sport,
            self.dport,
            if f.is_empty() {
                String::new()
            } else {
                format!(", {}", f.join(" "))
            }
        )
    }
}

// ---------------------------------------------------------------- U482C

pub const SYNC_U482C: u32 = 0xC3AA_6655;
pub const U482C_CONV: u32 = 0x100;
pub const U482C_SCRAMBLER: u32 = 0x200;
pub const U482C_RS: u32 = 0x400;

/// Sync word, Golay field, coded packet.
pub fn u482c_encode(packet: &[u8], flags: u32) -> Vec<u8> {
    let rs = flags & U482C_RS != 0;
    let conv = flags & U482C_CONV != 0;
    let max = match (conv, rs) {
        (true, true) => 94,
        (true, false) => 126,
        (false, true) => 223,
        (false, false) => 255,
    };
    let mut p = packet[..packet.len().min(max)].to_vec();
    if rs {
        let par = rs_parity(&p);
        p.extend(par);
    }
    if flags & U482C_SCRAMBLER != 0 {
        ccsds_randomize(&mut p);
    }
    let mut frame_len = p.len();
    let mut body = p.clone();
    if conv {
        let mut bits = bits_of(&p);
        bits.extend([0u8; 6]);
        let mut st = 0;
        let sym = conv_encode(&bits, ConvKind::NasaDsnUninv, &mut st);
        frame_len = 2 * (p.len() + 1);
        body = pack_bits(&sym, frame_len * 8);
    }
    let mut v = Vec::new();
    put_u32(&mut v, SYNC_U482C);
    put_golay(&mut v, (frame_len as u32 & 0xFF) | (flags & 0x700));
    v.extend(body);
    v
}

/// After the sync word: the packet, the RS byte errors (None without RS) and the flags.
pub fn u482c_decode(a: &[u8]) -> Option<(Vec<u8>, Option<usize>, u32)> {
    if a.len() < 4 {
        return None;
    }
    let lf = golay_decode(((a[0] as u32) << 16) | ((a[1] as u32) << 8) | a[2] as u32)?;
    let flags = lf & 0x700;
    let frame_len = (lf & 0xFF) as usize;
    let body = &a[3..];
    if frame_len == 0 || frame_len > body.len() {
        return None;
    }
    let mut p = if flags & U482C_CONV != 0 {
        let len = (frame_len / 2).checked_sub(1).filter(|&l| l > 0)?;
        let nsym = (len * 8 + 6) * 2;
        let hb = bits_of(&body[..frame_len]);
        if hb.len() < nsym {
            return None;
        }
        let soft: Vec<f32> = hb[..nsym]
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        let bits = conv_viterbi(&soft, ConvKind::NasaDsnUninv, true)?;
        pack_bits(&bits, len * 8)
    } else {
        body[..frame_len].to_vec()
    };
    if flags & U482C_SCRAMBLER != 0 {
        ccsds_randomize(&mut p);
    }
    let mut rs_err = None;
    if flags & U482C_RS != 0 {
        if p.len() <= RS_PARITY {
            return None;
        }
        rs_err = Some(rs_decode(&mut p)?);
        p.truncate(p.len() - RS_PARITY);
    }
    (!p.is_empty()).then_some((p, rs_err, flags))
}

// ---------------------------------------------------------------- CCSDS concatenated

/// The CCSDS concatenated code's parameters (what gr-satellites' satellite table chooses per satellite).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConcatParams {
    /// Data bytes of the frame (parity not included).
    pub frame_size: usize,
    pub interleave: usize,
    pub dual_basis: bool,
    /// NRZ-M precoding before the convolutional code.
    pub differential: bool,
    pub scrambler: bool,
    pub conv: ConvKind,
}

impl Default for ConcatParams {
    fn default() -> Self {
        ConcatParams {
            frame_size: 223,
            interleave: 1,
            dual_basis: true,
            differential: false,
            scrambler: true,
            conv: ConvKind::Ccsds,
        }
    }
}

impl ConcatParams {
    pub fn block_bytes(&self) -> usize {
        self.frame_size + 32 * self.interleave.max(1)
    }
    pub fn valid(&self) -> bool {
        let i = self.interleave.max(1);
        self.frame_size >= i
            && self.frame_size.is_multiple_of(i)
            && self.frame_size / i <= 223
            && i <= 8
    }
}

fn concat_block(frame: &[u8], p: &ConcatParams) -> Vec<u8> {
    let il = p.interleave.max(1);
    let mut d = frame[..frame.len().min(p.frame_size)].to_vec();
    d.resize(p.frame_size, 0);
    let k = p.frame_size / il;
    let mut blk = vec![0u8; p.block_bytes()];
    for j in 0..il {
        let cw: Vec<u8> = (0..k).map(|i| d[i * il + j]).collect();
        let par = if p.dual_basis {
            rs_parity_dual(&cw)
        } else {
            rs_parity(&cw)
        };
        for i in 0..k {
            blk[i * il + j] = cw[i];
        }
        for i in 0..32 {
            blk[(k + i) * il + j] = par[i];
        }
    }
    if p.scrambler {
        ccsds_randomize(&mut blk);
    }
    blk
}

/// The code symbols (0 / 1): a coded lead, the ASM, the block and a short tail (the encoder runs continuously, as a transmitter's does).
pub fn ccsds_concat_encode(frame: &[u8], p: &ConcatParams) -> Vec<u8> {
    let mut by = vec![0x55u8; 8];
    put_u32(&mut by, ASM_CCSDS);
    by.extend(concat_block(frame, p));
    by.extend([0x55u8; 4]);
    let mut bits = bits_of(&by);
    if p.differential {
        let mut prev = 0;
        for b in bits.iter_mut() {
            prev ^= *b;
            *b = prev;
        }
    }
    let mut st = 0;
    conv_encode(&bits, p.conv, &mut st)
}

/// The block after the ASM (Viterbi output, NRZ-M decoded): the frame and the byte errors put right.
pub fn ccsds_concat_decode(block: &[u8], p: &ConcatParams) -> Option<(Vec<u8>, usize)> {
    if !p.valid() || block.len() < p.block_bytes() {
        return None;
    }
    let il = p.interleave.max(1);
    let mut b = block[..p.block_bytes()].to_vec();
    if p.scrambler {
        ccsds_randomize(&mut b);
    }
    let nn = b.len() / il;
    let mut frame = vec![0u8; p.frame_size];
    let mut errs = 0;
    for j in 0..il {
        let mut cw: Vec<u8> = (0..nn).map(|i| b[i * il + j]).collect();
        errs += if p.dual_basis {
            rs_decode_dual(&mut cw)?
        } else {
            rs_decode(&mut cw)?
        };
        for i in 0..nn - 32 {
            frame[i * il + j] = cw[i];
        }
    }
    Some((frame, errs))
}

// ---------------------------------------------------------------- USP

pub const USP_SYNC: [u8; 8] = [80, 114, 246, 75, 45, 144, 177, 245];
pub const USP_PLS_BITS: usize = 64;
pub const USP_MAX_SYMBOLS: usize = 4080;
/// The PLS codes of the 48 and 223 data byte blocks (scrambled).
const USP_PLS: [u64; 2] = [0x719D_83C9_5342_2DFA, 0x24C8_D69C_0617_78AF];

/// The code symbols (0 / 1) after the preamble: sync word, PLS, coded block. The AX.25 frame (no FCS) at most 219 bytes.
pub fn usp_encode(ax25: &[u8]) -> Vec<u8> {
    let len = ax25.len().min(219);
    let code = usize::from(len + 4 > 48);
    let data_len = if code == 1 { 223 } else { 48 };
    let mut d = vec![0u8; data_len];
    d[2] = len as u8;
    d[3] = (len >> 8) as u8;
    d[4..4 + len].copy_from_slice(&ax25[..len]);
    let par = rs_parity_dual(&d);
    d.extend(par);
    ccsds_randomize(&mut d);
    let mut out = bits_of(&USP_SYNC);
    for k in (0..64).rev() {
        out.push(((USP_PLS[code] >> k) & 1) as u8);
    }
    let mut st = 0;
    out.extend(conv_encode(&bits_of(&d), ConvKind::Ccsds, &mut st));
    out
}

fn usp_code(soft: &[f32]) -> usize {
    let mut corr = [0f32; 2];
    for (c, v) in corr.iter_mut().enumerate() {
        for (k, &s) in soft.iter().take(64).enumerate() {
            let s = if s.is_finite() { s } else { 0.0 };
            *v += if (USP_PLS[c] >> (63 - k)) & 1 != 0 {
                s
            } else {
                -s
            };
        }
    }
    usize::from(corr[1] > corr[0])
}

/// The soft symbols that follow the sync word of a frame whose PLS is `soft[..64]`.
pub fn usp_frame_symbols(pls: &[f32]) -> usize {
    let dl = if usp_code(pls) == 1 { 223 } else { 48 };
    USP_PLS_BITS + (dl + 32) * 16
}

/// soft: the PLS and the coded block (> 0 is a 1). The AX.25 frame, the byte errors and the data block length.
pub fn usp_decode(soft: &[f32]) -> Option<(Vec<u8>, usize, usize)> {
    if soft.len() < USP_PLS_BITS + 2 * 8 * 80 {
        return None;
    }
    let data_len = if usp_code(soft) == 1 { 223 } else { 48 };
    let nsym = (data_len + 32) * 16;
    if soft.len() < 64 + nsym {
        return None;
    }
    let bits = conv_viterbi(&soft[64..64 + nsym], ConvKind::Ccsds, false)?;
    let mut d = pack_bits(&bits, (data_len + 32) * 8);
    ccsds_randomize(&mut d);
    let e = rs_decode_dual(&mut d)?;
    let len = d[2] as usize | ((d[3] as usize) << 8);
    if len == 0 || len + 4 > data_len {
        return None;
    }
    Some((d[4..4 + len].to_vec(), e, data_len))
}

// ---------------------------------------------------------------- NGHam

pub const SYNC_NGHAM: u32 = 0x5DE6_2A7E;
pub const NGH_TAG: [u32; 7] = [
    0x3B49CD, 0x4DDA57, 0x76939A, 0x9BB4AE, 0xA0FD63, 0xD66EF9, 0xED2734,
];
const NGH_PL: [usize; 7] = [28, 60, 92, 124, 156, 188, 220];
const NGH_FULL: [usize; 7] = [31, 63, 95, 127, 159, 191, 223];
pub const NGH_CW: [usize; 7] = [47, 79, 111, 159, 191, 223, 255];

/// The size index nearest the tag (at most 6 bit errors).
pub fn ngham_size(tag: u32) -> Option<usize> {
    let (best, d) = (0..7)
        .map(|i| (i, (tag ^ NGH_TAG[i]).count_ones()))
        .min_by_key(|&(_, d)| d)?;
    (d <= 6).then_some(best)
}

/// Sync word, size tag and scrambled code word. `rs`: false sends no parity (zeros).
pub fn ngham_encode(payload: &[u8], flags: u8, rs: bool) -> Vec<u8> {
    let len = payload.len().min(220);
    let sz = NGH_PL.iter().position(|&p| len <= p).unwrap_or(6);
    let mut v = Vec::new();
    put_u32(&mut v, SYNC_NGHAM);
    let t = NGH_TAG[sz];
    v.extend_from_slice(&[(t >> 16) as u8, (t >> 8) as u8, t as u8]);
    let mut cw = vec![((NGH_PL[sz] - len) as u8 & 0x1F) | ((flags << 5) & 0xE0)];
    cw.extend_from_slice(&payload[..len]);
    let crc = crc16_x25(&cw);
    cw.extend_from_slice(&crc.to_be_bytes());
    cw.resize(NGH_FULL[sz], 0);
    let nr = NGH_CW[sz] - NGH_FULL[sz];
    let par = if rs {
        rs_parity_n(&cw, nr)
    } else {
        vec![0u8; nr]
    };
    cw.extend(par);
    ccsds_randomize(&mut cw);
    v.extend(cw);
    v
}

/// After the sync word: the payload, the RS byte errors (0 when the CRC passed at once) and the flags.
pub fn ngham_decode(a: &[u8]) -> Option<(Vec<u8>, usize, u8)> {
    if a.len() < 3 + 47 {
        return None;
    }
    let best = ngham_size(((a[0] as u32) << 16) | ((a[1] as u32) << 8) | a[2] as u32)?;
    let cw_len = NGH_CW[best];
    if a.len() < 3 + cw_len {
        return None;
    }
    let mut cw = a[3..3 + cw_len].to_vec();
    ccsds_randomize(&mut cw);
    let check = |c: &[u8]| -> Option<(Vec<u8>, u8)> {
        let pad = (c[0] & 0x1F) as usize;
        let len = NGH_PL[best].checked_sub(pad)?;
        let crc = crc16_x25(&c[..len + 1]);
        if crc != u16::from_be_bytes([c[len + 1], c[len + 2]]) {
            return None;
        }
        Some((c[1..1 + len].to_vec(), c[0] >> 5))
    };
    if let Some((p, f)) = check(&cw) {
        return Some((p, 0, f));
    }
    let e = rs_decode_n(&mut cw, cw_len - NGH_FULL[best])?;
    let (p, f) = check(&cw)?;
    Some((p, e, f))
}

// ---------------------------------------------------------------- Mobitex

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MobitexVariant {
    Default,
    Beesat1,
    Beesat9,
}

pub const SYNC_MOBITEX: u16 = 0x5765;
pub const SYNC_MOBITEX_NX: u16 = 0x0EF0;
pub const MOB_BLOCK: usize = 30;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MobitexFrame {
    pub control: [u8; 2],
    /// "" for BEESAT-1.
    pub callsign: String,
    /// 18 data bytes each.
    pub blocks: Vec<Vec<u8>>,
    pub block_ok: Vec<bool>,
    /// Bits the FEC codes put right.
    pub bit_errors: usize,
    /// The frame as gr-satellites' tubix20_reframer outputs it: control, callsign, its CRC, the blocks, 0xAA, a 32 bit little endian
    /// error map, 0xBB.
    pub reframed: Vec<u8>,
}

pub fn mob_header(v: MobitexVariant) -> usize {
    if v == MobitexVariant::Beesat1 { 3 } else { 11 }
}
pub fn mobitex_max_bytes(v: MobitexVariant) -> usize {
    mob_header(v) + 32 * MOB_BLOCK
}

/// The additive scrambler (GNU Radio lfsr: mask 0x22, seed 0x1FF, length 9).
struct MobLfsr(u32);
impl MobLfsr {
    fn next(&mut self) -> u8 {
        let out = (self.0 & 1) as u8;
        let nb = (self.0 & 0x22).count_ones() & 1;
        self.0 = (self.0 >> 1) | (nb << 9);
        out
    }
}

/// Sync word, header, blocks. control[0] low 5 bits are set to the block count - 1.
pub fn mobitex_encode(f: &MobitexFrame, nx: bool, variant: MobitexVariant) -> Vec<u8> {
    let nb = f.blocks.len().clamp(1, 32);
    let mut v = Vec::new();
    v.extend_from_slice(&(if nx { SYNC_MOBITEX_NX } else { SYNC_MOBITEX }).to_be_bytes());
    let c0 = (f.control[0] & 0xE0) | ((nb - 1) as u8 & 0x1F);
    let c1 = f.control[1];
    v.push(c0);
    v.push(c1);
    v.push((((hamming12_encode(c0) & 0xF) << 4) | (hamming12_encode(c1) & 0xF)) as u8);
    if variant != MobitexVariant::Beesat1 {
        let mut cs: Vec<u8> = f.callsign.bytes().take(6).collect();
        cs.resize(6, b' ');
        let crc = crc16_xmodem(&cs);
        v.extend(cs);
        v.extend_from_slice(&crc.to_be_bytes());
    }
    let mut lf = MobLfsr(0x1FF);
    for b in 0..nb {
        let mut d = f.blocks.get(b).cloned().unwrap_or_default();
        d.resize(18, 0);
        let crc = crc16_x25(&d);
        d.extend_from_slice(&crc.to_be_bytes());
        let mut coded = Vec::with_capacity(30);
        for i in (0..20).step_by(2) {
            let w0 = hamming12_encode(d[i]);
            let w1 = hamming12_encode(d[i + 1]);
            coded.push((w0 >> 4) as u8);
            coded.push((((w0 & 0xF) << 4) | (w1 >> 8)) as u8);
            coded.push(w1 as u8);
        }
        let y = bits_of(&coded);
        let mut x = vec![0u8; 240];
        for (i, &bit) in y.iter().enumerate() {
            x[interleave_index(i)] = bit;
        }
        for bit in x.iter_mut() {
            *bit ^= lf.next();
        }
        v.extend(pack_bits(&x, 240));
    }
    v
}

fn callsign_ok(t: &[u8]) -> bool {
    crc16_xmodem(&t[..6]) == u16::from_be_bytes([t[6], t[7]])
}

/// The callsign field (8 bytes) with up to `max_flips` bit errors put right: the corrected bytes and the flips.
fn fix_callsign(cs: &[u8], max_flips: usize) -> Option<([u8; 8], usize)> {
    let mut t = [0u8; 8];
    t.copy_from_slice(&cs[..8]);
    if callsign_ok(&t) {
        return Some((t, 0));
    }
    if max_flips == 0 {
        return None;
    }
    for i in 0..64 {
        t[i >> 3] ^= 1 << (i & 7);
        if callsign_ok(&t) {
            return Some((t, 1));
        }
        if max_flips >= 2 {
            for j in i + 1..64 {
                t[j >> 3] ^= 1 << (j & 7);
                if callsign_ok(&t) {
                    return Some((t, 2));
                }
                t[j >> 3] ^= 1 << (j & 7);
            }
        }
        t[i >> 3] ^= 1 << (i & 7);
    }
    None
}

fn control_bytes(a: &[u8]) -> Option<(u8, u8, usize)> {
    let (c0, s0) = hamming12_decode(((a[0] as u16) << 4) | (a[2] >> 4) as u16);
    let (c1, s1) = hamming12_decode(((a[1] as u16) << 4) | (a[2] & 0xF) as u16);
    if s0 == 2 || s1 == 2 {
        return None;
    }
    Some((c0, c1, usize::from(s0 == 1) + usize::from(s1 == 1)))
}

/// The frame's length in bits after the sync word, from its header (the early check of the stream hunter); None: not a frame.
pub fn mobitex_early(a: &[u8], variant: MobitexVariant, check_call: bool) -> Option<usize> {
    if a.len() < 11 {
        return None;
    }
    let (c0, _, _) = control_bytes(a)?;
    if check_call {
        fix_callsign(&a[3..11], 2)?;
    }
    let nb = if variant == MobitexVariant::Beesat9 {
        32
    } else {
        (c0 & 0x1F) as usize + 1
    };
    let hv = if variant == MobitexVariant::Beesat1 {
        MobitexVariant::Beesat1
    } else {
        MobitexVariant::Default
    };
    Some((mob_header(hv) + nb * MOB_BLOCK) * 8)
}

/// After the sync word: header and blocks. None when the control FEC, the callsign CRC (up to 2 bits flipped) or every block CRC fails.
pub fn mobitex_decode(a: &[u8], variant: MobitexVariant) -> Option<MobitexFrame> {
    let hl = mob_header(variant);
    if a.len() < hl + MOB_BLOCK {
        return None;
    }
    let mut f = MobitexFrame::default();
    let (c0, c1, e) = control_bytes(a)?;
    f.bit_errors = e;
    f.control = [c0, c1];
    let nb = if variant == MobitexVariant::Beesat9 {
        32
    } else {
        (c0 & 0x1F) as usize + 1
    };
    let mut cs_bytes = [0u8; 8];
    if variant != MobitexVariant::Beesat1 {
        let (t, flips) = fix_callsign(&a[3..11], 2)?;
        if t[..6].iter().any(|&c| !(0x20..=0x7E).contains(&c)) {
            return None;
        }
        cs_bytes = t;
        f.bit_errors += flips;
        f.callsign = String::from_utf8_lossy(&t[..6]).trim_end().to_string();
    }
    if (a.len() - hl) / MOB_BLOCK < nb {
        return None;
    }
    let mut lf = MobLfsr(0x1FF);
    let mut ok_blocks = 0;
    let mut err_map = 0u32;
    for b in 0..nb {
        let start = hl + b * MOB_BLOCK;
        let mut x = bits_of(&a[start..start + MOB_BLOCK]);
        for bit in x.iter_mut() {
            *bit ^= lf.next();
        }
        let y: Vec<u8> = (0..240).map(|i| x[interleave_index(i)]).collect();
        let by = pack_bits(&y, 240);
        let mut d = Vec::with_capacity(20);
        for i in (0..MOB_BLOCK).step_by(3) {
            let w0 = ((by[i] as u16) << 4) | (by[i + 1] >> 4) as u16;
            let w1 = (((by[i + 1] & 0xF) as u16) << 8) | by[i + 2] as u16;
            let (m0, e0) = hamming12_decode(w0);
            let (m1, e1) = hamming12_decode(w1);
            f.bit_errors += usize::from(e0 == 1) + usize::from(e1 == 1);
            d.push(m0);
            d.push(m1);
        }
        let ok = crc16_x25(&d[..18]) == u16::from_be_bytes([d[18], d[19]]);
        if ok {
            ok_blocks += 1;
        } else {
            err_map |= 1 << b;
        }
        d.truncate(18);
        f.blocks.push(d);
        f.block_ok.push(ok);
    }
    if ok_blocks == 0 {
        return None;
    }
    let r = &mut f.reframed;
    r.push(c0);
    r.push(c1);
    if variant != MobitexVariant::Beesat1 {
        r.extend_from_slice(&cs_bytes);
    }
    for d in &f.blocks {
        r.extend_from_slice(d);
    }
    r.push(0xAA);
    r.extend_from_slice(&err_map.to_le_bytes());
    r.push(0xBB);
    Some(f)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rnd(n: usize, seed: u64) -> Vec<u8> {
        let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        (0..n)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                (s >> 32) as u8
            })
            .collect()
    }

    #[test]
    fn ax100_and_ccsds() {
        let csp = build_csp(
            &CspHeader {
                prio: 2,
                src: 1,
                dst: 10,
                dport: 31,
                sport: 0,
                flags: 0,
            },
            b"hello",
        );
        let a = ax100_mode5_encode(&csp);
        let lf = golay_decode(u32::from_be_bytes([0, a[4], a[5], a[6]])).unwrap();
        let mut body = a[7..].to_vec();
        body[3] ^= 0x11;
        let (got, e) = ax100_mode5_decode(&body, lf & 0xF00).unwrap();
        assert_eq!((got.as_slice(), e), (csp.as_slice(), Some(1)));
        assert_eq!(parse_csp(&got).unwrap().dport, 31);
        let m6 = ax100_mode6_encode(&csp);
        assert_eq!(ax100_mode6_decode(&m6).unwrap().0, csp);
        let c = ccsds_encode(b"ccsds", 100);
        assert_eq!(c.len(), 104);
        let (d, _) = ccsds_decode(&c[4..]).unwrap();
        assert_eq!(&d[..5], b"ccsds");
    }

    #[test]
    fn u482c_round_trips() {
        for flags in [
            U482C_RS | U482C_SCRAMBLER,
            U482C_CONV | U482C_RS | U482C_SCRAMBLER,
            U482C_CONV,
            0,
        ] {
            let p = rnd(60, flags as u64);
            let a = u482c_encode(&p, flags);
            let (got, _, fl) = u482c_decode(&a[4..]).unwrap();
            assert_eq!(got, p);
            assert_eq!(fl, flags);
        }
    }

    #[test]
    fn ngham_round_trips() {
        for len in [5usize, 28, 29, 100, 220] {
            let p = rnd(len, len as u64);
            let a = ngham_encode(&p, 5, true);
            let mut b = a[4..].to_vec();
            b[10] ^= 0x42;
            b[1] ^= 0x01;
            let (got, e, f) = ngham_decode(&b).unwrap();
            assert_eq!((got, e, f), (p, 1, 5));
        }
    }

    #[test]
    fn concat_and_usp() {
        let p = ConcatParams {
            frame_size: 446,
            interleave: 2,
            ..ConcatParams::default()
        };
        let d = rnd(446, 4);
        let blk = concat_block(&d, &p);
        assert_eq!(ccsds_concat_decode(&blk, &p).unwrap(), (d, 0));
        let ax = rnd(100, 8);
        let s = usp_encode(&ax);
        let soft: Vec<f32> = s[64..]
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(usp_frame_symbols(&soft), soft.len());
        let (got, e, dl) = usp_decode(&soft).unwrap();
        assert_eq!((got, e, dl), (ax, 0, 223));
    }

    #[test]
    fn mobitex_round_trips() {
        for variant in [
            MobitexVariant::Default,
            MobitexVariant::Beesat1,
            MobitexVariant::Beesat9,
        ] {
            let nb = if variant == MobitexVariant::Beesat9 {
                32
            } else {
                5
            };
            let f = MobitexFrame {
                control: [0x20, 0x02],
                callsign: if variant == MobitexVariant::Beesat1 {
                    String::new()
                } else {
                    "DP0TBB".into()
                },
                blocks: (0..nb).map(|b| rnd(18, b as u64 + 1)).collect(),
                ..MobitexFrame::default()
            };
            let a = mobitex_encode(&f, true, variant);
            let mut body = a[2..].to_vec();
            for i in (40..body.len() * 8).step_by(37) {
                body[i / 8] ^= 0x80 >> (i % 8);
            }
            let g = mobitex_decode(&body, variant).unwrap();
            assert_eq!(g.blocks, f.blocks);
            assert_eq!(g.callsign, f.callsign);
            assert!(g.block_ok.iter().all(|&o| o));
            assert!(g.bit_errors > 0);
        }
    }
}
