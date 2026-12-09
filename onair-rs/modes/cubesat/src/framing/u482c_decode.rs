// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp` and `cubesat_more.cpp`, re-implemented there after gr-satellites (Daniel Estevez EA4GPZ
// and contributors, GPL-3.0-or-later: u482c_decode, ccsds_concatenated_deframer, usp_deframer, ngham_deframer, mobitex_deframer,
// tubix20_reframer) and ngham.c of the NGHam reference code (Jon Petter Skagmo LA3JPA, LGPL-3.0).

use super::*;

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

pub(super) fn put_u32(v: &mut Vec<u8>, a: u32) {
    v.extend_from_slice(&a.to_be_bytes());
}

pub(super) fn put_golay(v: &mut Vec<u8>, field: u32) {
    let g = golay_encode(field);
    v.extend_from_slice(&[(g >> 16) as u8, (g >> 8) as u8, g as u8]);
}

pub(super) fn rs_block(d: &[u8]) -> Vec<u8> {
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

pub(super) fn concat_block(frame: &[u8], p: &ConcatParams) -> Vec<u8> {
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
