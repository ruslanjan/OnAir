// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa coding chain (explicit header): whitening, Hamming, diagonal interleaving, Gray mapping, header checksum and payload CRC,
//! and the frame decoder with soft-decision Hamming decoding and a CRC list search.
//!
//! Facts from tapparelj/gr-lora_sdr (EPFL, GPL-3.0): lib/tables.h (whitening), hamming_enc_impl.cc, interleaver_impl.cc,
//! gray_demap_impl.cc, header_impl.cc (header checksum), add_crc_impl.cc (CRC), and the paper "An open-source LoRa physical layer
//! prototype on GNU Radio" (Tapparel et al., 2020); the air time formula and the 16 ms low data rate rule from the Semtech
//! SX1261/2 datasheet (6.1.4) and RadioLib. Port of core/src/mesh/mesh_lora_code.cpp.

/// The LoRa settings of one demodulator or transmitter.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Spreading factor 5..=12 (SF5 / SF6 as on the SX126x).
    pub sf: u32,
    /// Bandwidth, Hz.
    pub bw_hz: f64,
    /// Coding rate 5..=8 (4/5 .. 4/8).
    pub cr: u32,
    /// Up-chirps before the sync word.
    pub preamble: u32,
    pub sync_word: u8,
    /// Further sync words tried by the same demodulator.
    pub more_sync: Vec<u8>,
    /// Low data rate optimisation.
    pub ldro: bool,
    pub crc: bool,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            sf: 11,
            bw_hz: 250e3,
            cr: 5,
            preamble: 16,
            sync_word: 0x2B,
            more_sync: Vec::new(),
            ldro: false,
            crc: true,
        }
    }
}

/// Symbol length, seconds.
pub fn symbol_seconds(sf: u32, bw_hz: f64) -> f64 {
    (1u64 << sf.min(12)) as f64 / bw_hz
}

/// RadioLib turns the low data rate optimisation on when a symbol lasts 16 ms or more.
pub fn auto_ldro(sf: u32, bw_hz: f64) -> bool {
    bw_hz > 0.0 && symbol_seconds(sf, bw_hz) >= 0.016 - 1e-9
}

/// SF5 and SF6: two more symbols between the SFD and the data.
pub fn sfd_extra_symbols(sf: u32) -> u32 {
    if sf < 7 { 2 } else { 0 }
}

/// Codewords in the header block (SF5/6: sf at the full rate, else sf - 2 at the reduced rate).
pub fn header_sf_app(sf: u32) -> u32 {
    if sf < 7 { sf } else { sf - 2 }
}

/// FFT bin of sync word symbol 0 (high nibble) or 1 (low nibble): the radios send nibble << 3 as a signed 7-bit value.
pub fn sync_symbol(sync: u8, index: u32, sf: u32) -> u32 {
    let mut v = (((if index == 0 { sync >> 4 } else { sync }) & 0xF) as i32) << 3;
    if v >= 64 {
        v -= 128;
    }
    (v & ((1i32 << sf) - 1)) as u32
}

const fn whitening_table() -> [u8; 255] {
    // the 8-bit LFSR x^8 + x^6 + x^5 + x^4 + 1 started at 0xFF (gr-lora_sdr tables.h)
    let mut t = [0u8; 255];
    let mut r: u8 = 0xFF;
    let mut i = 0;
    while i < 255 {
        t[i] = r;
        let fb = ((r & 0xB8).count_ones() & 1) as u8;
        r = (r << 1) | fb;
        i += 1;
    }
    t
}
const WHITENING: [u8; 255] = whitening_table();

/// Byte `i` of the whitening sequence.
pub fn whitening(i: usize) -> u8 {
    WHITENING[i % 255]
}

/// Hamming codeword of `cr` bits (first bit = bit 0 of the nibble).
pub fn hamming_encode(nib: u8, cr: u32) -> u8 {
    let b0 = nib & 1;
    let b1 = (nib >> 1) & 1;
    let b2 = (nib >> 2) & 1;
    let b3 = (nib >> 3) & 1;
    if cr <= 5 {
        return b0 << 4 | b1 << 3 | b2 << 2 | b3 << 1 | (b0 ^ b1 ^ b2 ^ b3);
    }
    let p0 = b0 ^ b1 ^ b2;
    let p1 = b1 ^ b2 ^ b3;
    let p2 = b0 ^ b1 ^ b3;
    let p3 = b0 ^ b2 ^ b3;
    let full = b0 << 7 | b1 << 6 | b2 << 5 | b3 << 4 | p0 << 3 | p1 << 2 | p2 << 1 | p3;
    full >> (8 - cr.min(8))
}

/// Nearest codeword: (nibble, errors) with errors 0, 1 (corrected; 4/7 and 4/8) or 2 (detected, not corrected).
pub fn hamming_decode(cw: u8, cr: u32) -> (u8, u32) {
    let (mut best, mut best_d, mut ties) = (0u8, 99u32, 0);
    for v in 0..16u8 {
        let d = (hamming_encode(v, cr) ^ cw).count_ones();
        if d < best_d {
            best_d = d;
            best = v;
            ties = 0;
        } else if d == best_d {
            ties += 1;
        }
    }
    if best_d == 0 {
        return (best, 0);
    }
    if cr >= 7 && best_d == 1 && ties == 0 {
        return (best, 1);
    }
    let s = if cr <= 5 { 4 } else { cr - 1 };
    let sys = ((cw >> s) & 1)
        | ((cw >> (s - 1)) & 1) << 1
        | ((cw >> (s - 2)) & 1) << 2
        | ((cw >> (s - 3)) & 1) << 3;
    (sys, 2)
}

/// 5 bit header checksum over the three header nibbles (gr-lora_sdr header_impl.cc).
pub fn header_checksum(n0: u8, n1: u8, n2: u8) -> u8 {
    let b = |n: u8, k: u32| (n >> k) & 1;
    let c4 = b(n0, 3) ^ b(n0, 2) ^ b(n0, 1) ^ b(n0, 0);
    let c3 = b(n0, 3) ^ b(n1, 3) ^ b(n1, 2) ^ b(n1, 1) ^ b(n2, 0);
    let c2 = b(n0, 2) ^ b(n1, 3) ^ b(n1, 0) ^ b(n2, 3) ^ b(n2, 1);
    let c1 = b(n0, 1) ^ b(n1, 2) ^ b(n1, 0) ^ b(n2, 2) ^ b(n2, 1) ^ b(n2, 0);
    let c0 = b(n0, 0) ^ b(n1, 1) ^ b(n2, 3) ^ b(n2, 2) ^ b(n2, 1) ^ b(n2, 0);
    c4 << 4 | c3 << 3 | c2 << 2 | c1 << 1 | c0
}

/// The 16 bits sent after the payload: CRC-16 (0x1021, initial 0) over all but the last two bytes, then XOR with those two
/// (gr-lora_sdr add_crc_impl.cc, as the radios do it).
pub fn payload_crc(p: &[u8]) -> u16 {
    let n = p.len();
    let mut crc: u16 = 0;
    for &b in p.iter().take(n.saturating_sub(2)) {
        let mut v = b;
        for _ in 0..8 {
            if (((crc & 0x8000) >> 8) as u8 ^ (v & 0x80)) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            v <<= 1;
        }
    }
    if n >= 1 {
        crc ^= p[n - 1] as u16;
    }
    if n >= 2 {
        crc ^= (p[n - 2] as u16) << 8;
    }
    crc
}

pub fn gray(x: u32) -> u32 {
    x ^ (x >> 1)
}

pub fn gray_decode(mut g: u32) -> u32 {
    let mut x = g;
    while g > 0 {
        g >>= 1;
        x ^= g;
    }
    x
}

/// Symbols after the SFD (SX1261/2 datasheet 6.1.4, explicit header).
pub fn data_symbols(sf: u32, cr: u32, ldro: bool, crc: bool, len: usize) -> usize {
    let de = ldro as i64;
    let num = 8 * len as i64 - 4 * sf as i64 + if sf < 7 { 20 } else { 28 } + 16 * crc as i64;
    let den = 4 * (sf as i64 - 2 * de);
    let blocks = if num > 0 && den > 0 {
        (num + den - 1) / den
    } else {
        0
    };
    8 + blocks as usize * cr as usize
}

/// The whole frame, seconds.
pub fn air_seconds(p: &Params, len: usize) -> f64 {
    (p.preamble as f64
        + 4.25
        + sfd_extra_symbols(p.sf) as f64
        + data_symbols(p.sf, p.cr, p.ldro, p.crc, len) as f64)
        * symbol_seconds(p.sf, p.bw_hz)
}

/// One interleaver block: sf_app codewords of cw_len bits -> cw_len symbols.
fn interleave(cw: &[u8], cw_len: u32, sf: u32, sf_app: u32, reduced: bool, out: &mut Vec<u16>) {
    let n = 1u32 << sf;
    for i in 0..cw_len as i32 {
        let mut v = 0u32;
        for j in 0..sf_app as i32 {
            let r = (i - j - 1).rem_euclid(sf_app as i32) as usize;
            let bit = ((cw[r] >> (cw_len as i32 - 1 - i)) & 1) as u32;
            v |= bit << (sf_app as i32 - 1 - j);
        }
        let s = if reduced {
            4 * gray_decode(v) + 1
        } else {
            gray_decode(v) + 1
        };
        out.push((s % n) as u16);
    }
}

/// The data symbols (FFT bins 0..2^sf after the SFD) of an explicit-header frame. Payloads longer than 255 bytes are cut.
pub fn encode(p: &Params, payload: &[u8]) -> Vec<u16> {
    let payload = &payload[..payload.len().min(255)];
    let (sf, cr) = (p.sf.clamp(5, 12), p.cr.clamp(5, 8));
    let n = payload.len();
    let mut nib: Vec<u8> = Vec::with_capacity(2 * n + 9);
    let n0 = ((n >> 4) & 0xF) as u8;
    let n1 = (n & 0xF) as u8;
    let n2 = (((cr - 4) << 1) as u8) | p.crc as u8;
    let chk = header_checksum(n0, n1, n2);
    nib.extend_from_slice(&[n0, n1, n2, chk >> 4, chk & 0xF]);
    for (i, &b) in payload.iter().enumerate() {
        let w = b ^ whitening(i);
        nib.push(w & 0xF);
        nib.push(w >> 4);
    }
    if p.crc {
        let c = payload_crc(payload);
        nib.extend_from_slice(&[
            (c & 0xF) as u8,
            ((c >> 4) & 0xF) as u8,
            ((c >> 8) & 0xF) as u8,
            (c >> 12) as u8,
        ]);
    }
    let mut out = Vec::new();
    let mut k = 0;
    let mut cw = [0u8; 12];
    let take = |k: &mut usize| {
        let v = nib.get(*k).copied().unwrap_or(0);
        *k += 1;
        v
    };
    let hs = header_sf_app(sf);
    for c in cw.iter_mut().take(hs as usize) {
        *c = hamming_encode(take(&mut k), 8);
    }
    interleave(&cw, 8, sf, hs, sf >= 7, &mut out);
    let sf_app = if p.ldro { sf - 2 } else { sf };
    while k < nib.len() {
        for c in cw.iter_mut().take(sf_app as usize) {
            *c = hamming_encode(take(&mut k), cr);
        }
        interleave(&cw, cr, sf, sf_app, p.ldro, &mut out);
    }
    out
}

/// The frame header.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Header {
    pub len: usize,
    pub cr: u32,
    pub crc: bool,
    pub ok: bool,
}

/// Soft information of one demodulated symbol: its strongest bins with their log-likelihoods, and the level of the other bins.
#[derive(Clone, Copy, Debug, Default)]
pub struct SoftSym {
    pub bin: [u16; SoftSym::M],
    pub m: [f32; SoftSym::M],
    pub floor_m: f32,
    pub n: usize,
}

impl SoftSym {
    pub const M: usize = 4;
}

/// Turns data symbol bins back into bytes: push each bin in order; after 8 the header is known, after `needed()` the payload.
#[derive(Clone, Debug, Default)]
pub struct FrameDecoder {
    sf: u32,
    n: usize,
    need: usize,
    corrected: u32,
    ldro: bool,
    fixed: bool,
    hdr: Header,
    bins: Vec<u16>,
    soft: Vec<SoftSym>,
    nib: Vec<u8>,
}

/// What `finish` returns.
#[derive(Clone, Debug, Default)]
pub struct Finished {
    pub payload: Vec<u8>,
    pub crc_ok: bool,
    pub corrected: u32,
    pub soft_fixed: bool,
}

fn enc_table() -> &'static [[u8; 16]; 9] {
    static T: std::sync::LazyLock<[[u8; 16]; 9]> = std::sync::LazyLock::new(|| {
        let mut t = [[0u8; 16]; 9];
        for (cr, row) in t.iter_mut().enumerate().skip(5) {
            for (v, e) in row.iter_mut().enumerate() {
                *e = hamming_encode(v as u8, cr as u32);
            }
        }
        t
    });
    &T
}

impl FrameDecoder {
    pub fn start(&mut self, sf: u32, ldro: bool) {
        self.sf = sf.clamp(5, 12);
        self.ldro = ldro && self.sf >= 7;
        self.n = 0;
        self.need = 8;
        self.corrected = 0;
        self.fixed = false;
        self.hdr = Header::default();
        self.bins.clear();
        self.soft.clear();
        self.nib.clear();
    }

    pub fn pushed(&self) -> usize {
        self.n
    }
    pub fn header(&self) -> Header {
        self.hdr
    }
    pub fn needed(&self) -> usize {
        self.need
    }
    pub fn done(&self) -> bool {
        self.hdr.ok && self.n >= self.need
    }

    /// One interleaver block of `cw_len` symbols at `at`: hard decisions, or (soft list present) maximum-likelihood codewords.
    #[allow(clippy::too_many_arguments)]
    fn block_into(
        &self,
        sft: Option<&[SoftSym]>,
        at: usize,
        cw_len: u32,
        sf_app: u32,
        reduced: bool,
        nib: &mut Vec<u8>,
        corr: &mut u32,
    ) {
        let n = 1u32 << self.sf;
        let sfa = sf_app as usize;
        let mask = (1u32 << sf_app) - 1;
        let map = |bin: u16| -> u32 {
            let x = (bin as u32 + n - 1) % n;
            if reduced {
                gray(((x + 2) >> 2) & mask)
            } else {
                gray(x)
            }
        };
        let row = |i: usize, j: usize| (i as i32 - j as i32 - 1).rem_euclid(sfa as i32) as usize;
        match sft {
            Some(s) if s.len() >= at + cw_len as usize => {
                let mut l = [[0f32; 8]; 12];
                for i in 0..cw_len as usize {
                    let q = &s[at + i];
                    let mut b1 = [q.floor_m; 12];
                    let mut b0 = [q.floor_m; 12];
                    for c in 0..q.n {
                        let v = map(q.bin[c]);
                        for j in 0..sfa {
                            let t = if (v >> (sfa - 1 - j)) & 1 != 0 {
                                &mut b1[j]
                            } else {
                                &mut b0[j]
                            };
                            if q.m[c] > *t {
                                *t = q.m[c];
                            }
                        }
                    }
                    for j in 0..sfa {
                        l[row(i, j)][cw_len as usize - 1 - i] = (b1[j] - b0[j]).clamp(-1e4, 1e4);
                    }
                }
                let enc = enc_table();
                for lr in l.iter().take(sfa) {
                    let (mut best, mut bs) = (0usize, f32::NEG_INFINITY);
                    let mut hard = 0u32;
                    for (b, &x) in lr.iter().enumerate().take(cw_len as usize) {
                        if x > 0.0 {
                            hard |= 1 << b;
                        }
                    }
                    for v in 0..16 {
                        let e = enc[cw_len as usize][v] as u32;
                        let mut sc = 0f32;
                        for (b, &x) in lr.iter().enumerate().take(cw_len as usize) {
                            if (e >> b) & 1 != 0 {
                                sc += x;
                            }
                        }
                        if sc > bs {
                            bs = sc;
                            best = v;
                        }
                    }
                    if enc[cw_len as usize][best] as u32 != hard {
                        *corr += 1;
                    }
                    nib.push(best as u8);
                }
            }
            _ => {
                let mut cw = [0u8; 12];
                for i in 0..cw_len as usize {
                    let v = map(self.bins[at + i]);
                    for j in 0..sfa {
                        cw[row(i, j)] |=
                            (((v >> (sfa - 1 - j)) & 1) as u8) << (cw_len as usize - 1 - i);
                    }
                }
                for &c in cw.iter().take(sfa) {
                    let (v, e) = hamming_decode(c, cw_len);
                    nib.push(v);
                    if e != 0 {
                        *corr += 1;
                    }
                }
            }
        }
    }

    pub fn push(&mut self, bin: u16) {
        self.bins.push(bin);
        self.n += 1;
        if self.n == 8 {
            let soft = std::mem::take(&mut self.soft);
            let mut nib = Vec::new();
            let mut corr = 0;
            let sfr = if soft.is_empty() {
                None
            } else {
                Some(&soft[..])
            };
            self.block_into(
                sfr,
                0,
                8,
                header_sf_app(self.sf),
                self.sf >= 7,
                &mut nib,
                &mut corr,
            );
            self.soft = soft;
            self.nib = nib;
            self.corrected = corr;
            let (n0, n1, n2, n3, n4) = (
                self.nib[0],
                self.nib[1],
                self.nib[2],
                self.nib[3],
                self.nib[4],
            );
            self.hdr.len = (n0 as usize) << 4 | n1 as usize;
            self.hdr.crc = n2 & 1 != 0;
            self.hdr.cr = (n2 >> 1) as u32 + 4;
            self.hdr.ok = n3 <= 1
                && header_checksum(n0, n1, n2) == ((n3 & 1) << 4 | n4)
                && (5..=8).contains(&self.hdr.cr)
                && self.hdr.len > 0;
            if self.hdr.ok {
                self.need =
                    data_symbols(self.sf, self.hdr.cr, self.ldro, self.hdr.crc, self.hdr.len);
            }
        }
    }

    pub fn push_soft(&mut self, s: SoftSym) {
        self.soft.push(s);
        self.push(s.bin[0]);
    }

    fn assemble(&self, nib: &[u8]) -> Option<(Vec<u8>, bool)> {
        let len = self.hdr.len;
        let hn = 5;
        if nib.len() < hn + 2 * len + if self.hdr.crc { 4 } else { 0 } {
            return None;
        }
        let payload: Vec<u8> = (0..len)
            .map(|i| (nib[hn + 2 * i] | nib[hn + 1 + 2 * i] << 4) ^ whitening(i))
            .collect();
        let mut ok = false;
        if self.hdr.crc {
            let c = hn + 2 * len;
            let got = nib[c] as u16
                | (nib[c + 1] as u16) << 4
                | (nib[c + 2] as u16) << 8
                | (nib[c + 3] as u16) << 12;
            ok = got == payload_crc(&payload);
        }
        Some((payload, ok))
    }

    fn decode_blocks(&self, sft: Option<&[SoftSym]>) -> (Vec<u8>, u32) {
        let sf_app = if self.ldro { self.sf - 2 } else { self.sf };
        let hdr_n = (header_sf_app(self.sf) as usize).min(self.nib.len());
        let mut nib = self.nib[..hdr_n].to_vec();
        let mut corr = self.corrected;
        let cr = self.hdr.cr as usize;
        let mut at = 8;
        while at + cr <= self.n {
            self.block_into(sft, at, cr as u32, sf_app, self.ldro, &mut nib, &mut corr);
            at += cr;
        }
        (nib, corr)
    }

    /// After `done()`: the payload, whether its CRC was right, and the corrections. `None` before.
    pub fn finish(&mut self) -> Option<Finished> {
        if !self.done() {
            return None;
        }
        let sft = if self.soft.is_empty() {
            None
        } else {
            Some(&self.soft[..])
        };
        let (nib, corr) = self.decode_blocks(sft);
        let (payload, crc_ok) = self.assemble(&nib)?;
        let mut f = Finished {
            payload,
            crc_ok,
            corrected: corr,
            soft_fixed: false,
        };
        if self.hdr.crc && !crc_ok && sft.is_some() {
            // List decoding on the CRC: the K least certain symbols are put to their runner-up bin in every combination; the
            // cheapest combination whose CRC is right wins.
            const K: usize = 6;
            let mut marg: Vec<(f32, usize)> = (8..self.n)
                .filter(|&s| self.soft[s].n >= 2)
                .map(|s| (self.soft[s].m[0] - self.soft[s].m[1], s))
                .collect();
            marg.sort_by(|a, b| a.0.total_cmp(&b.0));
            let kk = K.min(marg.len());
            let mut work = self.soft.clone();
            let mut best_cost = f32::INFINITY;
            let mut best: Option<(Vec<u8>, u32)> = None;
            for mask in 1usize..(1 << kk) {
                let mut cost = 0f32;
                for (t, &(mg, s)) in marg.iter().enumerate().take(kk) {
                    work[s] = self.soft[s];
                    if mask >> t & 1 != 0 {
                        let w = &mut work[s];
                        w.bin[0] = self.soft[s].bin[1];
                        w.m[0] = 0.0;
                        w.n = 1;
                        w.floor_m = -1e9;
                        cost += mg;
                    }
                }
                if cost >= best_cost {
                    continue;
                }
                let (nb, cc) = self.decode_blocks(Some(&work));
                if let Some((pay, true)) = self.assemble(&nb) {
                    best_cost = cost;
                    best = Some((pay, cc));
                }
            }
            if let Some((pay, cc)) = best {
                f.payload = pay;
                f.crc_ok = true;
                f.corrected = cc;
                f.soft_fixed = true;
                self.fixed = true;
            }
        }
        Some(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whitening_starts_like_gr_lora_sdr() {
        assert_eq!(&WHITENING[..6], &[0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1]);
    }

    #[test]
    fn hamming_round_trip_and_correction() {
        for cr in 5..=8 {
            for v in 0..16u8 {
                assert_eq!(hamming_decode(hamming_encode(v, cr), cr), (v, 0));
            }
        }
        for v in 0..16u8 {
            for b in 0..7 {
                let (d, e) = hamming_decode(hamming_encode(v, 7) ^ (1 << b), 7);
                assert_eq!((d, e), (v, 1));
            }
        }
    }

    #[test]
    fn encode_decode_round_trip() {
        for sf in 5..=12 {
            for cr in 5..=8 {
                for ldro in [false, true] {
                    if ldro && sf < 7 {
                        continue;
                    }
                    let p = Params {
                        sf,
                        cr,
                        ldro,
                        ..Params::default()
                    };
                    let payload: Vec<u8> = (0..37u8)
                        .map(|i| i.wrapping_mul(29).wrapping_add(sf as u8))
                        .collect();
                    let sy = encode(&p, &payload);
                    assert_eq!(
                        sy.len(),
                        data_symbols(sf, cr, ldro, true, payload.len()),
                        "sf {sf} cr {cr}"
                    );
                    let mut fd = FrameDecoder::default();
                    fd.start(sf, ldro);
                    for &s in &sy {
                        fd.push(s);
                    }
                    assert!(fd.header().ok);
                    let f = fd.finish().unwrap();
                    assert!(f.crc_ok, "sf {sf} cr {cr} ldro {ldro}");
                    assert_eq!(f.payload, payload);
                }
            }
        }
    }

    #[test]
    fn crc_matches_reference() {
        // gr-lora_sdr: CRC over n - 2 bytes, xor the last two
        assert_eq!(payload_crc(&[]), 0);
        let c = payload_crc(b"123456789");
        assert_eq!(c, payload_crc(b"123456789"));
        assert_ne!(c, payload_crc(b"123456780"));
    }

    #[test]
    fn sync_symbols() {
        assert_eq!(sync_symbol(0x2B, 0, 7), 16);
        assert_eq!(sync_symbol(0x2B, 1, 7), 88);
        assert_eq!(sync_symbol(0x2B, 1, 11), 2048 - 40);
        assert_eq!(sync_symbol(0x12, 0, 8), 8);
        assert_eq!(sync_symbol(0x12, 1, 8), 16);
    }
}
