// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LR-FHSS framing, convolutional codes, hop sequence and the test-signal modulator. Port of core/src/lrfhss/lrfhss_proto.cpp.
//!
//! The frame layout, CRCs, whitening, convolutional tables, puncturing, interleavers, header layout and hop-sequence generator
//! follow Semtech's published transmit-side driver (lr_fhss_mac.c, sx126x_lr_fhss.c; The Clear BSD License, Copyright Semtech
//! Corporation 2021). OnAir's code re-implements them and adds the receive side.
//!
//! GMSK (BT 1) at 488.28125 bit/s; a header hop is 114 symbols (2 guard bits, 40 + 40 coded header bits around the sync word
//! 0x2C0F7995), payload hops 48 coded bits + 2 guard bits; header replicas 1 - 4; coding rate 1/3, 2/3, 1/2, 5/6; hop grid
//! 3.90625 or 25.390625 kHz. The pause between hops (6.8 ms) is OnAir's reading, not in that source.

use onair_core::Complex32;
use std::f64::consts::PI;

pub const SYM_RATE: f64 = 488.28125;
pub const HDR_SYMS: usize = 114;
pub const PAY_HOP_SYMS: usize = 50;
pub const GAP_SYMS: f64 = 6.8 / 2.048;
pub const SYNC_WORD: u32 = 0x2C0F_7995;

const T13: [u8; 128] = [
    0, 7, 3, 4, 7, 0, 4, 3, 6, 1, 5, 2, 1, 6, 2, 5, 1, 6, 2, 5, 6, 1, 5, 2, 7, 0, 4, 3, 0, 7, 3, 4,
    4, 3, 7, 0, 3, 4, 0, 7, 2, 5, 1, 6, 5, 2, 6, 1, 5, 2, 6, 1, 2, 5, 1, 6, 3, 4, 0, 7, 4, 3, 7, 0,
    7, 0, 4, 3, 0, 7, 3, 4, 1, 6, 2, 5, 6, 1, 5, 2, 6, 1, 5, 2, 1, 6, 2, 5, 0, 7, 3, 4, 7, 0, 4, 3,
    3, 4, 0, 7, 4, 3, 7, 0, 5, 2, 6, 1, 2, 5, 1, 6, 2, 5, 1, 6, 5, 2, 6, 1, 4, 3, 7, 0, 3, 4, 0, 7,
];
const T12: [u8; 32] = [
    0, 3, 1, 2, 2, 1, 3, 0, 2, 1, 3, 0, 0, 3, 1, 2, 3, 0, 2, 1, 1, 2, 0, 3, 1, 2, 0, 3, 3, 0, 2, 1,
];
const IL: [usize; 80] = [
    0, 18, 36, 54, 72, 4, 22, 40, 58, 76, 8, 26, 44, 62, 12, 30, 48, 66, 16, 34, 52, 70, 1, 19, 37,
    55, 73, 5, 23, 41, 59, 77, 9, 27, 45, 63, 13, 31, 49, 67, 17, 35, 53, 71, 2, 20, 38, 56, 74, 6,
    24, 42, 60, 78, 10, 28, 46, 64, 14, 32, 50, 68, 3, 21, 39, 57, 75, 7, 25, 43, 61, 79, 11, 29,
    47, 65, 15, 33, 51, 69,
];
const CHAN_COUNT: [u16; 10] = [80, 176, 280, 376, 688, 792, 1480, 1584, 3120, 3224];
const POLY1: [u16; 6] = [33, 45, 48, 51, 54, 57];
const POLY2: [u16; 4] = [65, 68, 71, 72];
const POLY3: [u16; 2] = [142, 149];
const CR_CODE: [u8; 4] = [3, 1, 2, 0];
const CR_FROM_CODE: [u8; 4] = [3, 1, 2, 0];
const BW_KHZ: [f64; 10] = [
    39.0625, 85.9375, 136.71875, 183.59375, 335.9375, 386.71875, 722.65625, 773.4375, 1523.4375,
    1574.21875,
];
const PUNCT: [u8; 15] = [1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 0];

fn crc8(p: &[u8]) -> u8 {
    let mut c: u8 = 0xFF;
    for &b in p {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 {
                (c << 1) ^ 0x2F
            } else {
                c << 1
            };
        }
    }
    c
}

fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x755B
            } else {
                c << 1
            };
        }
    }
    c
}

fn whiten(d: &mut [u8], inverse: bool) {
    let mut l: u8 = 0xFF;
    for x in d.iter_mut() {
        if inverse {
            let u = x.rotate_left(4);
            *x = u ^ l;
        } else {
            let u = *x ^ l;
            *x = u.rotate_left(4);
        }
        l = (l << 1) | (((l >> 7) ^ (l >> 5) ^ (l >> 4) ^ (l >> 3)) & 1);
    }
}

struct Trellis {
    ns: usize,
    n_out: usize,
    t: &'static [u8],
}

const TR13: Trellis = Trellis {
    ns: 64,
    n_out: 3,
    t: &T13,
};
const TR12: Trellis = Trellis {
    ns: 16,
    n_out: 2,
    t: &T12,
};

/// llr > 0 favours 0; start / end state or any (None). Returns the input bits and the final metric.
fn viterbi(
    llr: &[f32],
    steps: usize,
    tr: &Trellis,
    start: Option<usize>,
    end: Option<usize>,
) -> (Vec<u8>, f32) {
    const NEG: f32 = -1e30;
    let mut pm = vec![NEG; tr.ns];
    match start {
        Some(s) => pm[s] = 0.0,
        None => pm.fill(0.0),
    }
    let mut nm = vec![NEG; tr.ns];
    let mut surv = vec![0u8; steps * tr.ns];
    let mut inb = vec![0u8; steps * tr.ns];
    for i in 0..steps {
        nm.fill(NEG);
        for s in 0..tr.ns {
            if pm[s] <= NEG {
                continue;
            }
            for b in 0..2 {
                let o = tr.t[s * 2 + b];
                let ns = (s * 2 + b) % tr.ns;
                let mut v = pm[s];
                for j in 0..tr.n_out {
                    let m = llr.get(i * tr.n_out + j).copied().unwrap_or(0.0);
                    v += if (o >> (tr.n_out - 1 - j)) & 1 != 0 {
                        -m
                    } else {
                        m
                    };
                }
                if v > nm[ns] {
                    nm[ns] = v;
                    surv[i * tr.ns + ns] = s as u8;
                    inb[i * tr.ns + ns] = b as u8;
                }
            }
        }
        std::mem::swap(&mut pm, &mut nm);
    }
    let mut s = match end {
        Some(e) => e,
        None => (0..tr.ns)
            .max_by(|&a, &b| pm[a].total_cmp(&pm[b]))
            .unwrap_or(0),
    };
    let metric = pm[s];
    let mut bits = vec![0u8; steps];
    for i in (0..steps).rev() {
        bits[i] = inb[i * tr.ns + s];
        s = surv[i * tr.ns + s] as usize;
    }
    (bits, metric)
}

fn conv_encode(bits: &[u8], tr: &Trellis, state: &mut usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(bits.len() * tr.n_out);
    for &b in bits {
        let o = tr.t[*state * 2 + b as usize];
        for j in 0..tr.n_out {
            out.push((o >> (tr.n_out - 1 - j)) & 1);
        }
        *state = (*state * 2 + b as usize) % tr.ns;
    }
    out
}

fn punct_len(cr: u8) -> usize {
    match cr {
        1 => 6,
        2 => 3,
        3 => 15,
        _ => 0,
    }
}

/// Output bit k takes input bit perm[k].
fn interleave_perm(n: usize) -> Vec<usize> {
    let mut step = 0;
    while step * step < n {
        step += 1;
    }
    let step_v = step >> 1;
    step <<= 1;
    let mut p = Vec::with_capacity(n);
    let (mut pos, mut st, mut sti) = (0, 0, 0);
    for _ in 0..n {
        p.push(pos);
        pos += step;
        if pos >= n {
            st += step_v;
            if st >= step {
                sti += 1;
                st = sti;
            }
            pos = st;
        }
    }
    p
}

fn data_bits(len: usize) -> usize {
    (len + 2) * 8 + 6
}

fn kept_bits(len: usize, cr: u8) -> usize {
    let n = data_bits(len) * 3;
    let pl = punct_len(cr);
    if pl == 0 {
        n
    } else {
        (0..n).filter(|i| PUNCT[i % pl] != 0).count()
    }
}

pub fn grid_hz(grid: u8) -> f64 {
    if grid != 0 { 25390.625 } else { 3906.25 }
}

/// The nearest of the ten Semtech widths: bandwidth code 0..9.
pub fn ocw_to_bw(ocw_khz: f64) -> usize {
    (0..10)
        .min_by(|&a, &b| {
            (BW_KHZ[a] - ocw_khz)
                .abs()
                .total_cmp(&(BW_KHZ[b] - ocw_khz).abs())
        })
        .unwrap_or(2)
}

pub fn bw_to_ocw_khz(bw: usize) -> u32 {
    BW_KHZ[bw.min(9)].round() as u32
}

pub fn channel_count(bw: usize, grid: u8) -> usize {
    CHAN_COUNT[bw.min(9)] as usize / if grid != 0 { 52 } else { 8 }
}

pub fn hop_sequence_count(bw: usize, grid: u8) -> u32 {
    if grid != 0 || bw < 4 { 384 } else { 512 }
}

/// LFSR hop positions 0..n_grid-1: output 3 - idx is the header with countdown idx, output 4 + f payload fragment f.
pub fn hop_channels(bw: usize, grid: u8, seq_id: u32, n_hops: usize) -> Vec<i32> {
    let n_grid = channel_count(bw, grid) as u16;
    let (mut poly, mut seed, mut st): (u16, u16, u16) = (264, seq_id as u16, 6);
    match n_grid {
        10 | 22 | 28 | 30 | 35 | 47 => {
            poly = POLY1[(seq_id as usize >> 6) % 6];
            seed = (seq_id & 0x3F) as u16;
        }
        60 | 62 => {
            st = 56;
            poly = POLY1[(seq_id as usize >> 6) % 6];
            seed = (seq_id & 0x3F) as u16;
        }
        86 | 99 => {
            poly = POLY2[(seq_id as usize >> 7) & 3];
            seed = (seq_id & 0x7F) as u16;
        }
        185 | 198 => {
            poly = POLY3[(seq_id as usize >> 8) & 1];
            seed = (seq_id & 0xFF) as u16;
        }
        _ => {}
    }
    let mut r = Vec::with_capacity(n_hops);
    for _ in 0..n_hops {
        let mut hop;
        let mut guard = 0;
        loop {
            let lsb = st & 1;
            st >>= 1;
            if lsb != 0 {
                st ^= poly;
            }
            hop = seed;
            if hop != st {
                hop ^= st;
            }
            guard += 1;
            if hop <= n_grid || guard > 70_000 {
                break;
            }
        }
        r.push(hop as i32 - 1);
    }
    r
}

fn grid_index(n_grid: usize, n: i32) -> i32 {
    if n < (n_grid as i32 >> 1) {
        n
    } else {
        n - n_grid as i32
    }
}

/// The carrier of hop position `n` relative to the centre.
pub fn hop_offset_hz(grid: u8, n_grid: usize, n: i32, device_offset: i32) -> f64 {
    let grid_offset = (1 + (n_grid as i32 % 2)) * (if grid != 0 { 52 } else { 8 } / 2);
    -grid_index(n_grid, n) as f64 * grid_hz(grid) - (device_offset + grid_offset) as f64 * 488.28125
}

pub fn fragment_count(len: usize, cr: u8) -> usize {
    kept_bits(len, cr).div_ceil(48)
}

pub fn fragment_symbols(f: usize, len: usize, cr: u8) -> usize {
    48.min(kept_bits(len, cr).saturating_sub(f * 48)) + 2
}

pub fn payload_symbols(len: usize, cr: u8) -> usize {
    kept_bits(len, cr) + 2 * fragment_count(len, cr)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub len: usize,
    pub cr: u8,
    pub grid: u8,
    pub hop: bool,
    pub bw: usize,
    pub seq_id: u32,
    /// Headers still to come after this one.
    pub idx: u8,
}

/// 114 symbols: guard, 40 coded bits, sync word, 40 coded bits.
pub fn encode_header_bits(h: &Header) -> Vec<u8> {
    let mut r = [0u8; 5];
    r[0] = h.len as u8;
    r[1] = (CR_CODE[(h.cr & 3) as usize] << 3)
        + (((h.grid == 0) as u8) << 2)
        + if h.hop { 2 } else { 0 }
        + (h.bw >> 3) as u8;
    r[2] = (((h.bw & 7) << 5) as u8).wrapping_add((h.seq_id >> 4) as u8);
    r[3] = (((h.seq_id & 15) << 4) as u8) | ((h.idx & 3) << 2);
    r[4] = crc8(&r[..4]);
    let inb: Vec<u8> = (0..40).map(|i| (r[i >> 3] >> (7 - (i & 7))) & 1).collect();
    let mut st = 0;
    conv_encode(&inb, &TR12, &mut st);
    let c = conv_encode(&inb, &TR12, &mut st);
    let mut out = vec![0u8; 114];
    for j in 0..40 {
        out[2 + j] = c[IL[j]];
        out[74 + j] = c[IL[40 + j]];
    }
    for j in 0..32 {
        out[42 + j] = ((SYNC_WORD >> (31 - j)) & 1) as u8;
    }
    out
}

/// llr of the 114 header symbols (> 0 favours 0); None when the CRC-8 or the reserved bits are wrong.
pub fn decode_header(llr: &[f32; 114]) -> Option<Header> {
    let mut de = [0f32; 80];
    for j in 0..40 {
        de[IL[j]] = llr[2 + j];
        de[IL[40 + j]] = llr[74 + j];
    }
    let mut best = f32::NEG_INFINITY;
    let mut bits = Vec::new();
    for s in 0..16 {
        let (b, m) = viterbi(&de, 40, &TR12, Some(s), Some(s));
        if m > best {
            best = m;
            bits = b;
        }
    }
    let mut r = [0u8; 5];
    for (i, b) in bits.iter().enumerate() {
        r[i >> 3] = (r[i >> 3] << 1) | b;
    }
    if crc8(&r[..4]) != r[4] || r[1] >> 5 != 0 {
        return None;
    }
    let h = Header {
        len: r[0] as usize,
        cr: CR_FROM_CODE[((r[1] >> 3) & 3) as usize],
        grid: if r[1] & 4 != 0 { 0 } else { 1 },
        hop: (r[1] >> 1) & 1 != 0,
        bw: (((r[1] & 1) << 3) | (r[2] >> 5)) as usize,
        seq_id: (((r[2] & 31) as u32) << 4) | (r[3] >> 4) as u32,
        idx: (r[3] >> 2) & 3,
    };
    (h.bw < 10 && r[3] & 3 == 0).then_some(h)
}

/// The payload symbols: fragments of 2 guard bits and up to 48 coded bits.
pub fn encode_payload(phy: &[u8], cr: u8) -> Vec<u8> {
    let mut d = phy.to_vec();
    whiten(&mut d, false);
    let c = crc16(&d);
    d.extend_from_slice(&c.to_be_bytes());
    d.push(0);
    let bits: Vec<u8> = (0..data_bits(phy.len()))
        .map(|i| (d[i >> 3] >> (7 - (i & 7))) & 1)
        .collect();
    let mut st = 0;
    let coded = conv_encode(&bits, &TR13, &mut st);
    let pl = punct_len(cr);
    let kept: Vec<u8> = coded
        .iter()
        .enumerate()
        .filter(|(i, _)| pl == 0 || PUNCT[i % pl] != 0)
        .map(|(_, &b)| b)
        .collect();
    let perm = interleave_perm(kept.len());
    let mut out = Vec::with_capacity(kept.len() * 50 / 48 + 2);
    for k in 0..kept.len() {
        if k % 48 == 0 {
            out.extend_from_slice(&[0, 0]);
        }
        out.push(kept[perm[k]]);
    }
    out
}

/// llr: payload_symbols values in transmit order (> 0 favours 0). None when the CRC-16 is wrong.
pub fn decode_payload(llr: &[f32], len: usize, cr: u8) -> Option<Vec<u8>> {
    let nk = kept_bits(len, cr);
    let nf = fragment_count(len, cr);
    if llr.len() < nk + 2 * nf || len == 0 {
        return None;
    }
    let perm = interleave_perm(nk);
    let mut kept = vec![0f32; nk];
    for k in 0..nk {
        kept[perm[k]] = llr[k + 2 * (k / 48 + 1)];
    }
    let n_in = data_bits(len);
    let pl = punct_len(cr);
    let mut full = vec![0f32; n_in * 3];
    let mut q = 0;
    for (i, v) in full.iter_mut().enumerate() {
        if pl == 0 || PUNCT[i % pl] != 0 {
            *v = kept[q];
            q += 1;
        }
    }
    let (bits, _) = viterbi(&full, n_in, &TR13, Some(0), Some(0));
    let mut d = vec![0u8; len + 3];
    for (i, b) in bits.iter().enumerate() {
        d[i >> 3] |= b << (7 - (i & 7));
    }
    if crc16(&d[..len]) != u16::from_be_bytes([d[len], d[len + 1]]) {
        return None;
    }
    let mut phy = d[..len].to_vec();
    whiten(&mut phy, true);
    Some(phy)
}

/// Transmit settings of the test signal.
#[derive(Clone, Debug)]
pub struct Params {
    pub cr: u8,
    pub grid: u8,
    pub ocw_khz: f64,
    pub headers: usize,
    pub seq_id: u32,
    pub device_offset: i32,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            cr: 0,
            grid: 0,
            ocw_khz: 137.0,
            headers: 3,
            seq_id: 0,
            device_offset: 0,
        }
    }
}

pub fn packet_seconds(p: &Params, len: usize) -> f64 {
    let nf = fragment_count(len, p.cr);
    let h = p.headers.clamp(1, 4);
    ((h * HDR_SYMS + payload_symbols(len, p.cr)) as f64 + (h + nf) as f64 * GAP_SYMS) / SYM_RATE
}

/// One packet added into `buf` (rate `fs`) from sample `start`: GMSK BT 1, each hop on its carrier.
pub fn add_packet(
    buf: &mut [Complex32],
    fs: f64,
    start: f64,
    p: &Params,
    phy: &[u8],
    cfo_hz: f64,
    amp: f32,
    ppm: f64,
) {
    let bw = ocw_to_bw(p.ocw_khz);
    let nf = fragment_count(phy.len(), p.cr);
    let hh = p.headers.clamp(1, 4);
    let n_grid = channel_count(bw, p.grid);
    let seq = p.seq_id % hop_sequence_count(bw, p.grid);
    let pos4 = hop_channels(bw, p.grid, seq, 4 + nf);
    let pay = encode_payload(phy, p.cr);
    let sps = fs / (SYM_RATE * (1.0 + ppm * 1e-6));
    let sg = 2f64.ln().sqrt() / (2.0 * PI) * 32.0;
    let pad = 15i64;
    let mut pulse: Vec<f64> = (0..32 + 2 * pad)
        .map(|i| {
            (0..32)
                .map(|j| (-((i - pad - j) as f64).powi(2) / (2.0 * sg * sg)).exp())
                .sum()
        })
        .collect();
    let ps: f64 = pulse.iter().sum();
    pulse.iter_mut().for_each(|v| *v *= 32.0 / ps);
    let mut pos = start;
    let mut ph = 0.0;
    let mut pay_pos = 0;
    for hop in 0..hh + nf {
        let (bits, pos_idx) = if hop < hh {
            let h = Header {
                len: phy.len(),
                cr: p.cr,
                grid: p.grid,
                hop: true,
                bw,
                seq_id: seq,
                idx: (hh - 1 - hop) as u8,
            };
            (encode_header_bits(&h), 3 - h.idx as usize)
        } else {
            let ns = fragment_symbols(hop - hh, phy.len(), p.cr);
            let b = pay[pay_pos..(pay_pos + ns).min(pay.len())].to_vec();
            pay_pos += ns;
            (b, 4 + hop - hh)
        };
        let ns = bits.len();
        let pw = pulse.len();
        let mut f = vec![0f64; ns * 32 + pw + 64];
        for (k, &b) in bits.iter().enumerate() {
            let a = if b != 0 { 1.0 } else { -1.0 };
            for i in 0..pw {
                f[k * 32 + i] += a * pulse[i] * (SYM_RATE / 4.0);
            }
        }
        let mut fc = hop_offset_hz(p.grid, n_grid, pos4[pos_idx], p.device_offset) + cfo_hz;
        if hop < hh && (hh - hop).is_multiple_of(2) {
            fc += 244.140625;
        }
        let n0 = pos.round() as i64;
        let n1 = (pos + ns as f64 * sps).round() as i64;
        let ramp = (fs * 1e-4).max(8.0) as i64;
        for n in n0..n1 {
            if n < 0 || n >= buf.len() as i64 {
                continue;
            }
            let fi = ((n - n0) as f64 / sps * 32.0 + pad as f64).clamp(0.0, f.len() as f64 - 2.0);
            let i0 = fi as usize;
            let fd = f[i0] * (1.0 - (fi - i0 as f64)) + f[i0 + 1] * (fi - i0 as f64);
            ph += 2.0 * PI * (fc + fd) / fs;
            let mut e = 1.0;
            if n - n0 < ramp {
                e = 0.5 - 0.5 * (PI * (n - n0) as f64 / ramp as f64).cos();
            }
            if n1 - n < ramp {
                e = f64::min(e, 0.5 - 0.5 * (PI * (n1 - n) as f64 / ramp as f64).cos());
            }
            buf[n as usize] += Complex32::new(
                (ph.cos() * amp as f64 * e) as f32,
                (ph.sin() * amp as f64 * e) as f32,
            );
        }
        pos += (ns as f64 + GAP_SYMS) * sps;
    }
}
