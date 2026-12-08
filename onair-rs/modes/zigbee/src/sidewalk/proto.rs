// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sidewalk frame coding, Link Layer headers, hopping sequence and the GFSK modem. Port of core/src/sidewalk/sidewalk_proto.cpp
//! and sidewalk_modem.cpp.
//!
//! PHY: 0x55 preamble (8 bytes), sync word 0x904E, 16-bit PHR (bit 12 set, bit 11 whitening, 11-bit length), PSDU + FCS, PN9
//! whitening. The specification names only the FCS polynomial, so four CCITT conventions are tried (0: the 802.15.4 FCS); the
//! whitening seed is 0x1FF (802.15.4g) or the specification's "0xF". The bit packing of the first Link Layer bytes is not in the
//! specification text: byte 0 = frame type (3 top bits), protocol version (low 4 bits, 4 = Halo 2.0).

use std::f64::consts::PI;

type Cf = onair_core::Complex32;

pub const BIT_RATE: f64 = 50_000.0;
pub const DEVIATION_HZ: f64 = 25_000.0;
pub const CHAN_SPACING_HZ: f64 = 200_000.0;
pub const CHAN0_HZ: f64 = 902.2e6;
pub const GRID_CHANNELS: i32 = 129;
pub const SYNC: u16 = 0x904E;
pub const MAX_PSDU: usize = 251;
pub const PREAMBLE_BYTES: usize = 8;
pub const CRC_VARIANTS: u8 = 4;

pub const BEACON: i32 = 0;
pub const DATA: i32 = 1;
pub const NET_DATA: i32 = 2;
pub const ACK: i32 = 3;

pub fn channel_hz(ch: i32) -> f64 {
    CHAN0_HZ + ch as f64 * CHAN_SPACING_HZ
}

pub fn crc16(d: &[u8], v: u8) -> u16 {
    let mut c: u16 = match v {
        1 => 0xFFFF,
        3 => 0x1D0F,
        _ => 0,
    };
    for &b in d {
        if v == 0 {
            c ^= b as u16;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    (c >> 1) ^ 0x8408
                } else {
                    c >> 1
                };
            }
        } else {
            c ^= (b as u16) << 8;
            for _ in 0..8 {
                c = if c & 0x8000 != 0 {
                    (c << 1) ^ 0x1021
                } else {
                    c << 1
                };
            }
        }
    }
    c
}

/// PN9 x^9 + x^5 + 1 whitening (its own inverse).
pub fn whiten(b: &mut [u8], seed: u16) {
    let mut s = seed & 0x1FF;
    for x in b.iter_mut() {
        let mut w = 0u8;
        for i in 0..8 {
            w |= ((s & 1) as u8) << i;
            let fb = (s ^ (s >> 5)) & 1;
            s = (s >> 1) | (fb << 8);
        }
        *x ^= w;
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PhyFrame {
    pub psdu: Vec<u8>,
    pub whitened: bool,
    pub crc_variant: u8,
    pub seed: u16,
}

impl PhyFrame {
    pub fn new(psdu: Vec<u8>) -> Self {
        PhyFrame {
            psdu,
            whitened: true,
            crc_variant: 0,
            seed: 0x1FF,
        }
    }
}

/// Preamble, sync, PHR, (whitened) PSDU + FCS, bytes sent MSB first.
pub fn encode_phy(f: &PhyFrame) -> Vec<u8> {
    let mut body = f.psdu.clone();
    let c = crc16(&body, f.crc_variant);
    if f.crc_variant == 0 {
        body.extend_from_slice(&c.to_le_bytes());
    } else {
        body.extend_from_slice(&c.to_be_bytes());
    }
    let phr: u16 = 1 << 12 | (f.whitened as u16) << 11 | (body.len() as u16 & 0x7FF);
    if f.whitened {
        whiten(&mut body, f.seed);
    }
    let mut o = vec![0x55; PREAMBLE_BYTES];
    o.extend_from_slice(&SYNC.to_be_bytes());
    o.extend_from_slice(&phr.to_be_bytes());
    o.extend(body);
    o
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MacInfo {
    pub ok: bool,
    pub ftype: i32,
    pub prot_ver: u8,
    pub is_beacon: bool,
    pub gw_id: u64,
    pub pan_id: u64,
    pub cloud_conn: u8,
    pub load_ind: u8,
    pub sync_only: u8,
    pub hop_seed: u32,
    pub hop_seq: u16,
    pub auth_tag_len: usize,
    pub src_fmt: u8,
    pub dst_fmt: u8,
    pub ack_req: bool,
    pub src: u64,
    pub dst: u64,
    pub seq_num: u32,
    pub payload_len: usize,
}

fn get_be(d: &[u8], p: usize, n: usize) -> u64 {
    (0..n)
        .filter(|i| p + i < d.len())
        .fold(0u64, |v, i| v << 8 | d[p + i] as u64)
}

/// An address field: the 3 top bits of the first byte give its size (1 - 5 bytes); the value is the low 5 bits and the rest.
fn get_addr(d: &[u8], p: &mut usize) -> Option<u64> {
    let n = (*d.get(*p)? >> 5) as usize;
    if !(1..=5).contains(&n) || *p + n > d.len() {
        return None;
    }
    let v = (1..n).fold((d[*p] & 0x1F) as u64, |v, i| v << 8 | d[*p + i] as u64);
    *p += n;
    Some(v)
}

fn put_addr(o: &mut Vec<u8>, v: u64) {
    let mut n = 1;
    while n < 5 && v >> (5 + 8 * (n - 1)) != 0 {
        n += 1;
    }
    o.push(((n as u8) << 5) | ((v >> (8 * (n - 1))) & 0x1F) as u8);
    for i in (0..n - 1).rev() {
        o.push((v >> (8 * i)) as u8);
    }
}

pub fn parse_mac(d: &[u8]) -> MacInfo {
    let mut m = MacInfo {
        ftype: -1,
        ..MacInfo::default()
    };
    if d.len() < 3 {
        return m;
    }
    m.ftype = (d[0] >> 5) as i32;
    m.prot_ver = d[0] & 0xF;
    if m.prot_ver != 4 {
        return m;
    }
    if m.ftype == BEACON {
        // hdr_ver(1) src(5) dst(5) status(1) power(1) seed(4) seq(2) auth/data(1+)
        if d.len() < 21 {
            return m;
        }
        m.is_beacon = true;
        m.gw_id = get_be(d, 2, 5);
        m.pan_id = get_be(d, 7, 5);
        m.cloud_conn = (d[12] >> 5) & 3;
        m.load_ind = (d[12] >> 3) & 3;
        m.sync_only = (d[12] >> 2) & 1;
        m.hop_seed = get_be(d, 14, 4) as u32;
        m.hop_seq = get_be(d, 18, 2) as u16;
        m.auth_tag_len = 4 * (1 + ((d[20] >> 5) & 3) as usize);
        m.ok = true;
        return m;
    }
    if !(DATA..=ACK).contains(&m.ftype) {
        return m;
    }
    m.src_fmt = (d[1] >> 6) & 3;
    m.dst_fmt = (d[1] >> 4) & 3;
    m.ack_req = (d[1] >> 2) & 1 != 0;
    let mut p = 2;
    if m.src_fmt != 0 {
        match get_addr(d, &mut p) {
            Some(v) => m.src = v,
            None => return m,
        }
    }
    if m.dst_fmt != 0 {
        match get_addr(d, &mut p) {
            Some(v) => m.dst = v,
            None => return m,
        }
    }
    if p >= d.len() {
        return m;
    }
    let sn = 1 + (d[p] >> 6) as usize;
    if sn > 3 || p + sn > d.len() {
        return m;
    }
    m.seq_num = (1..sn).fold((d[p] & 0x3F) as u32, |v, i| v << 8 | d[p + i] as u32);
    p += sn;
    m.payload_len = d.len() - p;
    m.ok = true;
    m
}

pub fn build_beacon(gw: u64, pan: u64, seed: u32, seq: u16, cloud: u8, load: u8) -> Vec<u8> {
    let mut o = vec![((BEACON as u8) << 5) | 4, 0];
    o.extend_from_slice(&gw.to_be_bytes()[3..]);
    o.extend_from_slice(&pan.to_be_bytes()[3..]);
    o.push(cloud << 5 | load << 3);
    o.push(0x44);
    o.extend_from_slice(&seed.to_be_bytes());
    o.extend_from_slice(&seq.to_be_bytes());
    o.push(0);
    o.extend_from_slice(&[0xA5; 4]);
    o
}

pub fn build_message(
    ftype: i32,
    src: u64,
    dst: u64,
    seq: u32,
    nwk: &[u8],
    ack_req: bool,
) -> Vec<u8> {
    let mut o = vec![
        ((ftype as u8) << 5) | 4,
        1 << 6 | 1 << 4 | ((ftype != ACK) as u8) << 3 | (ack_req as u8) << 2,
    ];
    put_addr(&mut o, src);
    put_addr(&mut o, dst);
    let sn = if seq < 64 {
        1
    } else if seq < 16384 {
        2
    } else {
        3
    };
    o.push(((sn - 1) << 6) as u8 | ((seq >> (8 * (sn - 1))) & 0x3F) as u8);
    for i in (0..sn - 1).rev() {
        o.push((seq >> (8 * i)) as u8);
    }
    o.extend_from_slice(nwk);
    o
}

pub fn kind(m: &MacInfo) -> &'static str {
    if !m.ok {
        "frame"
    } else if m.is_beacon {
        "beacon"
    } else if m.ftype == ACK {
        "ack"
    } else if m.ftype == NET_DATA {
        "network data"
    } else {
        "data"
    }
}

pub fn describe(m: &MacInfo) -> String {
    if !m.ok {
        "unparsed".into()
    } else if m.is_beacon {
        format!(
            "beacon gateway {:010X} PAN {:010X} hop seq {}",
            m.gw_id, m.pan_id, m.hop_seq
        )
    } else {
        format!(
            "{} {}{:X} -> {}{:X} seq {}, {} bytes (encrypted)",
            kind(m),
            if m.src_fmt != 0 { "" } else { "cloud " },
            m.src,
            if m.dst_fmt != 0 { "" } else { "cloud " },
            m.dst,
            m.seq_num,
            m.payload_len
        )
    }
}

/// The channel hopping shuffler (spec 5.2.4): 16-bit LFSR x^16 + x^14 + x^13 + x^11 + 1.
pub fn shuffled_channels(seed: u32, seq_id: u32, n: usize) -> Vec<usize> {
    let mut v = (((seed >> 16) ^ (seed & 0xFFFF) ^ seq_id) & 0xFFFF) as u16;
    if v == 0 {
        v = 0xACE1;
    }
    let mut l: Vec<usize> = (0..n).collect();
    for i in 0..n {
        l.swap(v as usize % n, i);
        let msb = (v ^ (v >> 2) ^ (v >> 3) ^ (v >> 5)) & 1;
        v = (v >> 1) | (msb << 15);
    }
    l
}

pub fn beacon_channel(seed: u32, hs: u32, n: usize) -> usize {
    if n == 0 {
        return 0;
    }
    shuffled_channels(seed, hs / n as u32, n)[hs as usize % n]
}

/// GFSK (BT 1, +-25 kHz) of whole bytes at `fs` (a multiple of 50 kHz), `offset_hz` from the centre, then 4 bits of silence.
pub fn modulate(bytes: &[u8], fs: f64, offset_hz: f64) -> Vec<Cf> {
    let sps = (fs / BIT_RATE).round().max(1.0) as i64;
    let mut g: Vec<f64> = (-sps * 3 / 2..=sps * 3 / 2)
        .map(|i| {
            let t = i as f64 / sps as f64;
            (-2.0 * PI * PI * t * t / 2f64.ln()).exp()
        })
        .collect();
    let gs: f64 = g.iter().sum();
    g.iter_mut().for_each(|x| *x /= gs);
    let mut raw: Vec<f64> = Vec::new();
    for b in 0..bytes.len() * 8 {
        let v = if (bytes[b / 8] >> (7 - b % 8)) & 1 != 0 {
            1.0
        } else {
            -1.0
        };
        raw.extend(std::iter::repeat_n(v, sps as usize));
    }
    let last = raw.last().copied().unwrap_or(-1.0);
    raw.extend(std::iter::repeat_n(
        if last > 0.0 { 1.0 } else { -1.0 },
        4 * sps as usize,
    ));
    let h = g.len() as i64 / 2;
    let mut ph = 0.0;
    let mut iq = Vec::with_capacity(raw.len() + 4 * sps as usize);
    for i in 0..raw.len() as i64 {
        let mut f = 0.0;
        for (k, gk) in g.iter().enumerate() {
            let j = (i + k as i64 - h).clamp(0, raw.len() as i64 - 1);
            f += gk * raw[j as usize];
        }
        ph += 2.0 * PI * (offset_hz + f * DEVIATION_HZ) / fs;
        iq.push(Cf::new(ph.cos() as f32, ph.sin() as f32));
    }
    iq.extend(std::iter::repeat_n(Cf::new(0.0, 0.0), 4 * sps as usize));
    iq
}

/// A frame found in one channel stream.
#[derive(Clone, Debug)]
pub struct RxFrame {
    pub phy: PhyFrame,
    pub mac: MacInfo,
    /// The sample (in the stream given) where the sync word ends.
    pub sample: usize,
    pub cfo_hz: f32,
}

/// Frames in one channel stream at `fs` (a multiple of 50 kHz, at least 4 samples per bit): the discriminator, every symbol
/// phase, a local slicer level, preamble + sync search, PHR, de-whitening (two seeds), the FCS (four variants).
pub fn demodulate(iq: &[Cf], fs: f64) -> Vec<RxFrame> {
    let mut res: Vec<RxFrame> = Vec::new();
    let sps = (fs / BIT_RATE).round() as usize;
    if sps < 4 || iq.len() < sps * 200 {
        return res;
    }
    let mut acc = vec![0f64; iq.len() + 1];
    for i in 1..iq.len() {
        acc[i + 1] = acc[i] + (iq[i] * iq[i - 1].conj()).arg() as f64;
    }
    acc[1] = 0.0;
    const PAT: u32 = 0x55904E;
    for off in 0..sps {
        let nsym = (iq.len() - off) / sps;
        let s: Vec<f64> = (0..nsym)
            .map(|k| acc[off + (k + 1) * sps] - acc[off + k * sps])
            .collect();
        let mut ps = vec![0f64; nsym + 1];
        for k in 0..nsym {
            ps[k + 1] = ps[k] + s[k];
        }
        let mut reg = 0u32;
        for k in 0..nsym {
            let a = k.saturating_sub(16);
            let thr = if k > a {
                (ps[k] - ps[a]) / (k - a) as f64
            } else {
                0.0
            };
            reg = ((reg << 1) | (s[k] > thr) as u32) & 0xFF_FFFF;
            if reg != PAT || k < 40 || k + 17 >= nsym {
                continue;
            }
            let t2 = (ps[k - 24] - ps[k - 40]) / 16.0;
            let bit = |q: usize| (s[q] > t2) as u8;
            let mut p = k + 1;
            let phr = (0..16).fold(0u16, |v, i| v << 1 | bit(p + i) as u16);
            p += 16;
            let l = (phr & 0x7FF) as usize;
            if phr >> 13 != 0 || !(3..=MAX_PSDU + 2).contains(&l) || p + l * 8 > nsym {
                continue;
            }
            let raw: Vec<u8> = (0..l)
                .map(|i| (0..8).fold(0u8, |b, j| b << 1 | bit(p + i * 8 + j)))
                .collect();
            let wh = (phr >> 11) & 1 != 0;
            'seeds: for seed in [0x1FFu16, 0x00F] {
                let mut d = raw.clone();
                if wh {
                    whiten(&mut d, seed);
                } else if seed != 0x1FF {
                    continue;
                }
                for v in 0..CRC_VARIANTS {
                    let c = crc16(&d[..l - 2], v);
                    let f = if v == 0 {
                        u16::from_le_bytes([d[l - 2], d[l - 1]])
                    } else {
                        u16::from_be_bytes([d[l - 2], d[l - 1]])
                    };
                    if c != f {
                        continue;
                    }
                    let psdu = d[..l - 2].to_vec();
                    let sample = off + k * sps;
                    let dup = res
                        .iter()
                        .any(|u| u.sample.abs_diff(sample) < sps * 16 && u.phy.psdu == psdu);
                    if !dup {
                        res.push(RxFrame {
                            mac: parse_mac(&psdu),
                            phy: PhyFrame {
                                psdu,
                                whitened: wh,
                                crc_variant: v,
                                seed,
                            },
                            sample,
                            cfo_hz: (t2 / sps as f64 * fs / (2.0 * PI)) as f32,
                        });
                    }
                    break 'seeds;
                }
            }
        }
    }
    res.sort_by_key(|r| r.sample);
    res
}
