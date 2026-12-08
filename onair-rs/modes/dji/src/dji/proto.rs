// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DJI DroneID (the OcuSync 2 broadcast burst), the parts a receiver needs (port of `core/src/dji/dji_proto.cpp`). Written from
//! the public description in Schiller et al., "Drone Security and the Mysterious Case of DJI's DroneID", NDSS 2023 (the OFDM
//! parameters, the cyclic prefixes, the ZC roots 600 and 147, the LTE turbo code and Gold sequence, the packet structure of
//! the appendix), and the MIT-licensed notes and scripts of proto17/dji_droneid (the 7200-bit frame, K = 1408 with a CRC-24,
//! the scrambler seed, the carrier mapping). No code of the AGPL-licensed RUB-SysSec/DroneSecurity receiver was used.
//!
//! A burst: 9 OFDM symbols at 15.36 Msps (FFT 1024, 15 kHz spacing, 600 carriers around an empty DC bin), cyclic prefix 80
//! samples for the first and last symbol and 72 for the others (9880 samples, 643 us); symbols 4 and 6 (1-based) are
//! Zadoff-Chu sequences (roots 600 and 147), the other seven carry QPSK. Some drones leave out the first symbol. The six data
//! symbols after the first carry 6 x 600 x 2 = 7200 bits: Gold-scrambled (LTE sequence, seed 0x12345678), the rate-matched
//! output (rv 0) of the LTE turbo code (K = 1408, QPP interleaver) of 176 bytes: the DroneID packet (91 bytes), padding and a
//! CRC-24A.

use super::dsp::Fft;
use onair_core::Complex32;
use std::f32::consts::PI as PI32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const FFT: usize = 1024;
pub const CARRIERS: usize = 600;
pub const SYMS: usize = 9;
pub const FS: f64 = 15.36e6;
pub const SPACING_HZ: f64 = 15000.0;
pub const BURST_BITS: usize = 7200;
pub const TURBO_K: usize = 1408;
pub const FRAME_BYTES: usize = 176;
pub const INFO_BYTES: usize = 91;
pub const ZC_SYM: [usize; 2] = [3, 5];
pub const ZC_ROOT: [u32; 2] = [600, 147];
pub const DATA_SYM: [usize; 6] = [1, 2, 4, 6, 7, 8];
pub const BURST_SAMPLES: usize = 9 * FFT + 2 * 80 + 7 * 72;

pub fn cp_len(sym: usize) -> usize {
    if sym == 0 || sym == 8 { 80 } else { 72 }
}
/// Where the useful part of a symbol starts, counted from the start of the burst (the nine-symbol form).
pub fn body_start(sym: usize) -> usize {
    (0..sym).map(|i| cp_len(i) + FFT).sum::<usize>() + cp_len(sym)
}
/// The FFT bin of data carrier 0..599: 0..299 the 300 below DC (lowest first), 300..599 the 300 above.
pub fn carrier_bin(idx: usize) -> usize {
    if idx < 300 {
        FFT - 300 + idx
    } else {
        idx - 300 + 1
    }
}

pub fn qpsk(b0: u8, b1: u8) -> Complex32 {
    let s = std::f32::consts::FRAC_1_SQRT_2;
    Complex32::new(
        (1.0 - 2.0 * f32::from(b0)) * s,
        (1.0 - 2.0 * f32::from(b1)) * s,
    )
}

/// 600 values in carrier order, e^(-j pi root n (n + 1) / 601), n = 0..600 without n = 300.
pub fn zc_freq(root: u32) -> Vec<Complex32> {
    (0..=600u32)
        .filter(|&n| n != 300)
        .map(|n| {
            let ph = -PI * f64::from(root) * f64::from(n) * f64::from(n + 1) / 601.0;
            Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect()
}

/// LTE Gold sequence (36.211 7.2) with x2 seeded from 0x12345678: variant 0 the bits as LTE's c_init, variant 1 the 31-bit
/// reversal.
pub fn scrambler_bits(n: usize, variant: u32) -> Vec<u8> {
    let mut seed = 0x1234_5678u32;
    if variant == 1 {
        seed = (0..31).fold(0, |r, i| r | ((seed >> i) & 1) << (30 - i));
    }
    let nc = 1600;
    let mut x1 = vec![0u8; nc + n + 31];
    let mut x2 = vec![0u8; nc + n + 31];
    x1[0] = 1;
    for i in 0..31 {
        x2[i] = ((seed >> i) & 1) as u8;
    }
    for i in 0..nc + n {
        x1[i + 31] = x1[i + 3] ^ x1[i];
        x2[i + 31] = x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i];
    }
    (0..n).map(|i| x1[i + nc] ^ x2[i + nc]).collect()
}

/// LTE CRC-24A, init 0, no reflection (a block followed by its CRC gives 0).
pub fn crc24a(d: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &b in d {
        crc ^= u32::from(b) << 16;
        for _ in 0..8 {
            crc = if crc & 0x80_0000 != 0 {
                (crc << 1) ^ 0x86_4CFB
            } else {
                crc << 1
            };
            crc &= 0xFF_FFFF;
        }
    }
    crc
}

/// DJI DUML packet checksum: reflected 0x1021 (Kermit), init 0x3692.
pub fn crc16_duml(d: &[u8]) -> u16 {
    let mut c = 0x3692u16;
    for &b in d {
        c ^= u16::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}

// ---- LTE turbo code at K = 1408, rate matched (rv 0) to 7200 bits

const D: usize = TURBO_K + 4;
const R: usize = 45;
const KPI: usize = R * 32;
const ND: usize = KPI - D;
const P: [usize; 32] = [
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19,
    11, 27, 7, 23, 15, 31,
];

/// pi(i) = (43 i + 88 i^2) mod 1408.
pub static QPP: LazyLock<Vec<usize>> = LazyLock::new(|| {
    (0..TURBO_K)
        .map(|i| (43 * i + 88 * i * i) % TURBO_K)
        .collect()
});

/// (stream, index into the stream's 1412 bits) of every transmitted bit.
static RM_MAP: LazyLock<Vec<(usize, usize)>> = LazyLock::new(|| {
    let y = |pos: usize| pos.checked_sub(ND);
    let mut w: Vec<(usize, Option<usize>)> = vec![(0, None); 3 * KPI];
    for k in 0..KPI {
        let (col, row) = (k / R, k % R);
        let p01 = row * 32 + P[col];
        let p2 = (P[col] + 32 * row + 1) % KPI;
        w[k] = (0, y(p01));
        w[KPI + 2 * k] = (1, y(p01));
        w[KPI + 2 * k + 1] = (2, y(p2));
    }
    let k0 = R * 2;
    let mut e = Vec::with_capacity(BURST_BITS);
    let mut j = 0;
    while e.len() < BURST_BITS {
        if let (s, Some(i)) = w[(k0 + j) % (3 * KPI)] {
            e.push((s, i));
        }
        j += 1;
    }
    e
});

/// The 8-state trellis of the LTE constituent code: feedback 1 + D^2 + D^3, parity 1 + D + D^3.
/// (next state, parity) per state and input.
type Trellis = ([[usize; 2]; 8], [[u8; 2]; 8]);
static TRELLIS: LazyLock<Trellis> = LazyLock::new(|| {
    let mut next = [[0; 2]; 8];
    let mut par = [[0; 2]; 8];
    for s in 0..8 {
        for u in 0..2 {
            let (s0, s1, s2) = (s & 1, (s >> 1) & 1, (s >> 2) & 1);
            let a = u ^ s1 ^ s2;
            par[s][u] = (a ^ s0 ^ s2) as u8;
            next[s][u] = a | (s0 << 1) | (s1 << 2);
        }
    }
    (next, par)
});

fn rsc_encode(c: &[u8]) -> (Vec<u8>, [u8; 3], [u8; 3]) {
    let (mut s0, mut s1, mut s2) = (0u8, 0u8, 0u8);
    let mut z = Vec::with_capacity(c.len());
    for &ck in c {
        let a = ck ^ s1 ^ s2;
        z.push(a ^ s0 ^ s2);
        s2 = s1;
        s1 = s0;
        s0 = a;
    }
    let (mut xt, mut zt) = ([0u8; 3], [0u8; 3]);
    for t in 0..3 {
        xt[t] = s1 ^ s2;
        zt[t] = s0 ^ s2;
        s2 = s1;
        s1 = s0;
        s0 = 0;
    }
    (z, xt, zt)
}

/// 176 bytes to the 7200 coded bits, one per byte.
pub fn turbo_encode(bytes: &[u8]) -> Vec<u8> {
    let c: Vec<u8> = (0..TURBO_K)
        .map(|i| (bytes.get(i / 8).copied().unwrap_or(0) >> (7 - i % 8)) & 1)
        .collect();
    let ci: Vec<u8> = (0..TURBO_K).map(|i| c[QPP[i]]).collect();
    let (z1, x1, t1) = rsc_encode(&c);
    let (z2, x2, t2) = rsc_encode(&ci);
    let mut d = [vec![0u8; D], vec![0u8; D], vec![0u8; D]];
    d[0][..TURBO_K].copy_from_slice(&c);
    d[1][..TURBO_K].copy_from_slice(&z1);
    d[2][..TURBO_K].copy_from_slice(&z2);
    let k = TURBO_K;
    d[0][k..].copy_from_slice(&[x1[0], t1[1], x2[0], t2[1]]);
    d[1][k..].copy_from_slice(&[t1[0], x1[2], t2[0], x2[2]]);
    d[2][k..].copy_from_slice(&[x1[1], t1[2], x2[1], t2[2]]);
    RM_MAP.iter().map(|&(s, i)| d[s][i]).collect()
}

/// max-log-MAP over n steps from state 0 to state 0; ls: systematic + a priori, lp: parity; out: a posteriori LLR (positive: 0).
fn bcjr(ls: &[f32], lp: &[f32], out: &mut [f32], alpha: &mut Vec<[f32; 8]>) {
    let (next, par) = &*TRELLIS;
    let n = ls.len();
    const NEG: f32 = -1e9;
    alpha.clear();
    alpha.resize(n + 1, [NEG; 8]);
    alpha[0][0] = 0.0;
    let g = |k: usize, s: usize, u: usize| {
        0.5 * ((if u == 1 { -1.0 } else { 1.0 }) * ls[k]
            + (if par[s][u] == 1 { -1.0 } else { 1.0 }) * lp[k])
    };
    for k in 0..n {
        let a = alpha[k];
        let mut b = [NEG; 8];
        for s in 0..8 {
            if a[s] <= NEG / 2.0 {
                continue;
            }
            for u in 0..2 {
                let ns = next[s][u];
                b[ns] = b[ns].max(a[s] + g(k, s, u));
            }
        }
        alpha[k + 1] = b;
    }
    let mut beta = [NEG; 8];
    beta[0] = 0.0;
    for k in (0..n).rev() {
        let a = alpha[k];
        let (mut m0, mut m1) = (NEG, NEG);
        let mut nb = [NEG; 8];
        for s in 0..8 {
            for u in 0..2 {
                let gg = g(k, s, u);
                let ns = next[s][u];
                let v = a[s] + gg + beta[ns];
                if u == 1 {
                    m1 = m1.max(v);
                } else {
                    m0 = m0.max(v);
                }
                nb[s] = nb[s].max(gg + beta[ns]);
            }
        }
        out[k] = m0 - m1;
        beta = nb;
    }
}

/// 7200 soft bits (positive: the bit is 0) to the 176 bytes; Some when the CRC-24 of the result holds.
pub fn turbo_decode(llr: &[f32], iterations: usize) -> Option<Vec<u8>> {
    if llr.len() < BURST_BITS || llr.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut d = [vec![0f32; D], vec![0f32; D], vec![0f32; D]];
    for (j, &(s, i)) in RM_MAP.iter().enumerate() {
        d[s][i] += llr[j];
    }
    let (k, n) = (TURBO_K, TURBO_K + 3);
    let pi = &*QPP;
    let mut sys1 = vec![0f32; n];
    let mut par1 = vec![0f32; n];
    let mut sys2 = vec![0f32; n];
    let mut par2 = vec![0f32; n];
    sys1[..k].copy_from_slice(&d[0][..k]);
    par1[..k].copy_from_slice(&d[1][..k]);
    par2[..k].copy_from_slice(&d[2][..k]);
    for i in 0..k {
        sys2[i] = sys1[pi[i]];
    }
    sys1[k..].copy_from_slice(&[d[0][k], d[2][k], d[1][k + 1]]);
    par1[k..].copy_from_slice(&[d[1][k], d[0][k + 1], d[2][k + 1]]);
    sys2[k..].copy_from_slice(&[d[0][k + 2], d[2][k + 2], d[1][k + 3]]);
    par2[k..].copy_from_slice(&[d[1][k + 2], d[0][k + 3], d[2][k + 3]]);
    let mut la1 = vec![0f32; n];
    let mut la2 = vec![0f32; n];
    let mut ls = vec![0f32; n];
    let mut o1 = vec![0f32; n];
    let mut o2 = vec![0f32; n];
    let mut alpha = Vec::new();
    let mut bits = vec![0u8; k];
    for _ in 0..iterations {
        for i in 0..n {
            ls[i] = sys1[i] + la1[i];
        }
        bcjr(&ls, &par1, &mut o1, &mut alpha);
        let ext1: Vec<f32> = (0..n).map(|i| 0.75 * (o1[i] - ls[i])).collect();
        for i in 0..k {
            la2[i] = ext1[pi[i]];
        }
        for v in &mut la2[k..] {
            *v = 0.0;
        }
        for i in 0..n {
            ls[i] = sys2[i] + la2[i];
        }
        bcjr(&ls, &par2, &mut o2, &mut alpha);
        la1.fill(0.0);
        for i in 0..k {
            la1[pi[i]] = 0.75 * (o2[i] - ls[i]);
            bits[pi[i]] = u8::from(o2[i] < 0.0);
        }
        let mut out = vec![0u8; FRAME_BYTES];
        for i in 0..k {
            out[i / 8] |= bits[i] << (7 - i % 8);
        }
        if crc24a(&out) == 0 {
            return Some(out);
        }
    }
    None
}

// ---- the DroneID packet

/// radians x 1e7 -> degrees.
const RAD: f64 = 57.295_779_513_082_32;

#[derive(Clone, Debug, PartialEq)]
pub struct DroneId {
    pub pkt_len: u8,
    pub zero_byte: u8,
    pub version: u8,
    pub seq: u16,
    pub state: u16,
    pub serial: String,
    pub lon_raw: i32,
    pub lat_raw: i32,
    /// 0.01 m (from the published examples; not stated in the paper).
    pub alt_raw: i16,
    pub height_raw: i16,
    pub v_north: i16,
    pub v_east: i16,
    pub v_up: i16,
    pub yaw: i16,
    pub gps_ms: u64,
    pub app_lat_raw: i32,
    pub app_lon_raw: i32,
    pub home_lon_raw: i32,
    pub home_lat_raw: i32,
    pub device_type: u8,
    pub uuid_len: u8,
    pub uuid: String,
    pub crc16_ok: bool,
}

impl Default for DroneId {
    fn default() -> Self {
        DroneId {
            pkt_len: 88,
            zero_byte: 0,
            version: 2,
            seq: 0,
            state: 0,
            serial: String::new(),
            lon_raw: 0,
            lat_raw: 0,
            alt_raw: 0,
            height_raw: 0,
            v_north: 0,
            v_east: 0,
            v_up: 0,
            yaw: 0,
            gps_ms: 0,
            app_lat_raw: 0,
            app_lon_raw: 0,
            home_lon_raw: 0,
            home_lat_raw: 0,
            device_type: 0,
            uuid_len: 0,
            uuid: String::new(),
            crc16_ok: false,
        }
    }
}

pub fn raw_to_deg(v: i32) -> f64 {
    f64::from(v) / 1e7 * RAD
}
pub fn deg_to_raw(d: f64) -> i32 {
    (d / RAD * 1e7) as i32
}

impl DroneId {
    pub fn lat(&self) -> f64 {
        raw_to_deg(self.lat_raw)
    }
    pub fn lon(&self) -> f64 {
        raw_to_deg(self.lon_raw)
    }
    pub fn app_lat(&self) -> f64 {
        raw_to_deg(self.app_lat_raw)
    }
    pub fn app_lon(&self) -> f64 {
        raw_to_deg(self.app_lon_raw)
    }
    pub fn home_lat(&self) -> f64 {
        raw_to_deg(self.home_lat_raw)
    }
    pub fn home_lon(&self) -> f64 {
        raw_to_deg(self.home_lon_raw)
    }
    pub fn altitude_m(&self) -> f64 {
        f64::from(self.alt_raw) * 0.01
    }
    pub fn height_m(&self) -> f64 {
        f64::from(self.height_raw) * 0.01
    }
}

/// A position worth showing: not (0, 0) and in range.
pub fn sane(lat: f64, lon: f64) -> bool {
    lat.abs() > 1e-4 && lat.abs() <= 90.0 && lon.abs() > 1e-4 && lon.abs() <= 180.0
}

/// The 176-byte frame: the packet, zero padding, CRC-24A.
pub fn pack_drone_id(d: &DroneId) -> Vec<u8> {
    let mut f = vec![0u8; FRAME_BYTES];
    f[0] = d.pkt_len;
    f[1] = d.zero_byte;
    f[2] = d.version;
    f[3..5].copy_from_slice(&d.seq.to_le_bytes());
    f[5..7].copy_from_slice(&d.state.to_le_bytes());
    for (i, b) in d.serial.bytes().take(16).enumerate() {
        f[7 + i] = b;
    }
    let mut p32 = |o: usize, v: i32| f[o..o + 4].copy_from_slice(&v.to_le_bytes());
    p32(0x17, d.lon_raw);
    p32(0x1b, d.lat_raw);
    p32(0x33, d.app_lat_raw);
    p32(0x37, d.app_lon_raw);
    p32(0x3b, d.home_lon_raw);
    p32(0x3f, d.home_lat_raw);
    for (o, v) in [
        (0x1f, d.alt_raw),
        (0x21, d.height_raw),
        (0x23, d.v_north),
        (0x25, d.v_east),
        (0x27, d.v_up),
        (0x29, d.yaw),
    ] {
        f[o..o + 2].copy_from_slice(&v.to_le_bytes());
    }
    f[0x2b..0x33].copy_from_slice(&d.gps_ms.to_le_bytes());
    f[0x43] = d.device_type;
    f[0x44] = d.uuid_len;
    for (i, b) in d.uuid.bytes().take(20).enumerate() {
        f[0x45 + i] = b;
    }
    let c16 = crc16_duml(&f[..0x59]);
    f[0x59..0x5b].copy_from_slice(&c16.to_le_bytes());
    let c = crc24a(&f[..FRAME_BYTES - 3]);
    f[FRAME_BYTES - 3] = (c >> 16) as u8;
    f[FRAME_BYTES - 2] = (c >> 8) as u8;
    f[FRAME_BYTES - 1] = c as u8;
    f
}

/// None when the frame is shorter or the packet length is impossible.
pub fn parse_drone_id(f: &[u8]) -> Option<DroneId> {
    if f.len() < INFO_BYTES {
        return None;
    }
    let u16_ = |o: usize| u16::from_le_bytes([f[o], f[o + 1]]);
    let s16 = |o: usize| u16_(o) as i16;
    let s32 = |o: usize| i32::from_le_bytes([f[o], f[o + 1], f[o + 2], f[o + 3]]);
    let text = |p: &[u8]| -> String {
        p.iter()
            .take_while(|&&c| c != 0)
            .map(|&c| {
                if (32..127).contains(&c) {
                    c as char
                } else {
                    '?'
                }
            })
            .collect()
    };
    if !(60..=120).contains(&f[0]) {
        return None;
    }
    Some(DroneId {
        pkt_len: f[0],
        zero_byte: f[1],
        version: f[2],
        seq: u16_(3),
        state: u16_(5),
        serial: text(&f[7..23]),
        lon_raw: s32(0x17),
        lat_raw: s32(0x1b),
        alt_raw: s16(0x1f),
        height_raw: s16(0x21),
        v_north: s16(0x23),
        v_east: s16(0x25),
        v_up: s16(0x27),
        yaw: s16(0x29),
        gps_ms: u64::from_le_bytes(f[0x2b..0x33].try_into().unwrap_or([0; 8])),
        app_lat_raw: s32(0x33),
        app_lon_raw: s32(0x37),
        home_lon_raw: s32(0x3b),
        home_lat_raw: s32(0x3f),
        device_type: f[0x43],
        uuid_len: f[0x44],
        uuid: text(&f[0x45..0x59]),
        crc16_ok: u16_(0x59) == crc16_duml(&f[..0x59]),
    })
}

// ---- the burst on the air

/// The 9 (or 8: no first symbol) symbols of a burst at 15.36 Msps with cyclic prefixes, from 7200 scrambled coded bits.
pub fn build_burst(bits: &[u8], with_first: bool) -> Vec<Complex32> {
    let mut fft = Fft::new(FFT);
    let sc = 1.0 / (CARRIERS as f32).sqrt();
    let z1 = zc_freq(ZC_ROOT[0]);
    let z2 = zc_freq(ZC_ROOT[1]);
    let mut out = Vec::with_capacity(BURST_SAMPLES);
    let mut bi = 0;
    let mut lf: u32 = 0xACE1; // the first symbol: a fixed pattern (its content is not published)
    for s in 0..SYMS {
        if s == 0 && !with_first {
            continue;
        }
        let mut f = vec![Complex32::default(); FFT];
        for k in 0..CARRIERS {
            let v = if s == ZC_SYM[0] {
                z1[k]
            } else if s == ZC_SYM[1] {
                z2[k]
            } else if s == 0 {
                lf = lf.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                qpsk(((lf >> 20) & 1) as u8, ((lf >> 21) & 1) as u8)
            } else {
                let b0 = bits.get(bi).copied().unwrap_or(0);
                let b1 = bits.get(bi + 1).copied().unwrap_or(0);
                bi += 2;
                qpsk(b0, b1)
            };
            f[carrier_bin(k)] = v;
        }
        fft.inverse(&mut f);
        f.iter_mut().for_each(|v| *v *= sc);
        let cp = cp_len(s);
        out.extend_from_slice(&f[FFT - cp..]);
        out.extend_from_slice(&f);
    }
    out
}

/// What receiving one burst gave.
#[derive(Clone, Debug, Default)]
pub struct BurstResult {
    /// Both Zadoff-Chu symbols found.
    pub zc: bool,
    pub zc1: f32,
    pub zc2: f32,
    pub timing: i64,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub id: Option<DroneId>,
}

/// How well carriers (in carrier order) carry a Zadoff-Chu sequence whatever the timing error: the phase steps of
/// Y x conj(Z) between neighbouring carriers add up when they match. About 0.04 for noise, 1 for a clean symbol.
fn zc_coherence(y: &[Complex32], z: &[Complex32]) -> f32 {
    let mut acc = Complex32::default();
    let mut den = 0.0f64;
    let mut prev = y[0] * z[0].conj();
    for k in 1..CARRIERS {
        let h = y[k] * z[k].conj();
        if k != 300 {
            acc += h * prev.conj();
            den += f64::from(h.norm()) * f64::from(prev.norm());
        }
        prev = h;
    }
    (f64::from(acc.norm()) / (den + 1e-12)) as f32
}

fn carriers_of(spec: &[Complex32]) -> Vec<Complex32> {
    (0..CARRIERS).map(|k| spec[carrier_bin(k)]).collect()
}

fn derot(x: &[Complex32], f: f64, y: &mut [Complex32]) {
    let step = -2.0 * PI * f / FS;
    for (n, (o, &v)) in y.iter_mut().zip(x).enumerate() {
        let ph = (step * n as f64) % (2.0 * PI);
        *o = v * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// Receives one burst: `x` at 15.36 Msps, centred on DC (frequency offset up to about +-100 kHz), with a margin of a few
/// hundred samples on both sides.
pub fn receive_burst(x: &[Complex32]) -> BurstResult {
    let mut r = BurstResult {
        timing: -1,
        ..BurstResult::default()
    };
    let n = x.len();
    let w = 72;
    let mut off = [0usize; 8];
    for j in 1..8 {
        off[j] = off[j - 1] + cp_len(j) + FFT;
    }
    let span = off[7] + w + FFT;
    if n < span + 8 || x.iter().any(|v| !v.re.is_finite() || !v.im.is_finite()) {
        return r;
    }
    // 1. the cyclic prefixes: the product of a sample and the one 1024 later, summed over the eight symbols, peaks at the start
    let mut pc = vec![Complex32::default(); n - FFT + 1];
    let mut pe = vec![0f32; n - FFT + 1];
    {
        let (mut a, mut e) = (num_complex::Complex64::default(), 0f64);
        for i in 0..n - FFT {
            let v = x[i] * x[i + FFT].conj();
            a += num_complex::Complex64::new(f64::from(v.re), f64::from(v.im));
            e += 0.5 * f64::from(x[i].norm_sqr() + x[i + FFT].norm_sqr());
            pc[i + 1] = Complex32::new(a.re as f32, a.im as f32);
            pe[i + 1] = e as f32;
        }
    }
    let cp_sum = |t: usize| -> (Complex32, f32) {
        let mut s = Complex32::default();
        let mut e = 0.0;
        for &o in &off {
            s += pc[t + o + w] - pc[t + o];
            e += pe[t + o + w] - pe[t + o];
        }
        (s, e)
    };
    let mut best = None;
    let mut best_m = 0.0f32;
    for t in 0..=n - span {
        let (s, e) = cp_sum(t);
        let m = s.norm() / (e + 1e-12);
        if m > best_m {
            best_m = m;
            best = Some(t);
        }
    }
    let Some(best) = best else {
        return r;
    };
    // eight cyclic prefixes in a row look the same when shifted by a symbol: the Zadoff-Chu symbol decides among the neighbours
    const EARLY: usize = 36;
    let mut fft = Fft::new(FFT);
    let mut y = vec![Complex32::default(); n];
    let symbol_at = |y: &[Complex32], t0: i64, i: usize, fft: &mut Fft| -> Option<Vec<Complex32>> {
        let st = t0 + body_start(i) as i64 - EARLY as i64;
        if st < 0 || st as usize + FFT > n {
            return None;
        }
        let mut v = y[st as usize..st as usize + FFT].to_vec();
        fft.forward(&mut v);
        Some(v)
    };
    let z1 = zc_freq(ZC_ROOT[0]);
    let z2 = zc_freq(ZC_ROOT[1]);
    let (mut t0, mut f1, mut best_c) = (0i64, 0.0f64, -1.0f32);
    for dt in [0i64, -8, 8, 1096, -1096, 1104, -1104, 2192, -2192] {
        let tau = best as i64 + dt;
        if tau < 0 || tau as usize + span > n {
            continue;
        }
        let (s, _) = cp_sum(tau as usize);
        let fc = -f64::from(s.arg()) / (2.0 * PI * FFT as f64) * FS;
        derot(x, fc, &mut y);
        let tt = tau - (80 + FFT) as i64;
        let Some(y1) = symbol_at(&y, tt, ZC_SYM[0], &mut fft) else {
            continue;
        };
        let c = zc_coherence(&carriers_of(&y1), &z1);
        if c > best_c {
            best_c = c;
            t0 = tt;
            f1 = fc;
        }
    }
    r.timing = t0;
    if best_c < 0.0 {
        return r;
    }
    // The whole carriers of offset: a Zadoff-Chu sequence shifted by s carriers is the same sequence delayed by
    // 1024 root s / 601 samples, which a timing error cannot tell from it, but the two symbols (roots 600 and 147) move by
    // different amounts: the difference of their delays gives s.
    derot(x, f1, &mut y);
    let (Some(a), Some(b)) = (
        symbol_at(&y, t0, ZC_SYM[0], &mut fft),
        symbol_at(&y, t0, ZC_SYM[1], &mut fft),
    ) else {
        return r;
    };
    let delay = |yv: &[Complex32], z: &[Complex32]| -> f64 {
        let mut acc = Complex32::default();
        let mut prev = yv[carrier_bin(0)] * z[0].conj();
        for k in 1..CARRIERS {
            let h = yv[carrier_bin(k)] * z[k].conj();
            if k != 300 {
                acc += h * prev.conj();
            }
            prev = h;
        }
        -f64::from(acc.arg()) * FFT as f64 / (2.0 * PI)
    };
    let wrap = |v: f64| {
        let mut v = v % 1024.0;
        if v > 512.0 {
            v -= 1024.0;
        }
        if v < -512.0 {
            v += 1024.0;
        }
        v
    };
    let (m1, m2) = (delay(&a, &z1), delay(&b, &z2));
    let (mut best_sh, mut best_d) = (0i32, 1e9);
    for sh in -12..=12i32 {
        let p1 = -1024.0 * f64::from(ZC_ROOT[0]) * f64::from(sh) / 601.0;
        let p2 = -1024.0 * f64::from(ZC_ROOT[1]) * f64::from(sh) / 601.0;
        let (e1, e2) = (wrap(m1 - p1), wrap(m2 - p2));
        let cost = wrap(e1 - e2).abs() + 0.05 * (e1 - EARLY as f64).abs();
        if cost < best_d {
            best_d = cost;
            best_sh = sh;
        }
    }
    r.cfo_hz = f1 + f64::from(best_sh) * SPACING_HZ;
    derot(x, r.cfo_hz, &mut y);
    let mut v: Vec<Vec<Complex32>> = vec![Vec::new(); SYMS];
    for s in 1..SYMS {
        let Some(f) = symbol_at(&y, t0, s, &mut fft) else {
            return r;
        };
        v[s] = carriers_of(&f);
    }
    r.zc1 = zc_coherence(&v[ZC_SYM[0]], &z1);
    r.zc2 = zc_coherence(&v[ZC_SYM[1]], &z2);
    r.zc = r.zc1 > 0.3 && r.zc2 > 0.3;
    if !r.zc {
        return r;
    }
    // 3. channel from the two Zadoff-Chu symbols; the common phase step between them carries any offset left
    let h1: Vec<Complex32> = (0..CARRIERS)
        .map(|k| v[ZC_SYM[0]][k] * z1[k].conj())
        .collect();
    let h2: Vec<Complex32> = (0..CARRIERS)
        .map(|k| v[ZC_SYM[1]][k] * z2[k].conj())
        .collect();
    let cross: Complex32 = (0..CARRIERS).map(|k| h2[k] * h1[k].conj()).sum();
    let phi = cross.arg();
    let rot = Complex32::from_polar(1.0, -phi);
    let hb: Vec<Complex32> = (0..CARRIERS).map(|k| (h1[k] + h2[k] * rot) * 0.5).collect();
    let sig = hb.iter().map(|h| f64::from(h.norm_sqr())).sum::<f64>() / CARRIERS as f64;
    let noi: f64 = (0..CARRIERS)
        .map(|k| f64::from((h1[k] - h2[k] * rot).norm_sqr()))
        .sum();
    let sigma2 = (noi / (2.0 * CARRIERS as f64)).max(sig * 1e-4).max(1e-30);
    r.snr_db = (10.0 * (sig / sigma2).log10()) as f32;
    // 4. soft bits of the six data symbols
    let gain = (2.0 * 2f64.sqrt() / sigma2) as f32;
    let mut eq = Vec::with_capacity(BURST_BITS / 2);
    for &s in &DATA_SYM {
        let g = Complex32::from_polar(1.0, phi * (s as f32 - ZC_SYM[0] as f32) / 2.0);
        for k in 0..CARRIERS {
            eq.push(v[s][k] * (hb[k] * g).conj() * gain);
        }
    }
    // 5. descramble and decode; the orientation of the constellation and the seed convention are tried until the CRC holds
    let mut llr = vec![0f32; BURST_BITS];
    for var in 0..2 {
        let scr = scrambler_bits(BURST_BITS, var);
        for rot4 in 0..4 {
            let q = Complex32::from_polar(1.0, -PI32 / 2.0 * rot4 as f32);
            for i in 0..BURST_BITS / 2 {
                let e = eq[i] * q;
                llr[2 * i] = if scr[2 * i] == 1 { -e.re } else { e.re };
                llr[2 * i + 1] = if scr[2 * i + 1] == 1 { -e.im } else { e.im };
            }
            if let Some(frame) = turbo_decode(&llr, 8) {
                r.id = parse_drone_id(&frame);
                return r;
            }
        }
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    fn sample_id() -> DroneId {
        DroneId {
            seq: 1000,
            state: 8179,
            serial: "OnAirTestDrone01".into(),
            lat_raw: deg_to_raw(51.4468),
            lon_raw: deg_to_raw(7.2679),
            alt_raw: 4054,
            height_raw: 305,
            v_north: 29,
            v_east: 84,
            yaw: 127,
            gps_ms: 1_650_894_651_295,
            app_lat_raw: deg_to_raw(43.2682071),
            app_lon_raw: deg_to_raw(6.6401597),
            home_lat_raw: deg_to_raw(51.4468438),
            home_lon_raw: deg_to_raw(7.2679321),
            device_type: 60,
            ..DroneId::default()
        }
    }

    #[test]
    fn crcs_and_packet() {
        assert_eq!(crc24a(b"123456789"), 0xCDE703);
        let f = pack_drone_id(&sample_id());
        assert_eq!(crc24a(&f), 0);
        let d = parse_drone_id(&f).unwrap();
        assert!(d.crc16_ok);
        assert_eq!(
            DroneId {
                crc16_ok: false,
                ..d.clone()
            },
            sample_id()
        );
        assert!((d.lat() - 51.4468).abs() < 1e-5);
    }

    #[test]
    fn turbo_round_trip_with_noise() {
        let f = pack_drone_id(&sample_id());
        let bits = turbo_encode(&f);
        assert_eq!(bits.len(), BURST_BITS);
        let mut rng = Rng::new(3);
        // BPSK at Es/N0 = 0 dB: the code rate is about 1/5, so this decodes
        let llr: Vec<f32> = bits
            .iter()
            .map(|&b| {
                let y = (1.0 - 2.0 * f64::from(b)) + rng.gauss();
                (2.0 * y) as f32
            })
            .collect();
        assert_eq!(turbo_decode(&llr, 8).unwrap(), f);
    }

    #[test]
    fn burst_loopback_with_offset() {
        let mut bits = turbo_encode(&pack_drone_id(&sample_id()));
        let scr = scrambler_bits(BURST_BITS, 0);
        for (b, s) in bits.iter_mut().zip(&scr) {
            *b ^= s;
        }
        for first in [true, false] {
            let b = build_burst(&bits, first);
            let mut x = vec![Complex32::default(); 500];
            x.extend(&b);
            x.extend(vec![Complex32::default(); 500]);
            crate::util::mix(&mut x, 37e3, FS, 0);
            Rng::new(1).add_noise(&mut x, 0.1);
            let r = receive_burst(&x);
            assert!(r.zc, "{r:?}");
            assert!((r.cfo_hz - 37e3).abs() < 500.0, "{}", r.cfo_hz);
            assert_eq!(r.id.unwrap().serial, "OnAirTestDrone01");
        }
    }
}
