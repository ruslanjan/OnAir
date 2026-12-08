// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT second-generation beacons (SGB, C/S T.018 Issue 1 Rev 4): message layer, spreading codes, the burst
//! demodulator and the burst detector. Port of `core/src/sarsat/sgb_proto.cpp`, `sgb_rx.cpp` and `sgb_gen.cpp`.
//!
//! 250 bit message = 202 information bits + 48 bit BCH(250,202) (up to 6 errors), bits numbered from 1. Odd bits go through the I
//! channel, even bits through the Q channel; each channel bit is 256 chips of a PRN sequence (inverted for a 1), 38 400 chips/s,
//! O-QPSK (Q half a chip later). The preamble is 25 channel bits of 0 on both channels. The rotating field (bits 155-202) is only
//! identified (bits 155-158).

use super::proto::{Beacon, country_of_mid};
use crate::util::{FftBox, bits_hex};
use onair_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const INFO_BITS: usize = 202;
pub const MSG_BITS: usize = 250;
pub const CHIPS: usize = 38_400;
pub const CHIP_RATE: f64 = 38_400.0;
/// The rate the detector and the demodulator work at: 4 samples a chip.
pub const FS: f64 = 153_600.0;
/// 406.050 MHz relative to the 406.028 MHz dial.
pub const OFFSET_HZ: f64 = 22_000.0;

const SPS: usize = 4;
const PRE_SAMPLES: usize = 6400 * SPS;
const BURST_SAMPLES: usize = CHIPS * SPS;
const SYMS: usize = 150;
const CHIPS_PER_SYM: usize = 256;

type Cd = num_complex::Complex<f64>;

fn lfsr(init: u32, n: usize) -> Vec<u8> {
    let mut r = init;
    (0..n)
        .map(|_| {
            let o = (r & 1) as u8;
            let fb = (r ^ r >> 18) & 1;
            r = r >> 1 | fb << 22;
            o
        })
        .collect()
}

/// The 38 400 chips of one PRN segment (Table 2.2): chip 0 = +1, 1 = -1.
pub fn prn(q: bool, self_test: bool) -> Vec<u8> {
    const INIT: [[&str; 2]; 2] = [
        ["00000000000000000000001", "00110101100000111111100"],
        ["10100101100100111110000", "01111001110100100101000"],
    ];
    let s = INIT[self_test as usize][q as usize];
    let mut r = 0u32;
    for (i, c) in s.bytes().enumerate() {
        if c == b'1' {
            r |= 1 << (22 - i);
        }
    }
    lfsr(r, CHIPS)
}

struct Gf {
    ex: [u16; 512],
    lg: [u16; 256],
}
static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        ex: [0; 512],
        lg: [0; 256],
    };
    let mut x = 1u16;
    for i in 0..255 {
        g.ex[i] = x;
        g.lg[x as usize] = i as u16;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x11D;
        }
    }
    for i in 255..512 {
        g.ex[i] = g.ex[i - 255];
    }
    g
});
impl Gf {
    fn mul(&self, a: u16, b: u16) -> u16 {
        if a == 0 || b == 0 {
            0
        } else {
            self.ex[self.lg[a as usize] as usize + self.lg[b as usize] as usize]
        }
    }
    fn inv(&self, a: u16) -> u16 {
        self.ex[255 - self.lg[a as usize] as usize]
    }
}

fn poly_mul(a: u64, b: u64) -> u64 {
    let mut r = 0u64;
    for i in 0..64 {
        if b >> i & 1 != 0 {
            r ^= a << i;
        }
    }
    r
}

/// The generator polynomial g(X) as a 49 bit number (annex B.1).
pub fn generator() -> u64 {
    [0x11D, 0x177, 0x1F3, 0x169, 0x1BD, 0x1E7]
        .iter()
        .fold(1, |g, &p| poly_mul(g, p))
}

/// The 48 bit BCH check of the first 202 bits.
pub fn bch(info: &[u8]) -> u64 {
    let g = generator();
    let mask = (1u64 << 48) - 1;
    let mut reg = 0u64;
    for i in 0..INFO_BITS {
        let bit = info.get(i).map_or(0, |b| (b & 1) as u64);
        let fb = (reg >> 47 & 1) ^ bit;
        reg = (reg << 1) & mask;
        if fb != 0 {
            reg ^= g & mask;
        }
    }
    reg
}

/// Repairs up to 6 bit errors of the 250 bits in place: the bits repaired, None when it cannot.
pub fn correct(bits: &mut [u8]) -> Option<usize> {
    if bits.len() < MSG_BITS {
        return None;
    }
    let f = &*GF;
    let mut s = [0u16; 13];
    for p in 1..=MSG_BITS {
        if bits[p - 1] & 1 == 0 {
            continue;
        }
        let d = MSG_BITS - p;
        for (i, si) in s.iter_mut().enumerate().skip(1) {
            *si ^= f.ex[(i * d) % 255];
        }
    }
    if s[1..].iter().all(|&v| v == 0) {
        return Some(0);
    }
    let mut c = [0u16; 16];
    let mut b = [0u16; 16];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m, mut bb) = (0usize, 1usize, 1u16);
    for n in 0..12 {
        let mut d = s[n + 1];
        for i in 1..=l {
            d ^= f.mul(c[i], s[n + 1 - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let t = c;
        let coef = f.mul(d, f.inv(bb));
        for i in 0..16 {
            if i + m < 16 {
                c[i + m] ^= f.mul(coef, b[i]);
            }
        }
        if 2 * l <= n {
            l = n + 1 - l;
            b = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > 6 {
        return None;
    }
    let mut found = [0usize; 8];
    let mut nf = 0;
    for d in 0..255usize {
        let mut v = 0u16;
        for (i, &ci) in c.iter().enumerate().take(l + 1) {
            if ci != 0 {
                v ^= f.ex[(f.lg[ci as usize] as usize + ((255 - d) % 255) * i) % 255];
            }
        }
        if v == 0 {
            if d >= MSG_BITS || nf >= 7 {
                return None;
            }
            found[nf] = d;
            nf += 1;
        }
    }
    if nf != l {
        return None;
    }
    for &d in &found[..nf] {
        bits[MSG_BITS - 1 - d] ^= 1;
    }
    Some(nf)
}

fn field(b: &[u8], first: usize, n: usize) -> u64 {
    (0..n).fold(0, |v, i| v << 1 | (b[first - 1 + i] & 1) as u64)
}
fn put(b: &mut [u8], first: usize, n: usize, v: u64) {
    for i in 0..n {
        b[first - 1 + i] = (v >> (n - 1 - i) & 1) as u8;
    }
}

fn enc_pos(
    b: &mut [u8],
    first: usize,
    deg_bits: usize,
    v: f64,
    max_deg: f64,
    def: bool,
    latitude: bool,
) {
    if def {
        put(b, first, 1, 0);
        put(b, first + 1, deg_bits, (1 << deg_bits) - 1);
        put(
            b,
            first + 1 + deg_bits,
            15,
            if latitude { 0x03E0 } else { 0x7C1F },
        );
        return;
    }
    let a = v.abs().min(max_deg);
    let total = (a * 32768.0).round() as u64;
    put(b, first, 1, (v < 0.0) as u64);
    put(b, first + 1, deg_bits, total >> 15);
    put(b, first + 1 + deg_bits, 15, total & 0x7FFF);
}
fn dec_pos(b: &[u8], first: usize, deg_bits: usize) -> f64 {
    let v =
        field(b, first + 1, deg_bits) as f64 + field(b, first + 1 + deg_bits, 15) as f64 / 32768.0;
    if b[first - 1] != 0 { -v } else { v }
}

/// A test beacon.
#[derive(Clone, Debug)]
pub struct SgbSpec {
    pub tac: i32,
    pub serial: i32,
    pub mid: i32,
    pub homing: bool,
    pub rls: bool,
    pub test: bool,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub vessel_type: i32,
    pub vessel_id: u64,
    /// 0 ELT, 1 EPIRB, 2 PLB, 3 ELT(DT).
    pub beacon_type: i32,
    pub cancel: bool,
    pub rot_id: i32,
    pub rot_data: u64,
}

impl Default for SgbSpec {
    fn default() -> Self {
        SgbSpec {
            tac: 230,
            serial: 573,
            mid: 201,
            homing: false,
            rls: false,
            test: false,
            has_pos: true,
            lat: 0.0,
            lon: 0.0,
            vessel_type: 0,
            vessel_id: 0,
            beacon_type: 1,
            cancel: false,
            rot_id: 0,
            rot_data: 0,
        }
    }
}

/// The 250 bits of a message.
pub fn encode(s: &SgbSpec) -> Vec<u8> {
    let mut b = vec![0u8; MSG_BITS];
    put(&mut b, 1, 16, s.tac as u64 & 0xFFFF);
    put(&mut b, 17, 14, s.serial as u64 & 0x3FFF);
    put(&mut b, 31, 10, s.mid as u64 & 0x3FF);
    put(&mut b, 41, 1, s.homing as u64);
    put(&mut b, 42, 1, s.rls as u64);
    put(&mut b, 43, 1, s.test as u64);
    enc_pos(&mut b, 44, 7, s.lat, 90.0, !s.has_pos, true);
    enc_pos(&mut b, 67, 8, s.lon, 180.0, !s.has_pos, false);
    put(&mut b, 91, 3, s.vessel_type as u64 & 7);
    put(&mut b, 94, 44, s.vessel_id & ((1 << 44) - 1));
    put(&mut b, 138, 3, s.beacon_type as u64 & 7);
    put(&mut b, 141, 14, if s.cancel { 0 } else { 0x3FFF });
    put(&mut b, 155, 4, s.rot_id as u64 & 15);
    put(&mut b, 159, 44, s.rot_data & ((1 << 44) - 1));
    let c = bch(&b[..INFO_BITS]);
    put(&mut b, 203, 48, c);
    b
}

/// The 23 hex ID (section 3.6).
pub fn hex_id(b: &[u8]) -> String {
    let mut h = vec![0u8; 92];
    h[0] = 1;
    h[1..11].copy_from_slice(&b[30..40]);
    h[11] = 1;
    h[12] = 0;
    h[13] = 1;
    h[14..44].copy_from_slice(&b[..30]);
    h[44] = b[42];
    h[45..48].copy_from_slice(&b[90..93]);
    h[48..92].copy_from_slice(&b[93..137]);
    bits_hex(&h, 0, 92)
}

/// Reads 250 corrected bits (spare bits all ones or all zeros, beacon type not spare).
pub fn decode(b: &[u8]) -> Option<Beacon> {
    if b.len() < MSG_BITS {
        return None;
    }
    let spare = field(b, 141, 14);
    if spare != 0x3FFF && spare != 0 {
        return None;
    }
    let ty = field(b, 138, 3) as usize;
    if ty > 3 {
        return None;
    }
    let mut r = Beacon {
        valid: true,
        second: true,
        long_msg: true,
        tac: field(b, 1, 16) as i32,
        serial: field(b, 17, 14) as i32,
        mid: field(b, 31, 10) as i32,
        homing: b[40] != 0,
        rls: b[41] != 0,
        test_proto: b[42] != 0,
        self_test: b[42] != 0,
        ..Beacon::default()
    };
    r.country = country_of_mid(r.mid).to_string();
    r.beacon_type = ["ELT", "EPIRB", "PLB", "ELT(DT)"][ty].into();
    r.proto_name = if spare == 0 {
        "Second generation (cancellation)"
    } else {
        "Second generation"
    }
    .into();
    r.hex_id = hex_id(b);
    r.id_text = format!("TAC {}, serial {}", r.tac, r.serial);
    let lat_bits = field(b, 44, 23);
    let lon_bits = field(b, 67, 24);
    let dflt = lat_bits == (0x7F << 15 | 0x3E0) && lon_bits == (0xFF << 15 | 0x7C1F);
    if !dflt {
        r.has_pos = true;
        r.fine = true;
        r.lat = dec_pos(b, 44, 7);
        r.lon = dec_pos(b, 67, 8);
        r.pos_precision_deg = 0.5 / 32768.0;
        if r.lat.abs() > 90.0 || r.lon.abs() > 180.0 {
            r.has_pos = false;
        }
    }
    r.rot_id = field(b, 155, 4) as i32;
    r.raw_hex = bits_hex(b, 0, MSG_BITS);
    Some(r)
}

/// Made-up second-generation test beacons.
pub fn test_beacons() -> Vec<SgbSpec> {
    vec![
        SgbSpec {
            tac: 4711,
            serial: 1234,
            mid: 277,
            beacon_type: 1,
            homing: true,
            lat: 55.7041,
            lon: 20.9873,
            rot_id: 0,
            rot_data: 0x1_2345_6789,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 65535,
            serial: 16383,
            mid: 512,
            beacon_type: 2,
            lat: -41.2865,
            lon: -174.7762,
            rot_id: 1,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 230,
            serial: 573,
            mid: 201,
            beacon_type: 0,
            has_pos: false,
            vessel_type: 3,
            vessel_id: 0x3_C644_4123,
            homing: true,
            rls: true,
            rot_id: 2,
            ..SgbSpec::default()
        },
        SgbSpec {
            tac: 100,
            serial: 7,
            mid: 366,
            beacon_type: 2,
            test: true,
            lat: 37.7749,
            lon: -122.4194,
            ..SgbSpec::default()
        },
    ]
}

/// One burst (1 s, O-QPSK with rectangular chips) at `rate`, unit power. `chip_ppm`: chip rate error.
pub fn burst_samples(
    bits: &[u8],
    rate: f64,
    carrier_hz: f64,
    self_test: bool,
    chip_ppm: f64,
) -> Vec<Complex32> {
    let pi = prn(false, self_test);
    let pq = prn(true, self_test);
    let chip_rate = CHIP_RATE * (1.0 + chip_ppm * 1e-6);
    let n = (rate * (CHIPS as f64 / CHIP_RATE)).round() as usize + (rate * 0.002) as usize;
    let chip_val = |p: &[u8], pos: f64, parity: usize| -> f64 {
        if pos < 0.0 {
            return 0.0;
        }
        let c = pos as usize;
        if c >= CHIPS {
            return 0.0;
        }
        let sym = c / 256;
        let bit = if sym >= 25 {
            bits.get(2 * (sym - 25) + parity).map_or(0, |b| b & 1)
        } else {
            0
        };
        1.0 - 2.0 * (p[c] ^ bit) as f64
    };
    let w = 2.0 * PI * carrier_hz / rate;
    let mut ph = 0.0f64;
    let amp = std::f64::consts::FRAC_1_SQRT_2;
    (0..n)
        .map(|i| {
            let cp = i as f64 / rate * chip_rate;
            let a = chip_val(&pi, cp, 0);
            let b = chip_val(&pq, cp - 0.5, 1);
            let (s, c) = ph.sin_cos();
            ph += w;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            Complex32::new(
                (amp * (a * c - b * s)) as f32,
                (amp * (a * s + b * c)) as f32,
            )
        })
        .collect()
}

struct Prn {
    i: Vec<f64>,
    q: Vec<f64>,
    pre: Vec<Cd>,
}

static PRNS: LazyLock<[Prn; 2]> = LazyLock::new(|| {
    let mk = |st: bool| {
        let i: Vec<f64> = prn(false, st)
            .iter()
            .map(|&c| 1.0 - 2.0 * c as f64)
            .collect();
        let q: Vec<f64> = prn(true, st)
            .iter()
            .map(|&c| 1.0 - 2.0 * c as f64)
            .collect();
        // the preamble waveform at 4 samples per chip: I chips, Q chips half a chip (2 samples) later
        let pre = (0..PRE_SAMPLES)
            .map(|n| Cd::new(i[n / SPS], if n >= 2 { q[(n - 2) / SPS] } else { 0.0 }))
            .collect();
        Prn { i, q, pre }
    };
    [mk(false), mk(true)]
});

/// A decoded burst.
#[derive(Clone, Debug)]
pub struct SgbHit {
    pub b: Beacon,
    pub cfo_hz: f64,
    /// Of the despread channel bits (symbol energy over noise).
    pub snr_db: f32,
}

/// x holds a burst whose start lies near sample `start` (+- a few samples), at FS. Some when the BCH check passes.
pub fn demod_burst(x: &[Complex32], start: usize, cfo_hz: f64) -> Option<SgbHit> {
    let len = BURST_SAMPLES + 16;
    if start + len > x.len() {
        return None;
    }
    for self_test in [false, true] {
        let pr = &PRNS[self_test as usize];
        let pre = &pr.pre;
        let mut y = vec![Cd::new(0.0, 0.0); len];
        let mut f = cfo_hz;
        let build = |y: &mut Vec<Cd>, st: i64, f: f64| {
            let stp = Cd::from_polar(1.0, -2.0 * PI * f / FS);
            let mut lo = Cd::new(1.0, 0.0);
            for (n, v) in y.iter_mut().enumerate() {
                let idx = st + n as i64;
                *v = if idx >= 0 && (idx as usize) < x.len() {
                    let s = x[idx as usize];
                    Cd::new(s.re as f64, s.im as f64)
                } else {
                    Cd::new(0.0, 0.0)
                } * lo;
                lo *= stp;
                if n & 1023 == 1023 {
                    lo /= lo.norm();
                }
            }
        };
        let mut st = start as i64;
        build(&mut y, st, f);
        const BLK: usize = 80;
        const NB: usize = PRE_SAMPLES / BLK;
        let blocks = |y: &[Cd]| -> Vec<Cd> {
            (0..NB)
                .map(|b| (b * BLK..(b + 1) * BLK).map(|n| y[n] * pre[n].conj()).sum())
                .collect()
        };
        // timing: the shift of -3..+3 samples with the most preamble energy (non-coherent over blocks)
        {
            let mut best = -1.0;
            let mut bs = 0i64;
            for sh in -3i64..=3 {
                let mut e = 0.0;
                for b in (0..NB).step_by(2) {
                    let mut a = Cd::new(0.0, 0.0);
                    for n in b * BLK..(b + 1) * BLK {
                        let k = n as i64 + sh;
                        if k >= 0 && (k as usize) < len {
                            a += y[k as usize] * pre[n].conj();
                        }
                    }
                    e += a.norm();
                }
                if e > best {
                    best = e;
                    bs = sh;
                }
            }
            if bs != 0 {
                st += bs;
                build(&mut y, st, f);
            }
        }
        // carrier: block sums, lags 1, 8, 40 blocks
        for lag in [1usize, 8, 40] {
            let z = blocks(&y);
            let mut acc = Cd::new(0.0, 0.0);
            for b in 0..NB - lag {
                acc += z[b + lag] * z[b].conj();
            }
            let d = acc.arg() / (2.0 * PI * (lag * BLK) as f64 / FS);
            f += d;
            let stp = Cd::from_polar(1.0, -2.0 * PI * d / FS);
            let mut lo = Cd::new(1.0, 0.0);
            for (n, v) in y.iter_mut().enumerate() {
                *v *= lo;
                lo *= stp;
                if n & 1023 == 1023 {
                    lo /= lo.norm();
                }
            }
        }
        let z = blocks(&y);
        let mut phi = z[..24].iter().sum::<Cd>().arg();
        let mut p = vec![Cd::new(0.0, 0.0); len + 1];
        for n in 0..len {
            p[n + 1] = p[n] + y[n];
        }
        let win = |at: f64| -> Cd {
            let i0 = at.round() as i64;
            if i0 < 0 || (i0 as usize + SPS) > len {
                return Cd::new(0.0, 0.0);
            }
            p[i0 as usize + SPS] - p[i0 as usize]
        };
        let (mut pos, mut omega) = (0.0f64, 0.0f64);
        let spc = SPS as f64 / (1.0 + f / 406.05e6);
        let (kp, ki, gt) = (0.1011, 0.00539, 0.1);
        let mut zi = vec![0.0f64; SYMS];
        let mut zq = vec![0.0f64; SYMS];
        let mut pre_ok = 0;
        for j in 0..SYMS {
            let mut a = [Cd::new(0.0, 0.0); 6];
            for k in 0..CHIPS_PER_SYM {
                let c = j * CHIPS_PER_SYM + k;
                let rot = Cd::from_polar(1.0, -(phi + omega * k as f64 / CHIPS_PER_SYM as f64));
                let ai = pos + k as f64 * spc;
                let aq = ai + spc * 0.5;
                let (si, sq) = (pr.i[c], pr.q[c]);
                a[0] += win(ai) * rot * si;
                a[1] += win(ai - 1.0) * rot * si;
                a[2] += win(ai + 1.0) * rot * si;
                a[3] += win(aq) * rot * sq;
                a[4] += win(aq - 1.0) * rot * sq;
                a[5] += win(aq + 1.0) * rot * sq;
            }
            let (vi, vq) = (a[0].re, a[3].im);
            zi[j] = vi;
            zq[j] = vq;
            let (mut di, mut dq) = (vi.signum(), vq.signum());
            if j < SYMS - 125 {
                di = 1.0;
                dq = 1.0;
                if vi > 0.0 && vq > 0.0 {
                    pre_ok += 1;
                }
            }
            let mag = (vi * vi + vq * vq).sqrt() + 1e-30;
            let e = (vq * di - vi * dq) / (mag * 2f64.sqrt());
            phi += omega + kp * e;
            omega += ki * e;
            let early = a[1].re.abs() + a[4].im.abs();
            let late = a[2].re.abs() + a[5].im.abs();
            pos += CHIPS_PER_SYM as f64 * spc + 4.0 * gt * (late - early) / (early + late + 1e-30);
        }
        if pre_ok < 20 {
            continue;
        }
        let mut bits = vec![0u8; MSG_BITS];
        for m in 0..125 {
            bits[2 * m] = (zi[25 + m] < 0.0) as u8;
            bits[2 * m + 1] = (zq[25 + m] < 0.0) as u8;
        }
        let received = bits.clone();
        let Some(fixed) = correct(&mut bits) else {
            continue;
        };
        let Some(mut b) = decode(&bits) else { continue };
        b.corrected = fixed as i32;
        b.rx_hex = bits_hex(&received, 0, MSG_BITS);
        b.fixed_bits = (0..MSG_BITS)
            .filter(|&i| bits[i] != received[i])
            .map(|i| i as i32 + 1)
            .collect();
        let (mut m1, mut m2) = (0.0, 0.0);
        for m in 0..125 {
            let (a, c) = (zi[25 + m].abs(), zq[25 + m].abs());
            m1 += a + c;
            m2 += a * a + c * c;
        }
        m1 /= 250.0;
        m2 /= 250.0;
        let var = (m2 - m1 * m1).max(1e-12 * m1 * m1);
        b.self_test = b.self_test || self_test;
        return Some(SgbHit {
            b,
            cfo_hz: f,
            snr_db: (10.0 * (m1 * m1 / (2.0 * var)).max(1e-6).log10()) as f32,
        });
    }
    None
}

const RING: usize = 262_144;
const STEP: u64 = 76_800;

/// The burst finder: a differential matched filter on the known preamble (insensitive to the carrier offset), done with FFTs over
/// a ring of 1.7 s, every 0.5 s.
pub struct SgbDetector {
    ring: Vec<Complex32>,
    total: u64,
    last_check: u64,
    fft: Option<FftBox>,
    templ: Vec<Vec<Complex32>>,
    hits: Vec<SgbHit>,
    done: Vec<f64>,
    pub candidates: u64,
}

impl Default for SgbDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl SgbDetector {
    pub fn new() -> Self {
        SgbDetector {
            ring: vec![Complex32::default(); RING],
            total: 0,
            last_check: 0,
            fft: None,
            templ: Vec::new(),
            hits: Vec::new(),
            done: Vec::new(),
            candidates: 0,
        }
    }
    pub fn reset(&mut self) {
        self.total = 0;
        self.last_check = 0;
        self.hits.clear();
        self.done.clear();
        self.candidates = 0;
    }
    pub fn take(&mut self) -> Vec<SgbHit> {
        std::mem::take(&mut self.hits)
    }
    pub fn push(&mut self, x: Complex32) {
        self.ring[(self.total % RING as u64) as usize] = x;
        self.total += 1;
        if self.total >= RING as u64 && self.total - self.last_check >= STEP {
            self.last_check = self.total;
            self.check();
        }
    }
    fn check(&mut self) {
        if self.fft.is_none() {
            let mut f = FftBox::new(RING);
            for st in [false, true] {
                let pre = &PRNS[st as usize].pre;
                let mut dc = Cd::new(0.0, 0.0);
                for n in 2..PRE_SAMPLES {
                    dc += pre[n] * pre[n - 2].conj();
                }
                dc /= (PRE_SAMPLES - 2) as f64;
                let mut t = vec![Complex32::default(); RING];
                for n in 2..PRE_SAMPLES {
                    let v = pre[n] * pre[n - 2].conj() - dc;
                    t[n] = Complex32::new(v.re as f32, v.im as f32);
                }
                f.forward(&mut t);
                self.templ.push(t);
            }
            self.fft = Some(f);
        }
        let Some(fft) = self.fft.as_mut() else { return };
        let base = self.total - RING as u64;
        let x: Vec<Complex32> = (0..RING)
            .map(|i| self.ring[((base + i as u64) % RING as u64) as usize])
            .collect();
        let mut dr = vec![Complex32::default(); RING];
        for n in 2..RING {
            dr[n] = x[n] * x[n - 2].conj();
        }
        fft.forward(&mut dr);
        for test in 0..2 {
            let mut c: Vec<Complex32> = dr
                .iter()
                .zip(&self.templ[test])
                .map(|(a, b)| a * b.conj())
                .collect();
            fft.inverse(&mut c);
            let valid = RING - PRE_SAMPLES;
            let mut p: Vec<f32> = c[..valid].iter().map(|v| v.norm_sqr()).collect();
            let mean = p.iter().map(|&v| v as f64).sum::<f64>() / valid as f64;
            if !(mean > 1e-12) || !mean.is_finite() {
                continue;
            }
            for _ in 0..3 {
                let (pk, pm) =
                    p.iter().enumerate().fold(
                        (0usize, 0f32),
                        |a, (k, &v)| if v > a.1 { (k, v) } else { a },
                    );
                if (pm as f64) < 22.0 * mean {
                    break;
                }
                for v in &mut p[pk.saturating_sub(2048)..(pk + 2048).min(valid)] {
                    *v = 0.0;
                }
                self.candidates += 1;
                let start_abs = (base + pk as u64) as f64;
                if self.done.iter().any(|d| (d - start_abs).abs() < 40_000.0) {
                    continue;
                }
                if pk + BURST_SAMPLES + 32 > RING {
                    continue; // not complete yet: a later look finds it
                }
                let cfo = (c[pk].im as f64).atan2(c[pk].re as f64) * FS / (4.0 * PI);
                if let Some(h) = demod_burst(&x, pk, cfo) {
                    self.hits.push(h);
                    self.done.push(start_abs);
                    if self.done.len() > 16 {
                        self.done.remove(0);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prn_and_bch() {
        // the first chips of the normal I segment (Table 2.2: 0000 0000 0000 0000 0000 0010 ...) come from register value 1
        let p = prn(false, false);
        assert_eq!(p[0], 1);
        assert!(p[1..22].iter().all(|&c| c == 0));
        for s in test_beacons() {
            let b = encode(&s);
            let mut e = b.clone();
            for k in [3, 50, 99, 150, 201, 240] {
                e[k] ^= 1;
            }
            assert_eq!(correct(&mut e), Some(6));
            assert_eq!(e, b);
            let o = decode(&b).unwrap();
            assert_eq!(o.tac, s.tac);
            assert_eq!(o.hex_id.len(), 23);
            if s.has_pos {
                assert!((o.lat - s.lat).abs() < 1e-4 && (o.lon - s.lon).abs() < 1e-4);
            } else {
                assert!(!o.has_pos);
            }
        }
        let mut e = encode(&test_beacons()[0]);
        for k in [1, 2, 3, 4, 5, 6, 7, 8] {
            e[k * 20] ^= 1;
        }
        let r = correct(&mut e);
        assert!(r.is_none() || decode(&e).map(|b| b.tac) != Some(4711) || r == Some(0));
    }

    #[test]
    fn burst_demod_clean() {
        let s = &test_beacons()[1];
        let mut x = vec![Complex32::default(); 2000];
        x.extend(burst_samples(&encode(s), FS, 1234.0, false, 0.0));
        x.extend(vec![Complex32::default(); 2000]);
        let h = demod_burst(&x, 2000, 1200.0).expect("decodes");
        assert_eq!(h.b.tac, 65535);
        assert!((h.cfo_hz - 1234.0).abs() < 5.0, "{}", h.cfo_hz);
    }
}

#[cfg(test)]
mod sweep {
    use super::*;
    /// `cargo test --release -p onair-mode-sarsat -- --ignored sgb_sweep --nocapture`
    #[test]
    #[ignore]
    fn sgb_sweep() {
        for snr in [0.0f64, 2.0, 4.0, 6.0] {
            let mut ok = 0;
            let mut det = 0;
            for seed in 1..=4u64 {
                let s = &test_beacons()[1];
                let mut x = vec![Complex32::default(); 2000];
                x.extend(burst_samples(&encode(s), FS, 0.0, false, 0.0));
                x.extend(vec![Complex32::default(); 300_000]);
                let sig_rel = (FS / (2.0 * 2400.0 * 10f64.powf(snr / 10.0))).sqrt();
                let mut r = crate::util::Rng::new(seed);
                r.add_noise(&mut x, sig_rel as f32);
                if demod_burst(&x, 2000, 0.0).is_some() {
                    ok += 1;
                }
                let mut d = SgbDetector::new();
                for &v in &x {
                    d.push(v);
                }
                det += d.take().len();
            }
            println!("{snr} dB: demod {ok}/4 detector {det}/4");
        }
    }
}
