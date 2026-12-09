// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! cdma2000 / IS-95 (spreading rate 1, 1.2288 Mchip/s): the pilot PN sequences, Walsh functions, the K = 9 rate 1/2
//! code, CRC-30, the block interleaver and the Sync Channel Message. References: 3GPP2 C.S0002-0 (pilot PN 3.1.3.1.13,
//! the convolutional code 3.1.3.1.4.1.4, symbol repetition and the bit reversal interleaver 3.1.3.1.7), C.S0004-0 (the
//! Sync Channel capsule: SOM bit, MSG_LENGTH, CRC-30, 2.1.1.5.1.2 and 3.1.2.4) and C.S0005-0 (the Sync Channel Message,
//! 3.7.2.3.2.26).

use std::sync::OnceLock;

pub const CHIP_RATE: f64 = 1_228_800.0;
/// Chips per pilot PN period = one Sync Channel frame (26.666 ms).
pub const PN_LEN: usize = 32768;
/// PILOT_PN is in units of 64 chips (512 offsets).
pub const OFFSET_UNIT: usize = 64;
/// The receiver's working rate: two samples per chip.
pub const FS: f64 = 2.0 * CHIP_RATE;

pub type Bits = Vec<u8>;

/// A maximum length sequence from the recursion of C.S0002 3.1.3.1.13.1, with the extra '0' after the run of 14
/// zeros, rotated so that index 0 is the first '1' after the 15 zeros.
fn make_pn(taps: &[usize]) -> Vec<u8> {
    let mut m = vec![0u8; 32767 + 15];
    m[14] = 1;
    for n in 15..m.len() {
        m[n] = taps.iter().fold(0, |v, &t| v ^ m[n - t]);
    }
    let s = &m[..32767];
    let len = s.len();
    let (mut run, mut end) = (0, 0);
    for k in 0..2 * len {
        if s[k % len] == 0 {
            run += 1;
            if run == 14 {
                end = k % len;
                break;
            }
        } else {
            run = 0;
        }
    }
    let mut out: Vec<u8> = (1..=len).map(|k| s[(end + k) % len]).collect();
    out.push(0);
    out
}

/// The zero-offset in-phase pilot PN sequence (period 2^15), as bits.
pub fn pn_i() -> &'static [u8] {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    S.get_or_init(|| make_pn(&[15, 10, 8, 7, 6, 2]))
}

/// The zero-offset quadrature pilot PN sequence.
pub fn pn_q() -> &'static [u8] {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    S.get_or_init(|| make_pn(&[15, 12, 11, 10, 9, 5, 4, 3]))
}

/// Walsh function `n`, chip `k`, as a bit (0 -> +1).
pub fn walsh_bit(n: usize, k: usize) -> bool {
    (n & k).count_ones() & 1 == 1
}

/// The K = 9, rate 1/2 encoder (g0 = 753, g1 = 561 octal), c0 first; the state continues across calls.
#[derive(Clone, Copy, Debug, Default)]
pub struct ConvEnc {
    pub sr: u32,
}

impl ConvEnc {
    pub fn outputs(sr: u32) -> (u8, u8) {
        // g as written: bit 8 = the current input ... bit 0 = the oldest; sr has bit 0 = the newest
        let mut r = 0u32;
        for i in 0..9 {
            r |= ((sr >> i) & 1) << (8 - i);
        }
        (
            ((r & 0o753).count_ones() & 1) as u8,
            ((r & 0o561).count_ones() & 1) as u8,
        )
    }

    pub fn push(&mut self, b: u8, out: &mut Bits) {
        self.sr = ((self.sr << 1) | u32::from(b & 1)) & 0x1FF;
        let (a, c) = Self::outputs(self.sr);
        out.push(a);
        out.push(c);
    }
}

/// Soft decision Viterbi over a whole stream: llr > 0 means code bit 0; 2 values per information bit; free start
/// and free end.
pub fn viterbi_k9(llr: &[f32]) -> Bits {
    static TAB: OnceLock<Vec<(u8, u8)>> = OnceLock::new();
    let tab = TAB.get_or_init(|| {
        let mut t = vec![(0, 0); 512];
        for s in 0..256u32 {
            for b in 0..2u32 {
                t[(s * 2 + b) as usize] = ConvEnc::outputs(((s << 1) | b) & 0x1FF);
            }
        }
        t
    });
    let nt = llr.len() / 2;
    let mut out = vec![0u8; nt];
    if nt == 0 {
        return out;
    }
    let mut m = vec![0f32; 256];
    let mut nm = vec![0f32; 256];
    let mut dec = vec![0u8; nt * 256];
    for t in 0..nt {
        let (a, b) = (llr[2 * t], llr[2 * t + 1]);
        let (a, b) = (
            if a.is_finite() { a } else { 0.0 },
            if b.is_finite() { b } else { 0.0 },
        );
        nm.fill(f32::NEG_INFINITY);
        for s in 0..256usize {
            let ms = m[s];
            for u in 0..2usize {
                let c = tab[s * 2 + u];
                let bm = (if c.0 != 0 { -a } else { a }) + (if c.1 != 0 { -b } else { b });
                let ns = ((s << 1) | u) & 255;
                let v = ms + bm;
                if v > nm[ns] {
                    nm[ns] = v;
                    dec[t * 256 + ns] = (s >> 7) as u8;
                }
            }
        }
        let mx = nm.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        for s in 0..256 {
            m[s] = nm[s] - mx;
        }
    }
    let mut s = (0..256).max_by(|&x, &y| m[x].total_cmp(&m[y])).unwrap_or(0) as u32;
    for t in (0..nt).rev() {
        out[t] = (s & 1) as u8;
        s = (s >> 1) | (u32::from(dec[t * 256 + s as usize]) << 7);
    }
    out
}

/// CRC-30 of the first `n` bits (C.S0004 2.1.1.5.1.2: registers start at all ones, the output is inverted).
pub fn crc30(b: &[u8], n: usize) -> u32 {
    const POLY: u32 = 0x2030_B9C7;
    let mut r: u32 = 0x3FFF_FFFF;
    for &bit in b.iter().take(n) {
        let fb = ((r >> 29) & 1) ^ u32::from(bit & 1);
        r = (r << 1) & 0x3FFF_FFFF;
        if fb != 0 {
            r ^= POLY;
        }
    }
    !r & 0x3FFF_FFFF
}

/// Bit reversal of an `m` bit value.
pub fn bro(v: usize, m: u32) -> usize {
    (0..m).fold(0, |r, i| r | ((v >> i) & 1) << (m - 1 - i))
}

/// The block interleaver of C.S0002 3.1.3.1.7.1.1: transmitted symbol i is input address 2^m (i mod J) + BRO_m(i / J).
pub fn interleave_addr(i: usize, m: u32, j: usize) -> usize {
    (1 << m) * (i % j) + bro(i / j, m)
}

/// The Sync Channel Message (C.S0005 3.7.2.3.2.26).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SyncMsg {
    pub p_rev: u32,
    pub min_p_rev: u32,
    pub sid: u32,
    pub nid: u32,
    pub pilot_pn: u32,
    /// 42 bits; only shown.
    pub lc_state: u64,
    /// 36 bits, 80 ms units since the start of System Time (6 January 1980 00:00:00 UTC).
    pub sys_time: u64,
    /// Leap seconds since the start of System Time.
    pub lp_sec: u32,
    /// Local time offset, 30 minute units.
    pub ltm_off: i32,
    pub daylt: bool,
    /// Paging channel rate: 0 9600 bps, 1 4800 bps.
    pub prat: u32,
    pub cdma_freq: u32,
    pub ext_cdma_freq: u32,
}

impl Default for SyncMsg {
    fn default() -> Self {
        SyncMsg {
            p_rev: 6,
            min_p_rev: 2,
            sid: 0,
            nid: 0,
            pilot_pn: 0,
            lc_state: 0,
            sys_time: 0,
            lp_sec: 0,
            ltm_off: 0,
            daylt: false,
            prat: 0,
            cdma_freq: 0,
            ext_cdma_freq: 0,
        }
    }
}

pub const MSG_TYPE_SYNC: u64 = 1;

fn put(b: &mut Bits, v: u64, n: u32) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

/// MSG_TYPE + the fields + PDU_PADDING (the PDU is 8k + 2 bits).
pub fn encode_sync_pdu(m: &SyncMsg) -> Bits {
    let mut b = Bits::new();
    put(&mut b, MSG_TYPE_SYNC, 8);
    put(&mut b, u64::from(m.p_rev), 8);
    put(&mut b, u64::from(m.min_p_rev), 8);
    put(&mut b, u64::from(m.sid), 15);
    put(&mut b, u64::from(m.nid), 16);
    put(&mut b, u64::from(m.pilot_pn), 9);
    put(&mut b, m.lc_state, 42);
    put(&mut b, m.sys_time, 36);
    put(&mut b, u64::from(m.lp_sec), 8);
    put(&mut b, (m.ltm_off & 63) as u64, 6);
    put(&mut b, u64::from(m.daylt), 1);
    put(&mut b, u64::from(m.prat), 2);
    put(&mut b, u64::from(m.cdma_freq), 11);
    put(&mut b, u64::from(m.ext_cdma_freq), 11);
    while b.len() % 8 != 2 {
        b.push(0);
    }
    b
}

/// MSG_LENGTH + PDU + CRC-30.
pub fn encapsulate(pdu: &[u8]) -> Bits {
    let mut c = Bits::new();
    put(&mut c, ((pdu.len() + 38) / 8) as u64, 8);
    c.extend_from_slice(pdu);
    let r = crc30(&c, c.len());
    put(&mut c, u64::from(r), 30);
    c
}

/// Parses a Sync Channel Message PDU (later protocol revisions may add fields: they are ignored, C.S0005 2.6.1.3).
pub fn parse_sync_pdu(pdu: &[u8]) -> Option<SyncMsg> {
    if pdu.len() < 8 + 173 {
        return None;
    }
    let mut p = 0;
    let mut get = |n: usize| {
        let v = pdu[p..p + n]
            .iter()
            .fold(0u64, |v, &b| (v << 1) | u64::from(b & 1));
        p += n;
        v
    };
    if get(8) != MSG_TYPE_SYNC {
        return None;
    }
    let mut m = SyncMsg {
        p_rev: get(8) as u32,
        min_p_rev: get(8) as u32,
        sid: get(15) as u32,
        nid: get(16) as u32,
        pilot_pn: get(9) as u32,
        lc_state: get(42),
        sys_time: get(36),
        lp_sec: get(8) as u32,
        ..SyncMsg::default()
    };
    let lo = get(6) as i32;
    m.ltm_off = if lo & 32 != 0 { lo - 64 } else { lo };
    m.daylt = get(1) != 0;
    m.prat = get(2) as u32;
    m.cdma_freq = get(11) as u32;
    m.ext_cdma_freq = get(11) as u32;
    Some(m)
}

/// Reassembles the capsules of a stream of Sync Channel frames (32 bits each: SOM + 31 bits).
#[derive(Clone, Debug, Default)]
pub struct SyncReassembler {
    buf: Bits,
    active: bool,
    pub crc_fails: u32,
}

impl SyncReassembler {
    /// One frame; the PDUs whose CRC is right go to `pdus`.
    pub fn frame(&mut self, f: &[u8], pdus: &mut Vec<Bits>) {
        if f.len() < 32 {
            return;
        }
        if f[0] != 0 {
            self.buf.clear();
            self.active = true;
        } else if !self.active {
            return;
        }
        self.buf.extend_from_slice(&f[1..32]);
        if self.buf.len() < 8 {
            return;
        }
        let len = self.buf[..8]
            .iter()
            .fold(0usize, |v, &b| (v << 1) | usize::from(b));
        if len < 5 {
            self.buf.clear();
            self.active = false;
            return;
        }
        if self.buf.len() < len * 8 {
            return;
        }
        let nb = len * 8 - 30;
        let got = self.buf[nb..nb + 30]
            .iter()
            .fold(0u32, |v, &b| (v << 1) | u32::from(b));
        if crc30(&self.buf, nb) == got {
            pdus.push(self.buf[8..nb].to_vec());
        } else {
            self.crc_fails += 1;
        }
        self.buf.clear();
        self.active = false;
    }
}

/// Days since 1970-01-01 to (year, month, day) (proleptic Gregorian).
fn civil(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// System Time as text: "2026-11-10 21:14:03.36 UTC", or local time (with the offset of the message) without "UTC".
pub fn sys_time_text(t80: u64, lp_sec: u32, ltm_off: i32, local: bool) -> String {
    // System Time starts at 1980-01-06 00:00:00 UTC (315964800 s after the Unix epoch) and does not count leap seconds
    let mut s = t80 as f64 * 0.08 - f64::from(lp_sec);
    if local {
        s += f64::from(ltm_off) * 1800.0;
    }
    let whole = s.floor();
    let mut cs = ((s - whole) * 100.0).round() as i64;
    let mut u = 315_964_800 + whole as i64;
    if cs >= 100 {
        cs -= 100;
        u += 1;
    }
    let (y, mo, d) = civil(u.div_euclid(86_400));
    let sec = u.rem_euclid(86_400);
    format!(
        "{y:04}-{mo:02}-{d:02} {:02}:{:02}:{:02}.{cs:02}{}",
        sec / 3600,
        sec / 60 % 60,
        sec % 60,
        if local { "" } else { " UTC" }
    )
}

/// The base station transmit frequency of a channel (band classes 0, 1, 4; C.S0002 2.1.1.1), Hz; `None` unknown.
pub fn channel_hz(bc: i32, n: u32) -> Option<f64> {
    let n = f64::from(n);
    match bc {
        0 if (1.0..=799.0).contains(&n) => Some((870.0 + 0.030 * n) * 1e6),
        0 if (991.0..=1023.0).contains(&n) => Some((870.0 + 0.030 * (n - 1023.0)) * 1e6),
        1 if n <= 1199.0 => Some((1930.0 + 0.050 * n) * 1e6),
        4 if n <= 599.0 => Some((1840.0 + 0.050 * n) * 1e6),
        _ => None,
    }
}

/// The band class of a downlink frequency: 0 (800 MHz), 1 (PCS 1900), 4 (Korean PCS), or `None`.
pub fn band_class_at(hz: f64) -> Option<i32> {
    let m = hz / 1e6;
    if (869.0..=894.0).contains(&m) {
        Some(0)
    } else if (1930.0..=1990.0).contains(&m) {
        Some(1)
    } else if (1840.0..=1870.0).contains(&m) {
        Some(4)
    } else {
        None
    }
}

pub fn prat_text(p: u32) -> &'static str {
    match p {
        0 => "9600 bps",
        1 => "4800 bps",
        _ => "reserved",
    }
}
