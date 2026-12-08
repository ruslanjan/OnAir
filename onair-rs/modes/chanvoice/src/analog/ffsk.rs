// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The two 1200 bit/s FFSK data bursts sent on analog FM voice channels: Motorola MDC-1200 and Kenwood FleetSync (ports of
//! `chv_mdc.cpp` and `chv_fsync.cpp`).
//!
//! MDC-1200: tones 1200 and 1800 Hz (a bit that differs from the one before is sent as 1800 Hz, a repeated one as 1200 Hz),
//! 7 bytes of 0x55 and the sync 07 09 2A 44 6F, then 14 bytes: op, argument, unit ID (two bytes), CRC-16 (low byte first), a
//! zero byte and seven bytes of rate 1/2 convolutional parity, the 112 bits interleaved over 7 rows of 16. A "double" packet
//! (ops 0x35 and 0x55) is followed by a second block with four more data bytes. Written from the format as described by the
//! public decoder of Matthew Kaufman (no code of it is used; the C++ notes the same).
//!
//! FleetSync: mark = 1 = 1200 Hz, space = 0 = 1800 Hz, an alternating preamble, the sync 0xA23E, 4 lead-in bits, then two
//! 32-bit words whose low 16 bits of the second are a block check. FleetSync II repeats the data as four 64-bit blocks of
//! four 15-bit single-error-correcting code words. Fleet = word 1 byte 2 + 99, unit = (word 1 byte 3 << 4) + high nibble of
//! word 2 + 999. The format description is from GopherTrunk by Matt Cheramie (Apache-2.0); no code is copied.

use std::f64::consts::PI;

const RATE: f64 = 48_000.0;
const PHASES: usize = 8;

/// A tone-energy bit slicer shared by both decoders: for each of 8 sampling phases, the energy of the last bit time at
/// 1200 and 1800 Hz.
struct Slicer {
    spb: f64,
    len: usize,
    ring: Vec<f32>,
    wr: usize,
    n: u64,
    c12: Vec<f32>,
    s12: Vec<f32>,
    c18: Vec<f32>,
    s18: Vec<f32>,
    next: [f64; PHASES],
}

impl Slicer {
    fn new() -> Slicer {
        let spb = RATE / 1200.0;
        let len = spb.round() as usize;
        let tab = |f: f64, sin: bool| -> Vec<f32> {
            (0..len)
                .map(|i| {
                    let w = 2.0 * PI * f * i as f64 / RATE;
                    (if sin { w.sin() } else { w.cos() }) as f32
                })
                .collect()
        };
        let mut s = Slicer {
            spb,
            len,
            ring: vec![0.0; len],
            wr: 0,
            n: 0,
            c12: tab(1200.0, false),
            s12: tab(1200.0, true),
            c18: tab(1800.0, false),
            s18: tab(1800.0, true),
            next: [0.0; PHASES],
        };
        s.reset();
        s
    }
    fn reset(&mut self) {
        self.ring.iter_mut().for_each(|v| *v = 0.0);
        self.wr = 0;
        self.n = 0;
        for p in 0..PHASES {
            self.next[p] = self.spb * (p + 1) as f64 / PHASES as f64 + self.spb;
        }
    }
    /// Push a sample; calls `f(phase, high_tone_wins)` for each phase whose bit ends here.
    fn push(&mut self, x: f32, mut f: impl FnMut(usize, bool, u64)) {
        self.ring[self.wr] = if x.is_finite() {
            x.clamp(-4.0, 4.0)
        } else {
            0.0
        };
        self.wr = (self.wr + 1) % self.len;
        self.n += 1;
        let now = self.n as f64;
        let mut energies: Option<bool> = None;
        for p in 0..PHASES {
            if now < self.next[p] {
                continue;
            }
            self.next[p] += self.spb;
            let hi = *energies.get_or_insert_with(|| {
                let (mut a, mut b, mut c, mut d) = (0f32, 0f32, 0f32, 0f32);
                let mut pos = self.wr;
                for k in 0..self.len {
                    let v = self.ring[pos];
                    a += v * self.c12[k];
                    b += v * self.s12[k];
                    c += v * self.c18[k];
                    d += v * self.s18[k];
                    pos += 1;
                    if pos == self.len {
                        pos = 0;
                    }
                }
                c * c + d * d > a * a + b * b
            });
            f(p, hi, self.n);
        }
    }
}

fn tones(bits_hz: impl Iterator<Item = f64>, amp: f32) -> Vec<f32> {
    let spb = RATE / 1200.0;
    let mut out = Vec::new();
    let (mut ph, mut t) = (0f64, 0f64);
    for (i, f) in bits_hz.enumerate() {
        let end = ((i + 1) as f64 * spb).round();
        while t.round() < end {
            out.push(amp * ph.sin() as f32);
            ph += 2.0 * PI * f / RATE;
            t += 1.0;
        }
    }
    out
}

// ------------------------------------------------------------------------------------------------ MDC-1200

const MDC_SYNC: [u8; 5] = [0x07, 0x09, 0x2A, 0x44, 0x6F];
const MASK40: u64 = (1 << 40) - 1;

/// One MDC-1200 packet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MdcPacket {
    pub op: u8,
    pub arg: u8,
    pub unit: u16,
    /// A double packet: `extra` holds the second block's four data bytes.
    pub dbl: bool,
    pub extra: [u8; 4],
}

impl MdcPacket {
    pub fn op_text(&self) -> String {
        if self.op == 0x01 {
            let w = match self.arg {
                0x80 => " (start of transmission)",
                0x00 => " (end of transmission)",
                _ => "",
            };
            format!("PTT ID{w}")
        } else {
            format!(
                "op 0x{:02X} arg 0x{:02X}{}",
                self.op,
                self.arg,
                if self.dbl { " (double packet)" } else { "" }
            )
        }
    }
}

/// CRC-16 of MDC-1200: polynomial 0x1021 reflected, start 0, final xor 0xFFFF.
pub fn mdc_crc(d: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in d {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0x8408
            } else {
                crc >> 1
            };
        }
    }
    crc ^ 0xFFFF
}

fn mdc_sync_pattern() -> u64 {
    let mut p = 0u64;
    let mut prev = 1u64;
    for i in 0..40 {
        let b = ((MDC_SYNC[i / 8] >> (7 - i % 8)) & 1) as u64;
        p = (p << 1) | (b ^ prev);
        prev = b;
    }
    p
}

fn mdc_block_bits(d7: &[u8; 7]) -> [u8; 112] {
    let mut data = [0u8; 14];
    data[..7].copy_from_slice(d7);
    let mut csr = [0u8; 7];
    for i in 0..7 {
        for j in 0..8 {
            for k in (1..7).rev() {
                csr[k] = csr[k - 1];
            }
            csr[0] = (data[i] >> j) & 1;
            data[i + 7] |= ((csr[0] + csr[2] + csr[5] + csr[6]) & 1) << j;
        }
    }
    let mut out = [0u8; 112];
    for n in 0..112 {
        out[16 * (n % 7) + n / 7] = (data[n / 8] >> (n % 8)) & 1;
    }
    out
}

fn mdc_data(b: [u8; 4]) -> [u8; 7] {
    let c = mdc_crc(&b);
    [b[0], b[1], b[2], b[3], c as u8, (c >> 8) as u8, 0]
}

/// The burst as 48 kHz audio: `lead_bytes` of 0x55 (7 on the air), the sync and the data.
pub fn mdc_encode(p: &MdcPacket, amp: f32, lead_bytes: usize) -> Vec<f32> {
    let mut bits = Vec::new();
    for _ in 0..lead_bytes {
        bits.extend((0..8).rev().map(|k| (0x55u8 >> k) & 1));
    }
    for s in MDC_SYNC {
        bits.extend((0..8).rev().map(|k| (s >> k) & 1));
    }
    bits.extend(mdc_block_bits(&mdc_data([
        p.op,
        p.arg,
        (p.unit >> 8) as u8,
        p.unit as u8,
    ])));
    if p.dbl {
        bits.extend(mdc_block_bits(&mdc_data(p.extra)));
    }
    let mut prev = 0u8;
    let hz: Vec<f64> = bits
        .iter()
        .map(|&b| {
            let f = if b != prev { 1800.0 } else { 1200.0 };
            prev = b;
            f
        })
        .collect();
    tones(hz.into_iter(), amp)
}

#[derive(Clone, Copy)]
struct MdcPhase {
    reg: u64,
    state: u8,
    got: usize,
    blk: [u8; 112],
    first: MdcPacket,
    carry: u8,
}

impl Default for MdcPhase {
    fn default() -> Self {
        MdcPhase {
            reg: 0,
            state: 0,
            got: 0,
            blk: [0; 112],
            first: MdcPacket::default(),
            carry: 1,
        }
    }
}

/// MDC-1200 decoder on 48 kHz flat discriminator audio.
pub struct MdcDecoder {
    sl: Slicer,
    ph: [MdcPhase; PHASES],
    pat: u64,
    last: Option<(MdcPacket, u64)>,
    pub crc_bad: u64,
    out: Vec<MdcPacket>,
}

impl Default for MdcDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl MdcDecoder {
    pub fn new() -> Self {
        MdcDecoder {
            sl: Slicer::new(),
            ph: [MdcPhase::default(); PHASES],
            pat: mdc_sync_pattern(),
            last: None,
            crc_bad: 0,
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.sl.reset();
        self.ph = [MdcPhase::default(); PHASES];
        self.last = None;
    }

    fn block(bits: &[u8; 112]) -> Option<[u8; 14]> {
        let mut d = [0u8; 14];
        for n in 0..112 {
            if bits[16 * (n % 7) + n / 7] != 0 {
                d[n / 8] |= 1 << (n % 8);
            }
        }
        (mdc_crc(&d[..4]) == u16::from_le_bytes([d[4], d[5]])).then_some(d)
    }

    fn emit(out: &mut Vec<MdcPacket>, last: &mut Option<(MdcPacket, u64)>, p: MdcPacket, t: u64) {
        if let Some((lp, lt)) = last
            && *lp == p
            && t.saturating_sub(*lt) < 2400
        {
            return;
        }
        *last = Some((p, t));
        out.push(p);
    }

    /// Feed audio; the packets found are returned (each burst once).
    pub fn feed(&mut self, x: &[f32]) -> Vec<MdcPacket> {
        for &v in x {
            let (ph, pat, last, out, bad) = (
                &mut self.ph,
                self.pat,
                &mut self.last,
                &mut self.out,
                &mut self.crc_bad,
            );
            self.sl.push(v, |p, xbit, t| {
                let s = &mut ph[p];
                let xbit = u8::from(xbit);
                s.reg = (s.reg << 1) | xbit as u64;
                if s.state == 0 {
                    if ((s.reg ^ pat) & MASK40).count_ones() <= 3 {
                        s.state = 1;
                        s.got = 0;
                        s.carry = 1;
                    }
                    return;
                }
                s.blk[s.got] = xbit;
                s.got += 1;
                if s.got < 112 {
                    return;
                }
                let mut bits = [0u8; 112];
                let mut prev = s.carry;
                for k in 0..112 {
                    prev ^= s.blk[k];
                    bits[k] = prev;
                }
                let d = Self::block(&bits);
                match (d, s.state) {
                    (Some(d), 1) => {
                        let pk = MdcPacket {
                            op: d[0],
                            arg: d[1],
                            unit: u16::from_be_bytes([d[2], d[3]]),
                            ..Default::default()
                        };
                        if pk.op == 0x35 || pk.op == 0x55 {
                            s.first = MdcPacket { dbl: true, ..pk };
                            s.carry = prev;
                            s.state = 2;
                            s.got = 0;
                        } else {
                            Self::emit(out, last, pk, t);
                            s.state = 0;
                            s.reg = 0;
                        }
                    }
                    (Some(d), _) => {
                        let mut pk = s.first;
                        pk.extra.copy_from_slice(&d[..4]);
                        Self::emit(out, last, pk, t);
                        s.state = 0;
                        s.reg = 0;
                    }
                    (None, st) => {
                        if st == 1 {
                            *bad += 1;
                        } else {
                            Self::emit(out, last, s.first, t);
                        }
                        s.state = 0;
                        s.reg = 0;
                    }
                }
            });
        }
        std::mem::take(&mut self.out)
    }
}

// ------------------------------------------------------------------------------------------------ FleetSync

const FS_SYNC: u16 = 0xA23E;
const FS_LEAD: usize = 4;
const FS1_BITS: usize = FS_LEAD + 64;
const FS2_BITS: usize = FS_LEAD + 4 * 64;
const FS_POLY: u16 = 0x6815;
const FS_PARITY: [u16; 8] = [
    0x4045, 0x2067, 0x1076, 0x083b, 0x0458, 0x022c, 0x0116, 0x008b,
];
const FS_REPAIR: [u16; 15] = [
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x17, 0x2e, 0x5c, 0xb8, 0x67, 0xce, 0x8b,
];

/// One FleetSync burst.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FsyncMessage {
    pub fleet: u32,
    pub unit: u32,
    pub fs2: bool,
    pub word1: u32,
    pub word2: u32,
}

impl FsyncMessage {
    pub fn text(&self) -> String {
        format!(
            "{} fleet {} unit {}",
            if self.fs2 {
                "FleetSync II"
            } else {
                "FleetSync"
            },
            self.fleet,
            self.unit
        )
    }
}

/// The block check over the two words.
pub fn fsync_crc(w1: u32, w2: u32) -> u16 {
    let (mut parity, mut sr) = (0u16, 0u16);
    for bit in 0..48 {
        let cur = if bit < 32 {
            (w1 >> (31 - bit)) & 1
        } else {
            (w2 >> (31 - (bit - 32))) & 1
        } as u16;
        parity ^= cur;
        if cur ^ ((sr >> 15) & 1) != 0 {
            sr ^= FS_POLY;
        }
        sr <<= 1;
    }
    for bit in 48..63 {
        if (w2 >> (31 - (bit - 32))) & 1 != 0 {
            parity ^= 1;
        }
    }
    sr ^= 0x0002;
    sr.wrapping_add(parity)
}

fn repair15(v: u16) -> Option<u16> {
    let mut s = 0u16;
    for (i, p) in FS_PARITY.iter().enumerate() {
        if (p & v).count_ones() & 1 != 0 {
            s |= 1 << i;
        }
    }
    if s == 0 {
        return Some(v);
    }
    FS_REPAIR
        .iter()
        .position(|&r| r == s)
        .map(|i| v ^ (1 << (14 - i)))
}

fn encode15(nib: u16) -> Option<u16> {
    for d in 0u16..128 {
        let mut par = 0u16;
        for k in 0..7 {
            if d & (1 << k) != 0 {
                par ^= FS_REPAIR[14 - k];
            }
        }
        let mut w = d;
        for i in 0..8 {
            if par & (1 << i) != 0 {
                w |= 1 << (14 - i);
            }
        }
        if repair15(w) != Some(w) {
            continue;
        }
        if (w >> 8) & 0xF == nib {
            return Some(w);
        }
    }
    None
}

fn pack(b: &[u8]) -> u32 {
    b.iter().fold(0, |v, &x| (v << 1) | (x & 1) as u32)
}

fn fields(w1: u32, w2: u32, fs2: bool) -> FsyncMessage {
    FsyncMessage {
        fleet: ((w1 >> 8) & 0xFF) + 99,
        unit: ((w1 & 0xFF) << 4) + ((w2 >> 28) & 0xF) + 999,
        fs2,
        word1: w1,
        word2: w2,
    }
}

/// Decode the bits after the sync word (68, or 260 for FleetSync II).
pub fn fsync_decode_bits(b: &[u8]) -> Option<FsyncMessage> {
    if b.len() < FS1_BITS {
        return None;
    }
    let (w1, w2) = (
        pack(&b[FS_LEAD..FS_LEAD + 32]),
        pack(&b[FS_LEAD + 32..FS_LEAD + 64]),
    );
    if fsync_crc(w1, w2) == (w2 & 0xFFFF) as u16 {
        return Some(fields(w1, w2, false));
    }
    if b.len() < FS2_BITS {
        return None;
    }
    let mut nib = [[0u32; 8]; 2];
    for blk in 0..4 {
        let p = &b[FS_LEAD + blk * 64..];
        let (bw1, bw2) = (pack(&p[..32]), pack(&p[32..64]));
        let h = [
            bw1 as u16,
            (bw1 >> 16) as u16,
            bw2 as u16,
            (bw2 >> 16) as u16,
        ];
        for k in 0..4 {
            let c = repair15(h[k])?;
            nib[blk / 2][(blk % 2) * 4 + k] = ((c >> 8) & 0xF) as u32;
        }
    }
    let a = nib[0].iter().fold(0u32, |v, &n| (v << 4) | n);
    let c = nib[1].iter().fold(0u32, |v, &n| (v << 4) | n);
    (fsync_crc(a, c) == (c & 0xFFFF) as u16).then(|| fields(a, c, true))
}

fn put(v: &mut Vec<u8>, x: u32, n: usize) {
    for i in (0..n).rev() {
        v.push(((x >> i) & 1) as u8);
    }
}

/// The bits after the sync word for a fleet and unit.
pub fn fsync_payload_bits(fleet: u32, unit: u32, fs2: bool) -> Vec<u8> {
    let f = fleet.saturating_sub(99).min(255);
    let u = unit.saturating_sub(999).min(4095);
    let w1 = (f << 8) | (u >> 4);
    let mut w2 = (u & 0xF) << 28;
    let chk = (0u32..65536)
        .find(|&c| fsync_crc(w1, w2 | c) == c as u16)
        .unwrap_or(0);
    w2 |= chk;
    let mut v = Vec::new();
    put(&mut v, 0, FS_LEAD);
    if !fs2 {
        put(&mut v, w1, 32);
        put(&mut v, w2, 32);
        return v;
    }
    for blk in 0..4 {
        let w = if blk < 2 { w1 } else { w2 };
        let sh = if blk % 2 == 1 { 0 } else { 16 };
        let mut cw = [0u16; 4];
        for (k, c) in cw.iter_mut().enumerate() {
            *c = encode15(((w >> (sh + 12 - 4 * k)) & 0xF) as u16).unwrap_or(0);
        }
        put(&mut v, ((cw[1] as u32) << 16) | cw[0] as u32, 32);
        put(&mut v, ((cw[3] as u32) << 16) | cw[2] as u32, 32);
    }
    v
}

/// The burst as 48 kHz audio: `lead_bits` alternating bits, the sync, the payload and 4 bits of mark.
pub fn fsync_encode(fleet: u32, unit: u32, fs2: bool, amp: f32, lead_bits: usize) -> Vec<f32> {
    let mut bits: Vec<u8> = (0..lead_bits)
        .map(|i| ((lead_bits - 1 - i) & 1) as u8)
        .collect();
    put(&mut bits, FS_SYNC as u32, 16);
    bits.extend(fsync_payload_bits(fleet, unit, fs2));
    bits.extend([1, 1, 1, 1]);
    tones(
        bits.into_iter()
            .map(|b| if b != 0 { 1200.0 } else { 1800.0 }),
        amp,
    )
}

#[derive(Clone, Copy)]
struct FsPhase {
    reg: u64,
    capture: bool,
    inverted: bool,
    got: usize,
    buf: [u8; FS2_BITS],
}

impl Default for FsPhase {
    fn default() -> Self {
        FsPhase {
            reg: 0,
            capture: false,
            inverted: false,
            got: 0,
            buf: [0; FS2_BITS],
        }
    }
}

/// FleetSync decoder on 48 kHz flat discriminator audio.
pub struct FsyncDecoder {
    sl: Slicer,
    ph: [FsPhase; PHASES],
    last: Option<(FsyncMessage, u64)>,
    pub crc_bad: u64,
    out: Vec<FsyncMessage>,
}

impl Default for FsyncDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FsyncDecoder {
    pub fn new() -> Self {
        FsyncDecoder {
            sl: Slicer::new(),
            ph: [FsPhase::default(); PHASES],
            last: None,
            crc_bad: 0,
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.sl.reset();
        self.ph = [FsPhase::default(); PHASES];
        self.last = None;
    }

    pub fn feed(&mut self, x: &[f32]) -> Vec<FsyncMessage> {
        const PRE: u64 = (1 << 24) - 1;
        for &v in x {
            let (ph, last, out, bad) = (
                &mut self.ph,
                &mut self.last,
                &mut self.out,
                &mut self.crc_bad,
            );
            self.sl.push(v, |p, hi, t| {
                let s = &mut ph[p];
                let bit = u8::from(!hi);
                if !s.capture {
                    s.reg = ((s.reg << 1) | bit as u64) & MASK40;
                    let pre = (s.reg >> 16) & PRE;
                    let dpre = (pre ^ 0xAAAAAA)
                        .count_ones()
                        .min((pre ^ (!0xAAAAAAu64 & PRE)).count_ones());
                    if dpre > 3 {
                        return;
                    }
                    let syn = (s.reg & 0xFFFF) as u16;
                    if (syn ^ FS_SYNC).count_ones() <= 1 {
                        s.capture = true;
                        s.inverted = false;
                        s.got = 0;
                    } else if (syn ^ !FS_SYNC).count_ones() <= 1 {
                        s.capture = true;
                        s.inverted = true;
                        s.got = 0;
                    }
                    return;
                }
                s.buf[s.got] = if s.inverted { bit ^ 1 } else { bit };
                s.got += 1;
                if s.got != FS1_BITS && s.got != FS2_BITS {
                    return;
                }
                if let Some(m) = fsync_decode_bits(&s.buf[..s.got]) {
                    s.capture = false;
                    s.reg = 0;
                    if let Some((lm, lt)) = last
                        && lm.word1 == m.word1
                        && lm.word2 == m.word2
                        && t.saturating_sub(*lt) < 1440
                    {
                        return;
                    }
                    *last = Some((m, t));
                    out.push(m);
                } else if s.got == FS2_BITS {
                    *bad += 1;
                    s.capture = false;
                    s.reg = 0;
                }
            });
        }
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mdc_roundtrip() {
        let p = MdcPacket {
            op: 1,
            arg: 0x80,
            unit: 0x1A2B,
            ..Default::default()
        };
        let mut a = vec![0f32; 1000];
        a.extend(mdc_encode(&p, 0.3, 7));
        a.extend(vec![0f32; 1000]);
        let mut d = MdcDecoder::new();
        assert_eq!(d.feed(&a), vec![p]);
        let q = MdcPacket {
            op: 0x35,
            arg: 0x89,
            unit: 0xBEEF,
            dbl: true,
            extra: [1, 2, 3, 4],
        };
        let mut a = vec![0f32; 500];
        a.extend(mdc_encode(&q, 0.3, 7));
        a.extend(vec![0f32; 1000]);
        let mut d = MdcDecoder::new();
        let mut got = Vec::new();
        for c in a.chunks(37) {
            got.extend(d.feed(c));
        }
        assert_eq!(got, vec![q]);
    }

    #[test]
    fn fsync_roundtrip() {
        for fs2 in [false, true] {
            let mut a = vec![0f32; 700];
            a.extend(fsync_encode(215, 3041, fs2, 0.3, 48));
            a.extend(vec![0f32; 1000]);
            let mut d = FsyncDecoder::new();
            let m = d.feed(&a);
            assert_eq!(m.len(), 1, "fs2 {fs2}");
            assert_eq!((m[0].fleet, m[0].unit, m[0].fs2), (215, 3041, fs2));
        }
        // one flipped bit in each FleetSync II code word is repaired
        let mut b = fsync_payload_bits(107, 1772, true);
        for blk in 0..4 {
            for j in 0..4 {
                b[FS_LEAD + blk * 64 + 16 * j + 5] ^= 1;
            }
        }
        let m = fsync_decode_bits(&b).unwrap();
        assert_eq!((m.fleet, m.unit), (107, 1772));
    }
}
