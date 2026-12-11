// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! dPMR mode 1 air interface helpers (a port of `dpmr_proto.cpp`): sync words, colour code symbols, CRCs, the Hamming
//! (12,8) block code with block interleaving and PN9, and the header, CCH, end and data block layouts. The field layout of
//! the header, CCH and end blocks follows the C++ app, which wrote it from public descriptions of ETSI TS 102 490. The sync
//! words, the scrambler, the Hamming code and the colour code are those of DSDcc's dPMR decoder; the C++ app's own differed
//! and decoded nothing off the air (the header frames of the Signal Identification Wiki's dPMR recording decode with these).

pub const FRAME_SYM: usize = 192;
pub const FS_LONG: usize = 24;
pub const FS_SHORT: usize = 12;
pub const CC_SYM: usize = 12;

pub const HDR_COMM: i32 = 0;
pub const HDR_STATUS: i32 = 5;
pub const VOICE: i32 = 0;
pub const DATA1: i32 = 2;
pub const DATA2: i32 = 3;
pub const PACKET: i32 = 4;
pub const VOICE_DATA: i32 = 5;

const fn sync<const N: usize>(v: u64) -> [f32; N] {
    let mut s = [0f32; N];
    let mut i = 0;
    while i < N {
        let d = (v >> (2 * (N - 1 - i))) & 3;
        s[i] = match d {
            1 => 3.0,
            0 => 1.0,
            2 => -1.0,
            _ => -3.0,
        };
        i += 1;
    }
    s
}

pub const FS1: [f32; 24] = sync::<24>(0x57FF5F75D577);
pub const FS4: [f32; 24] = sync::<24>(0xFD55F5DF7FDD);
pub const FS2: [f32; 12] = sync::<12>(0x5FF77D);
pub const FS3: [f32; 12] = sync::<12>(0x7DDFF5);

/// The parity bits of each data bit of the (12,8) Hamming code (as DSDcc's `Hamming_12_8`; checked on an off-air header).
const SYN: [u8; 8] = [0xE, 0x7, 0xA, 0x5, 0xB, 0xC, 0x6, 0x3];

pub fn dibit_sym(d: u8) -> f32 {
    match d {
        1 => 3.0,
        0 => 1.0,
        2 => -1.0,
        _ => -3.0,
    }
}

/// The colour code field: 12 symbols of one bit each, a 1 sent as -3 and a 0 as +3, the first symbol the most
/// significant bit (as DSDcc reads it; an off-air header frame has the same form).
pub fn cc_symbols(cc: i32) -> [f32; CC_SYM] {
    let mut o = [0f32; CC_SYM];
    for (i, v) in o.iter_mut().enumerate() {
        *v = if (cc >> (CC_SYM - 1 - i)) & 1 == 1 {
            -3.0
        } else {
            3.0
        };
    }
    o
}

/// The colour code of 12 normalised symbols and a score (1 for a clean code).
pub fn cc_decode(v: &[f32]) -> (i32, f32) {
    let mut cc = 0;
    let mut sc = 0.0;
    for (i, x) in v.iter().take(CC_SYM).enumerate() {
        if *x < 0.0 {
            cc |= 1 << (CC_SYM - 1 - i);
        }
        sc += (x.abs() / 3.0).min(1.0);
    }
    (cc, sc / CC_SYM as f32)
}

fn crc_gen(b: &[u8], deg: u32, poly: u32, init: u32) -> u32 {
    let top = 1u32 << (deg - 1);
    let mask = (1u32 << deg) - 1;
    let mut r = init;
    for &x in b {
        let f = ((r & top) != 0) != (x != 0);
        r = (r << 1) & mask;
        if f {
            r ^= poly;
        }
    }
    r
}
pub fn crc8(b: &[u8]) -> u32 {
    crc_gen(b, 8, 0x07, 0)
}
pub fn crc7(b: &[u8]) -> u32 {
    crc_gen(b, 7, 0x09, 0)
}
pub fn crc16(b: &[u8]) -> u32 {
    crc_gen(b, 16, 0x1021, 0xFFFF)
}

pub fn ham_encode(d: &[u8]) -> [u8; 12] {
    let mut c = [0u8; 12];
    let mut p = 0u8;
    for i in 0..8 {
        c[i] = d[i] & 1;
        if c[i] != 0 {
            p ^= SYN[i];
        }
    }
    for i in 0..4 {
        c[8 + i] = (p >> (3 - i)) & 1;
    }
    c
}

/// The scrambling sequence of the header, CCH, end and data blocks (not of the voice): DSDcc's dPMR `LFSRGenerator`,
/// a 10-bit register of ones that is shifted before each output bit, the feedback the XOR of the new bits 0 and 4.
pub fn pn9(n: usize) -> Vec<u8> {
    let mut s = 0x3FFu32;
    (0..n)
        .map(|_| {
            s >>= 1;
            let o = s & 1;
            s = (s & 0x1FF) | ((((s >> 4) & 1) ^ o) << 9);
            o as u8
        })
        .collect()
}

pub fn block_encode(info: &[u8], nw: usize) -> Vec<u8> {
    let pn = pn9(12 * nw);
    let mut air = vec![0u8; 12 * nw];
    for w in 0..nw {
        let c = ham_encode(&info[8 * w..8 * w + 8]);
        for k in 0..12 {
            air[k * nw + w] = c[k];
        }
    }
    for (a, p) in air.iter_mut().zip(&pn) {
        *a ^= p;
    }
    air
}

fn codewords() -> &'static [u16; 256] {
    use std::sync::OnceLock;
    static T: OnceLock<[u16; 256]> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = [0u16; 256];
        for (v, o) in t.iter_mut().enumerate() {
            let d: Vec<u8> = (0..8).map(|i| ((v >> (7 - i)) & 1) as u8).collect();
            *o = ham_encode(&d)
                .iter()
                .fold(0u16, |a, &b| (a << 1) | u16::from(b));
        }
        t
    })
}

/// Soft decision decode (`soft` in air order, > 0 a 1, before descrambling): maximum likelihood per word. Returns the bits
/// corrected, or None when a word is more than two bits from the hard decisions.
pub fn block_decode_soft(soft: &[f32], nw: usize, info: &mut [u8]) -> Option<u32> {
    if soft.len() < 12 * nw || info.len() < 8 * nw {
        return None;
    }
    let tab = codewords();
    let pn = pn9(12 * nw);
    let mut fixed = 0;
    let mut bad = false;
    for w in 0..nw {
        let mut s = [0f32; 12];
        let mut hard = 0u16;
        for k in 0..12 {
            let v = soft[k * nw + w];
            s[k] = if pn[k * nw + w] != 0 { -v } else { v };
            hard = (hard << 1) | u16::from(s[k] > 0.0);
        }
        let mut best = 0usize;
        let mut bm = f32::NEG_INFINITY;
        for (v, &c) in tab.iter().enumerate() {
            let mut m = 0.0;
            for k in 0..12 {
                m += if (c >> (11 - k)) & 1 == 1 {
                    s[k]
                } else {
                    -s[k]
                };
            }
            if m > bm {
                bm = m;
                best = v;
            }
        }
        let dist = (tab[best] ^ hard).count_ones();
        if dist > 2 {
            bad = true;
        } else {
            fixed += dist;
        }
        for i in 0..8 {
            info[8 * w + i] = ((best >> (7 - i)) & 1) as u8;
        }
    }
    (!bad).then_some(fixed)
}

fn put(b: &mut [u8], p: &mut usize, v: u32, n: usize) {
    for i in (0..n).rev() {
        b[*p] = ((v >> i) & 1) as u8;
        *p += 1;
    }
}
fn get(b: &[u8], p: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | u32::from(b[*p] & 1);
        *p += 1;
    }
    v
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub typ: i32,
    pub called: u32,
    pub own: u32,
    pub comm_mode: i32,
    pub call_type: i32,
    pub emergency: bool,
    pub extra: i32,
}

pub fn header_bits(h: &Header) -> [u8; 80] {
    let mut b = [0u8; 80];
    let mut p = 0;
    put(&mut b, &mut p, h.typ as u32, 4);
    put(&mut b, &mut p, h.called & 0xFFFFFF, 24);
    put(&mut b, &mut p, h.own & 0xFFFFFF, 24);
    put(&mut b, &mut p, h.comm_mode as u32, 3);
    put(&mut b, &mut p, h.call_type as u32, 2);
    put(&mut b, &mut p, u32::from(h.emergency), 1);
    put(&mut b, &mut p, h.extra as u32 & 0xFF, 8);
    put(&mut b, &mut p, 0, 6);
    let c = crc8(&b[..72]);
    put(&mut b, &mut p, c, 8);
    b
}

pub fn header_parse(b: &[u8]) -> Option<Header> {
    let mut p = 72;
    if get(b, &mut p, 8) != crc8(&b[..72]) {
        return None;
    }
    p = 0;
    let h = Header {
        typ: get(b, &mut p, 4) as i32,
        called: get(b, &mut p, 24),
        own: get(b, &mut p, 24),
        comm_mode: get(b, &mut p, 3) as i32,
        call_type: get(b, &mut p, 2) as i32,
        emergency: get(b, &mut p, 1) != 0,
        extra: get(b, &mut p, 8) as i32,
    };
    (h.typ <= HDR_STATUS && h.comm_mode <= VOICE_DATA && h.call_type <= 2).then_some(h)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Cch {
    pub frame: i32,
    pub id_part: i32,
    pub comm_mode: i32,
    pub version: i32,
    pub call_type: i32,
    pub emergency: bool,
    pub slow_data: u32,
}

pub fn cch_bits(c: &Cch) -> [u8; 48] {
    let mut b = [0u8; 48];
    let mut p = 0;
    put(&mut b, &mut p, c.frame as u32, 2);
    put(&mut b, &mut p, c.id_part as u32, 12);
    put(&mut b, &mut p, c.comm_mode as u32, 3);
    put(&mut b, &mut p, c.version as u32, 2);
    put(&mut b, &mut p, c.call_type as u32, 2);
    put(&mut b, &mut p, u32::from(c.emergency), 1);
    put(&mut b, &mut p, 0, 1);
    put(&mut b, &mut p, c.slow_data & 0x3FFFF, 18);
    let k = crc7(&b[..41]);
    put(&mut b, &mut p, k, 7);
    b
}

pub fn cch_parse(b: &[u8]) -> Option<Cch> {
    let mut p = 41;
    if get(b, &mut p, 7) != crc7(&b[..41]) {
        return None;
    }
    p = 0;
    let c = Cch {
        frame: get(b, &mut p, 2) as i32,
        id_part: get(b, &mut p, 12) as i32,
        comm_mode: get(b, &mut p, 3) as i32,
        version: get(b, &mut p, 2) as i32,
        call_type: get(b, &mut p, 2) as i32,
        emergency: get(b, &mut p, 1) != 0,
        slow_data: {
            get(b, &mut p, 1);
            get(b, &mut p, 18)
        },
    };
    (c.comm_mode <= VOICE_DATA).then_some(c)
}

pub fn end_bits(own: u32) -> [u8; 48] {
    let mut b = [0u8; 48];
    let mut p = 0;
    put(&mut b, &mut p, 0, 2);
    put(&mut b, &mut p, own & 0xFFFFFF, 24);
    put(&mut b, &mut p, 0, 15);
    let k = crc7(&b[..41]);
    put(&mut b, &mut p, k, 7);
    b
}

/// The sender of an end frame.
pub fn end_parse(b: &[u8]) -> Option<u32> {
    let mut p = 41;
    if get(b, &mut p, 7) != crc7(&b[..41]) {
        return None;
    }
    p = 2;
    Some(get(b, &mut p, 24))
}

pub fn data_bits(block: i32, t: &[u8]) -> [u8; 192] {
    let mut b = [0u8; 192];
    let mut p = 0;
    put(&mut b, &mut p, block as u32 & 0xFF, 8);
    for i in 0..21 {
        put(&mut b, &mut p, u32::from(t.get(i).copied().unwrap_or(0)), 8);
    }
    let k = crc16(&b[..176]);
    put(&mut b, &mut p, k, 16);
    b
}

pub fn data_parse(b: &[u8]) -> Option<(i32, String)> {
    let mut p = 176;
    if get(b, &mut p, 16) != crc16(&b[..176]) {
        return None;
    }
    p = 0;
    let blk = get(b, &mut p, 8) as i32;
    let mut t = String::new();
    for _ in 0..21 {
        let c = get(b, &mut p, 8) as u8;
        if c != 0 {
            t.push(if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            });
        }
    }
    Some((blk, t))
}

pub fn hdr_type_name(t: i32) -> &'static str {
    [
        "call",
        "connection request",
        "unconnect",
        "acknowledge",
        "system request",
        "status",
    ]
    .get(t as usize)
    .copied()
    .unwrap_or("?")
}
pub fn comm_mode_name(m: i32) -> &'static str {
    [
        "voice",
        "voice + slow data",
        "data type 1",
        "data type 2",
        "packet data",
        "voice + data",
    ]
    .get(m as usize)
    .copied()
    .unwrap_or("?")
}
pub fn call_type_name(t: i32) -> &'static str {
    match t {
        0 => "individual",
        1 => "group",
        2 => "all call",
        _ => "?",
    }
}
pub fn id_text(id: i64) -> String {
    if id < 0 {
        "?".into()
    } else if id == 0xFFFFFF {
        "ALL".into()
    } else {
        format!("{id:08}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn blocks_roundtrip() {
        let h = Header {
            typ: 0,
            called: 200,
            own: 1001,
            comm_mode: 0,
            call_type: 1,
            emergency: true,
            extra: 3,
        };
        let info = header_bits(&h);
        let air = block_encode(&info, 10);
        let mut soft: Vec<f32> = air
            .iter()
            .map(|&b| if b == 1 { 1.0 } else { -1.0 })
            .collect();
        soft[5] = -soft[5];
        soft[77] = -soft[77];
        let mut out = [0u8; 80];
        assert_eq!(block_decode_soft(&soft, 10, &mut out), Some(2));
        assert_eq!(header_parse(&out), Some(h));
        assert_eq!(
            FS4.iter().zip(&FS1).filter(|(a, b)| **a == -**b).count(),
            24
        );
    }

    /// Bits of a word, MSB first, as soft values (a 1 positive).
    fn soft_of(w: u128, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| {
                if (w >> (n - 1 - i)) & 1 == 1 {
                    1.0
                } else {
                    -1.0
                }
            })
            .collect()
    }

    /// Fields of a header frame and a payload frame of the Signal Identification Wiki's dPMR recording (DPMR.zip), as
    /// dibits; they decode only with the sync words, scrambler, Hamming code and colour code of this file.
    #[test]
    fn off_air_frames() {
        let mut info = [0u8; 80];
        assert!(
            block_decode_soft(
                &soft_of(0xc9dc48e6cb6571973c3952f87a6f80, 120),
                10,
                &mut info
            )
            .is_some()
        );
        let h = header_parse(&info).expect("header CRC");
        assert_eq!(
            (h.typ, h.comm_mode, h.own, h.called),
            (HDR_COMM, VOICE, 0x57FFFF, 0x57FFFF)
        );
        let mut cch = [0u8; 48];
        assert!(block_decode_soft(&soft_of(0xbe87ee743268ffdbff, 72), 6, &mut cch).is_some());
        let c = cch_parse(&cch).expect("CCH CRC");
        assert_eq!((c.frame, c.id_part, c.comm_mode), (0, 0x57F, VOICE));
        let dib = |w: u64, n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| dibit_sym(((w >> (2 * (n - 1 - i))) & 3) as u8))
                .collect()
        };
        assert_eq!(dib(0x5ff77d, 12), FS2.to_vec());
        let (cc, score) = cc_decode(&dib(0x57dd75, 12));
        assert_eq!((cc, score), (420, 1.0));
        assert_eq!(cc_symbols(420).to_vec(), dib(0x57dd75, 12));
    }
}
