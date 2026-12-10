// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
// and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
// iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//
// Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
// the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use super::*;

// ================= builders =================
pub(super) fn enc_lcw(ft: u32, l2: u32, l3: u32) -> Bits {
    let mut seq = Bits::new();
    wr(&mut seq, bch29().encode(ft & 7), 7);
    wr(&mut seq, bch465().encode(l2 & 63) >> 1, 13); // the last bit of the 14-bit word is not sent
    wr(&mut seq, bch41().encode(l3 & 0x1fffff), 26);
    lcw_int(&seq)
}

pub(super) fn group64(d42: &[u8], off: usize, b: &Bch) -> Bits {
    let mut o = Bits::new();
    let mut e = Bits::new();
    put_block32(&mut o, rd(d42, off, 21), b);
    put_block32(&mut e, rd(d42, off + 21, 21), b);
    in_int2(&o, &e)
}

pub(super) fn fill_group() -> Bits {
    in_int2(fill_a(), fill_b())
}

/// Link control word frame: the 46 LCW bits and 312 payload bits, in RAW order.
pub fn build_lcw_frame(ft: i32, lcw2: i32, lcw3: i32, payload312: &[u8]) -> Bits {
    let mut d = enc_lcw(ft as u32, lcw2 as u32, lcw3 as u32);
    let mut p = payload312.to_vec();
    p.resize(312, 0);
    d.extend_from_slice(&p);
    swap_pairs(&d)
}

pub fn build_isy() -> Bits {
    let p: Bits = (0..312).map(|i| if i % 2 == 0 { 1 } else { 0 }).collect();
    build_lcw_frame(7, 0x11, 0x0e0, &p)
}

/// Random payload that classifies as voice.
pub fn build_voice_like(rng: &mut crate::util::Noise) -> Bits {
    let p: Bits = (0..312).map(|_| (rng.next_u32() & 1) as u8).collect();
    let l2 = (rng.next_u32() & 63) as i32;
    let l3 = (rng.next_u32() & 0x1fffff) as i32;
    build_lcw_frame(0, l2, l3, &p)
}

/// Short burst data frame (IDA): payload up to 20 bytes, counter 0..7.
pub fn build_ida(payload: &[u8], ctr: i32, cont: bool) -> Bits {
    let len = payload.len().min(20);
    let mut bs = Bits::new();
    wr(&mut bs, 0, 3);
    bs.push(cont as u8);
    bs.push(0);
    wr(&mut bs, (ctr & 7) as u32, 3);
    wr(&mut bs, 0, 3);
    wr(&mut bs, len as u32, 5);
    wr(&mut bs, 0, 1);
    wr(&mut bs, 0, 3);
    for k in 0..20 {
        wr(&mut bs, if k < len { payload[k] as u32 } else { 0 }, 8);
    }
    let mut t: Bits = bs[..20].to_vec();
    t.extend(std::iter::repeat_n(0u8, 12));
    t.extend_from_slice(&bs[20..]);
    let cs: Vec<u8> = t.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
    wr(&mut bs, crc16_ccitt_false(&cs) as u32, 16);
    wr(&mut bs, 0, 4);
    let cw: Vec<Bits> = (0..10)
        .map(|k| {
            let mut c = Bits::new();
            wr(&mut c, bch3545().encode(rd(&bs, 20 * k, 20)), 31);
            c
        })
        .collect();
    let mut payload312 = Bits::new();
    for g in 0..2 {
        let mut odd = cw[4 * g + 3].clone();
        let mut even = cw[4 * g + 2].clone();
        odd.extend_from_slice(&cw[4 * g + 1]);
        even.extend_from_slice(&cw[4 * g]);
        payload312.extend(in_int2(&odd, &even));
    }
    let mut odd = vec![0u8];
    let mut even = vec![0u8];
    odd.extend_from_slice(&cw[9]);
    even.extend_from_slice(&cw[8]);
    payload312.extend(in_int2(&odd, &even));
    build_lcw_frame(2, 0x03, 0, &payload312)
}

/// Ring alert from the raw fields (position in units of 4 km).
#[allow(clippy::too_many_arguments)]
pub fn build_ira_raw(
    sat: i32,
    beam: i32,
    x: i32,
    y: i32,
    z: i32,
    interval: i32,
    ts: i32,
    eip: i32,
    bc_subband: i32,
    pages: &[Page],
) -> Bits {
    let mut b = Bits::new();
    wr(&mut b, (sat & 127) as u32, 7);
    wr(&mut b, (beam & 63) as u32, 6);
    wr(&mut b, (x & 0xfff) as u32, 12);
    wr(&mut b, (y & 0xfff) as u32, 12);
    wr(&mut b, (z & 0xfff) as u32, 12);
    wr(&mut b, (interval & 127) as u32, 7);
    b.push((ts & 1) as u8);
    b.push((eip & 1) as u8);
    wr(&mut b, (bc_subband & 31) as u32, 5);
    let np = pages.len().min(12);
    for p in &pages[..np] {
        wr(&mut b, p.tmsi, 32);
        wr(&mut b, 0, 2);
        wr(&mut b, (p.msc_id & 31) as u32, 5);
        wr(&mut b, 0, 3);
    }
    let mut groups = np;
    if np < 12 {
        wr(&mut b, 0xffff_ffff, 32);
        wr(&mut b, 0x3ff, 10);
        groups += 1;
    }
    let mut blk: [Bits; 3] = [Bits::new(), Bits::new(), Bits::new()];
    for (i, bl) in blk.iter_mut().enumerate() {
        put_block32(bl, rd(&b, 21 * i, 21), bch1207());
    }
    let mut d = in_int3([&blk[0], &blk[1], &blk[2]]);
    for g in 0..groups {
        d.extend(group64(&b, 63 + 42 * g, bch1207()));
    }
    for _ in groups..12 {
        d.extend(fill_group());
    }
    swap_pairs(&d)
}

/// Ring alert: `lat` is the geocentric latitude (what the ring alert carries).
pub fn build_ira(sat: i32, beam: i32, lat: f64, lon: f64, alt_km: f64, tmsis: &[u32]) -> Bits {
    let r = (alt_km + 6378.0 - 23.0) / 4.0;
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let q = |v: f64| v.clamp(-2047.0, 2047.0).round() as i32;
    let pages: Vec<Page> = tmsis.iter().map(|&t| Page { tmsi: t, msc_id: 2 }).collect();
    build_ira_raw(
        sat,
        beam,
        q(r * la.cos() * lo.cos()),
        q(r * la.cos() * lo.sin()),
        q(r * la.sin()),
        48,
        1,
        0,
        7,
        &pages,
    )
}

pub fn build_ibc(sat: i32, beam: i32, unix_time: f64) -> Bits {
    let mut b = Bits::new();
    wr(&mut b, (sat & 127) as u32, 7);
    wr(&mut b, (beam & 63) as u32, 6);
    wr(&mut b, 0, 3);
    wr(&mut b, 0xffff, 16);
    wr(&mut b, 22, 5);
    wr(&mut b, 2, 3);
    wr(&mut b, 0, 2);
    wr(&mut b, 1, 6);
    wr(&mut b, 0, 4);
    wr(&mut b, lbfc_from_time(unix_time), 32);
    for _ in 0..2 {
        wr(&mut b, 7, 3);
        wr(&mut b, 0, 16);
        wr(&mut b, 0, 16);
        wr(&mut b, 0, 7);
    }
    let mut d = Bits::new();
    wr(&mut d, 0, 6);
    for g in 0..4 {
        d.extend(group64(&b, 42 * g, bch1207()));
    }
    swap_pairs(&d)
}

pub(super) fn wrap_msg(mut r: Bits, ric: i32, seq: i32, part: i32, sum_rule: bool) -> Bits {
    let nd = r.len() / 20;
    if sum_rule {
        let mut sum = 0u32;
        for i in 1..nd {
            let mut bl = vec![0u8];
            bl.extend_from_slice(&r[20 * i..20 * (i + 1)]);
            let k = i - 1;
            if k != 1 {
                sum += rd(&bl, 0, 8);
            }
            sum += rd(&bl, 8, 8);
            if k != 0 {
                sum += rd(&bl, 16, 5);
            }
        }
        let cv = (1023 - sum % 1024) % 1024;
        for i in 0..10 {
            r[37 + i] = ((cv >> i) & 1) as u8;
        }
    }
    let total = 1 + nd + 1;
    let trailers = if total & 1 != 0 { 2 } else { 1 };
    let total = 1 + nd + trailers;
    let mut blocks = Bits::new();
    wr(&mut blocks, 0, 1);
    wr(&mut blocks, 0, 4);
    wr(&mut blocks, (1 + (seq + part).rem_euclid(14)) as u32, 4);
    wr(&mut blocks, ((ric ^ seq).rem_euclid(48)) as u32, 6);
    wr(&mut blocks, ((total / 2) & 15) as u32, 4);
    wr(&mut blocks, 0, 2);
    for i in 0..nd {
        blocks.push(0);
        blocks.extend_from_slice(&r[20 * i..20 * (i + 1)]);
    }
    for _ in 0..trailers {
        blocks.extend(std::iter::repeat_n(1u8, 21));
    }
    let mut d = hdr_msg().clone();
    let mut g = 0;
    while g * 42 < blocks.len() {
        d.extend(group64(&blocks, 42 * g, bch1897()));
        g += 1;
    }
    swap_pairs(&d)
}

pub(super) fn msg_head(ric: i32, seq: i32, fmt: i32) -> Bits {
    let mut r = Bits::new();
    let rr = (ric as u32) & 0x3fffff;
    for i in 0..22 {
        r.push(((rr >> i) & 1) as u8);
    }
    wr(&mut r, fmt as u32, 5);
    wr(&mut r, (seq & 63) as u32, 6);
    wr(&mut r, 0, 4);
    wr(&mut r, 0, 6);
    r
}

pub(super) fn build_msg_bits(
    ric: i32,
    seq: i32,
    part: i32,
    parts: i32,
    text: &[u8],
    csum7: i32,
) -> Bits {
    let mut r = msg_head(ric, seq, 5);
    wr(&mut r, 0, 4);
    if parts > 1 {
        r.push(1);
        wr(&mut r, 2, 4);
        wr(&mut r, (part & 3) as u32, 2);
        wr(&mut r, ((parts - 1) & 3) as u32, 2);
    } else {
        r.push(0);
    }
    r.push(0);
    wr(&mut r, (csum7 & 127) as u32, 7);
    for &c in text {
        wr(&mut r, (c & 127) as u32, 7);
    }
    let pad = (20 - r.len() % 20) % 20;
    for _ in 0..pad / 7 {
        wr(&mut r, 3, 7);
    }
    r.extend(std::iter::repeat_n(1, pad % 7));
    wrap_msg(r, ric, seq, part, true)
}

/// Numeric pager message (format 3, BCD).
pub fn build_msg_bcd(ric: i32, seq: i32, digits: &str) -> Bits {
    let mut r = msg_head(ric, seq, 3);
    r.push(0);
    for c in digits.bytes() {
        wr(
            &mut r,
            if c.is_ascii_digit() {
                (c - b'0') as u32
            } else {
                0
            },
            4,
        );
    }
    let pad = (20 - r.len() % 20) % 20;
    for _ in 0..pad / 4 {
        wr(&mut r, 0xc, 4);
    }
    r.extend(std::iter::repeat_n(1, pad % 4));
    wrap_msg(r, ric, seq, 0, false)
}

/// All parts of one pager message (at most 3 parts), in the order to send them.
pub fn build_msg_parts(ric: i32, seq: i32, text0: &str) -> Vec<Bits> {
    let text: Vec<u8> = text0
        .bytes()
        .take(177)
        .map(|c| if c > 126 { b'?' } else { c })
        .collect();
    let cs = msg_checksum7(&text);
    if text.len() <= 60 {
        return vec![build_msg_bits(ric, seq, 0, 1, &text, cs)];
    }
    let n = text.len().div_ceil(59);
    (0..n)
        .map(|i| {
            let e = ((i + 1) * 59).min(text.len());
            build_msg_bits(ric, seq, i as i32, n as i32, &text[i * 59..e], cs)
        })
        .collect()
}
