// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
// and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
// iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//
// Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
// the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use super::*;

pub(super) fn ecc_blocks(blocks: &[Bits], bch: &Bch) -> Ecc {
    let mut r = Ecc {
        data: Vec::new(),
        fixed: 0,
        cut: false,
    };
    for b in blocks {
        let mut cw = rd(b, 0, 31);
        let e = block32(&mut cw, b[31], bch);
        if e < 0 {
            r.cut = true;
            break;
        }
        r.fixed += e;
        wr(&mut r.data, cw >> 10, 21);
    }
    r
}

pub(super) fn is_fill(a: &[u8], b: &[u8]) -> bool {
    bit_diff(a, 0, fill_a()) <= 2 && bit_diff(b, 0, fill_b()) <= 2
}

pub(super) fn printable(s: &[u8]) -> String {
    s.iter()
        .map(|&c| {
            if c == b'\n' || (32..127).contains(&c) {
                c as char
            } else {
                '?'
            }
        })
        .collect()
}

// ---- IRA ----
pub(super) fn decode_ra(d: &[u8], f: &mut Frame, guessed: bool) {
    f.ftype = FrameType::Ira;
    f.type_name = "IRA".into();
    if d.len() < 96 {
        return;
    }
    let mut blk: Vec<Bits> = de_int3(d, 96).into_iter().collect();
    let mut p = 96;
    while p + 64 <= d.len() {
        let (o, e) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    while blk.len() >= 5 && is_fill(&blk[blk.len() - 2], &blk[blk.len() - 1]) {
        blk.pop();
        blk.pop();
    }
    let ec = ecc_blocks(&blk, bch1207());
    f.corrected = ec.fixed;
    let _ = ec.cut;
    if ec.data.len() < 63 {
        return;
    }
    let b = &ec.data;
    f.sat_id = rd(b, 0, 7) as i32;
    f.beam_id = rd(b, 7, 6) as i32;
    let mut pos = [0i32; 3];
    for (i, p) in pos.iter_mut().enumerate() {
        *p = rd(b, 13 + 12 * i, 12) as i32;
        if *p >= 2048 {
            *p -= 4096;
        }
    }
    let (x, y, z) = (pos[0] as f64, pos[1] as f64, pos[2] as f64);
    f.has_position = true;
    f.lat = z.atan2((x * x + y * y).sqrt()).to_degrees();
    f.lon = y.atan2(x).to_degrees();
    f.alt_km = (x * x + y * y + z * z).sqrt() * 4.0 - 6378.0 + 23.0;
    let pages = (b.len() - 63) / 42;
    for i in 0..pages {
        let s = 63 + 42 * i;
        if b[s..s + 42].iter().all(|&v| v == 1) {
            break;
        }
        f.tmsis.push(rd(b, s, 32));
    }
    f.paged = f.tmsis.len() as i32;
    f.ok = true;
    // a frame that matched only after corrections must look like a ring alert: interval 48, a position near the Earth
    if guessed {
        let r = (x * x + y * y + z * z).sqrt() * 4.0;
        if rd(b, 49, 7) != 48 || !(6300.0..=8200.0).contains(&r) {
            f.ok = false;
        }
    }
}

// ---- IBC ----
pub(super) fn decode_bc(d: &[u8], f: &mut Frame, rf: f64, guessed: bool) {
    f.ftype = FrameType::Ibc;
    f.type_name = "IBC".into();
    let mut h = rd(d, 0, 6);
    let e = bch29().repair(&mut h, 6);
    if e < 0 {
        return;
    }
    let bc_type = h >> 4;
    let mut blk = Vec::new();
    let mut p = 6;
    while p + 64 <= d.len() && p < 262 {
        let (o, ev) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(ev);
        p += 64;
    }
    let ec = ecc_blocks(&blk, bch1207());
    f.corrected = ec.fixed + e;
    if ec.data.len() < 84 {
        return;
    }
    let b = &ec.data;
    f.ok = true;
    if bc_type != 0 {
        return;
    }
    f.sat_id = rd(b, 0, 7) as i32;
    f.beam_id = rd(b, 7, 6) as i32;
    if guessed && (f.beam_id > 47 || rd(b, 42, 6) > 2) {
        f.ok = false;
    }
    if rd(b, 42, 6) == 1 {
        let t = rd(b, 52, 32);
        f.lbfc = t as i64;
        f.has_time = true;
        f.unix_time = time_from_lbfc(t, rf);
    }
}

// ---- pager (IMS / MSG) ----
pub(super) fn decode_ms(d: &[u8], f: &mut Frame) {
    f.ftype = FrameType::Ims;
    f.type_name = "IMS".into();
    let mut blk = Vec::new();
    let mut p = 32;
    while p + 64 <= d.len() {
        let (o, e) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    while blk.len() >= 3 && is_fill(&blk[blk.len() - 2], &blk[blk.len() - 1]) {
        blk.pop();
        blk.pop();
    }
    if blk.is_empty() {
        return;
    }
    let ec = ecc_blocks(&blk, bch1897());
    f.corrected = ec.fixed;
    if ec.data.is_empty() {
        return;
    }
    let mut b21: Vec<Bits> = ec.data.chunks_exact(21).map(|c| c.to_vec()).collect();
    if b21.is_empty() {
        return;
    }
    let h = b21[0].clone();
    let acq = h[0] != 0;
    if rd(&h, 1, 4) != 0 {
        return;
    }
    let bch_blocks = rd(&h, 15, 4) as usize;
    if bch_blocks < 2 || bch_blocks * 2 > b21.len() {
        return;
    }
    b21.truncate(bch_blocks * 2);
    b21.remove(0);
    if acq {
        if b21.len() < 2 {
            return;
        }
        let n = if b21.len() >= 4 { 4 } else { 2 };
        b21.drain(0..n);
    }
    for _ in 0..2 {
        match b21.last() {
            Some(l) if l[0] != 0 => {
                if l.contains(&0) {
                    return;
                }
                b21.pop();
            }
            _ => break,
        }
    }
    f.ok = true;
    if b21.len() < 3 {
        return;
    }
    let mut rest = Bits::new();
    for x in &b21 {
        rest.extend_from_slice(&x[1..]);
    }
    if rest.len() <= 27 {
        f.ok = false;
        return;
    }
    let ric_rev = rd(&rest, 0, 22);
    let mut ric = 0u32;
    for i in 0..22 {
        ric |= ((ric_rev >> i) & 1) << (21 - i);
    }
    let fmt = rd(&rest, 22, 5) as i32;
    if rest.len() - 27 <= 16 {
        f.ok = false;
        return;
    }
    let seq = rd(&rest, 27, 6) as i32;
    if rd(&rest, 33, 4) != 0 {
        f.ok = false;
        return;
    }
    f.ric = ric as i32;
    f.msg_seq = seq;
    f.msg_fmt = fmt;
    {
        // 10-bit packet checksum over the blocks after the first (msg_checksum)
        let bl = &b21[1..];
        let mut v = 0u32;
        for i in 0..3 {
            v |= (bl[0][18 + i] as u32) << i;
        }
        for i in 0..7 {
            v |= (bl[1][1 + i] as u32) << (3 + i);
        }
        let mut sum = 0u32;
        for (i, x) in bl.iter().enumerate() {
            if i != 1 {
                sum += rd(x, 0, 8);
            }
            sum += rd(x, 8, 8);
            if i != 0 {
                sum += rd(x, 16, 5);
            }
        }
        f.crc_ok = (v + sum) % 1024 == 1023;
    }
    let data = &rest[43..];
    if data.len() < 5 {
        f.ok = false;
        return;
    }
    if fmt == 5 {
        let mut o = 5usize;
        let (mut ctr, mut ctr_max) = (0, 0);
        if data[4] != 0 {
            let lfl = rd(data, 5, 4) as usize;
            if lfl == 0 || lfl > 2 || data.len() < 9 + 2 * lfl {
                f.ok = false;
                return;
            }
            ctr = rd(data, 9, lfl) as i32;
            ctr_max = rd(data, 9 + lfl, lfl) as i32;
            o = 9 + 2 * lfl;
        }
        if data.len() < o + 8 || data[o] != 0 {
            f.ok = false;
            return;
        }
        f.msg_checksum = rd(data, o + 1, 7) as i32;
        o += 8;
        let mut raw = Vec::new();
        let mut etx = false;
        let mut i = o;
        while i + 7 <= data.len() {
            let c = rd(data, i, 7) as u8;
            if c == 3 {
                etx = true;
            } else if etx {
                f.ok = false;
            }
            raw.push(c);
            i += 7;
        }
        let mut txt = raw.clone();
        while txt.last() == Some(&3) {
            txt.pop();
        }
        f.msg_text = printable(&txt);
        f.msg_raw = raw.iter().map(|&c| c as char).collect();
        f.block = ctr;
        f.blocks = ctr_max + 1;
        let msgdata = &data[o..];
        let bytes: Vec<u8> = msgdata.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
        f.hex = crate::util::hex(&bytes) + ".";
        for &bit in &msgdata[bytes.len() * 8..] {
            f.hex.push((b'0' + bit) as char);
        }
    } else if fmt == 3 {
        let mut digits = String::new();
        let mut k = 1;
        while k + 4 <= data.len() {
            digits.push(b"0123456789abcdef"[rd(data, k, 4) as usize] as char);
            k += 4;
        }
        f.msg_raw = digits.clone();
        while digits.ends_with('c') {
            digits.pop();
        }
        f.msg_text = digits;
        f.block = 0;
        f.blocks = 1;
        f.msg_checksum = -1;
    } else {
        return;
    }
    f.ftype = FrameType::Msg;
    f.type_name = if fmt == 5 { "MSG" } else { "MS3" }.into();
    if fmt == 5 {
        f.ok = f.ok && f.crc_ok;
    }
}

// ---- link control word frames ----
pub(super) fn payload_bytes(d: &[u8], off: usize, nbytes: usize, reversed: bool) -> Vec<u8> {
    (0..nbytes)
        .map(|k| {
            let x = rd(d, off + 8 * k, 8) as u8;
            if reversed { x.reverse_bits() } else { x }
        })
        .collect()
}

pub(super) fn make_gf(bits: i32, prim: i32) -> Gf {
    let n = (1 << bits) - 1;
    let mut ex = vec![0; 2 * n as usize];
    let mut lg = vec![0; n as usize + 1];
    let mut x = 1;
    for i in 0..n {
        ex[i as usize] = x;
        lg[x as usize] = i;
        x <<= 1;
        if x > n {
            x ^= prim;
        }
    }
    for i in n..2 * n {
        ex[i as usize] = ex[(i - n) as usize];
    }
    Gf { bits, ex, lg }
}

pub(super) fn rs_parity(g: &Gf, msg: &[i32], nsym: usize, fcr: i32) -> Vec<i32> {
    let n = (1 << g.bits) - 1;
    let mul = |a: i32, b: i32| {
        if a != 0 && b != 0 {
            g.ex[(g.lg[a as usize] + g.lg[b as usize]) as usize]
        } else {
            0
        }
    };
    let mut gpoly = vec![1];
    for i in 0..nsym as i32 {
        let r = g.ex[((fcr + i) % n) as usize];
        let mut t = vec![0; gpoly.len() + 1];
        for j in 0..gpoly.len() {
            t[j] ^= gpoly[j];
            t[j + 1] ^= mul(gpoly[j], r);
        }
        gpoly = t;
    }
    let mut rem = vec![0; nsym];
    for &m in msg {
        let fb = m ^ rem[0];
        for j in 0..nsym - 1 {
            rem[j] = rem[j + 1] ^ mul(fb, gpoly[j + 1]);
        }
        rem[nsym - 1] = mul(fb, gpoly[nsym]);
    }
    rem
}

pub(super) fn rs8_ok(pf: &[u8]) -> bool {
    static G: OnceLock<Gf> = OnceLock::new();
    let g = G.get_or_init(|| make_gf(8, 0x11d));
    if pf.len() < 39 {
        return false;
    }
    let m: Vec<i32> = pf[..31].iter().map(|&x| x as i32).collect();
    let par = rs_parity(g, &m, 16, 0);
    (0..8).all(|i| par[i] == pf[31 + i] as i32)
}

pub(super) fn rs6_ok(d: &[u8], off: usize) -> bool {
    static G: OnceLock<Gf> = OnceLock::new();
    let g = G.get_or_init(|| make_gf(6, 0x43));
    if d.len() < off + 312 {
        return false;
    }
    let sy: Vec<i32> = (0..52).map(|i| rd(d, off + 6 * i, 6) as i32).collect();
    let par = rs_parity(g, &sy[..42], 10, 54);
    (0..10).all(|i| par[i] == sy[42 + i])
}
