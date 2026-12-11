// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
// and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
// iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//
// Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
// the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use super::*;

pub(super) fn decode_ida(d: &[u8], f: &mut Frame) {
    f.ftype = FrameType::Ida;
    f.type_name = "IDA".into();
    let off = 46;
    if d.len() < off + 312 {
        return;
    }
    let mut desc: Vec<Bits> = Vec::new();
    for g in 0..2 {
        let (o, e) = de_int2(&d[off + 124 * g..], 124);
        let mut all = o;
        all.extend_from_slice(&e);
        let b: Vec<Bits> = (0..4).map(|k| all[31 * k..31 * (k + 1)].to_vec()).collect();
        desc.push(b[3].clone());
        desc.push(b[1].clone());
        desc.push(b[2].clone());
        desc.push(b[0].clone());
    }
    {
        let (o, e) = de_int2(&d[off + 248..], 64);
        desc.push(e[1..].to_vec());
        desc.push(o[1..].to_vec());
    }
    let mut bs = Bits::new();
    for b in &desc {
        let mut cw = rd(b, 0, 31);
        let e = bch3545().repair(&mut cw, 31);
        if e < 0 {
            break;
        }
        f.corrected += e;
        wr(&mut bs, cw >> 11, 20);
    }
    if bs.len() < 200 {
        return;
    }
    let len = rd(&bs, 11, 5) as i32;
    f.ida_cont = bs[3] != 0;
    f.ida_ctr = rd(&bs, 5, 3) as i32;
    f.ida_len = len;
    let zeros = rd(&bs, 17, 3) == 0 && rd(&bs, 196, 4) == 0;
    let da: Vec<u8> = (0..20).map(|k| rd(&bs, 20 + 8 * k, 8) as u8).collect();
    if len > 0 {
        let mut t: Bits = bs[..20].to_vec();
        t.extend(std::iter::repeat_n(0u8, 12));
        t.extend_from_slice(&bs[20..196]);
        let cs: Vec<u8> = t.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
        f.crc_ok = crc16_ccitt_false(&cs) == 0;
    }
    f.hex = crate::util::hex(&da[..(len.min(20)) as usize]);
    f.ok = zeros && f.crc_ok;
}

pub(super) fn decode_lw(d: &[u8], f: &mut Frame) {
    let l = read_lcw(d);
    f.lcw_ft = l.ft;
    f.lcw2 = l.l2 as i32;
    f.lcw3 = l.l3 as i64;
    f.corrected = l.err.max(0);
    f.ok = l.ok;
    let full = d.len() >= 46 + 312;
    match l.ft {
        0 | 1 => {
            if !full {
                f.ftype = FrameType::Unknown;
                f.type_name = format!("U{}", l.ft);
                f.ok = false;
                return;
            }
            let pr = payload_bytes(d, 46, 39, true);
            if crc24ip(&pr) == 0 {
                f.ftype = FrameType::Iip;
                f.type_name = "IIP".into();
                f.crc_ok = true;
                f.hex = crate::util::hex(&pr[..35]);
                f.ok = true;
            } else if l.ft == 0 {
                f.ftype = FrameType::Voice;
                f.type_name = "VOC".into();
                let pf = payload_bytes(d, 46, 39, false);
                if rs6_ok(d, 46) {
                    f.type_name = "VO6".into();
                } else if rs8_ok(&pf) {
                    f.type_name = "VOD".into();
                } else {
                    let sum: u32 = pf.iter().map(|&x| x as u32).sum();
                    if pf[35] == 0 && pf[36] == 0 && pf[37] == 0 && (sum & 255) == 0 {
                        f.type_name = "VOZ".into();
                    }
                }
                f.vtype = f.type_name.clone();
            } else {
                f.ftype = FrameType::Iiu;
                f.type_name = "IIU".into();
                f.hex = crate::util::hex(&payload_bytes(d, 46, 39, false));
            }
        }
        2 => {
            f.ok = false;
            decode_ida(d, f);
            f.lcw_ft = 2;
        }
        7 => {
            f.ftype = FrameType::Isy;
            f.type_name = "ISY".into();
            let n = d.len() - 46;
            let errs = (0..n)
                .filter(|&i| d[46 + i] != if i & 1 != 0 { 0 } else { 1 })
                .count();
            let sym = errs.div_ceil(2) as i32;
            f.corrected = sym;
            f.ok = l.ok && sym == 0 && n >= 2;
        }
        _ => {
            f.ftype = FrameType::Unknown;
            f.type_name = format!("U{}", l.ft);
            if full {
                f.hex = crate::util::hex(&payload_bytes(d, 46, 39, false));
            }
        }
    }
}

// ---- soft repair of the 32-bit BCH blocks ----
pub(super) fn block_positions(d: &[u8], k: Kind) -> Vec<Vec<usize>> {
    let idx: Vec<usize> = (0..d.len()).collect();
    let mut blk: Vec<Vec<usize>> = Vec::new();
    let p0 = match k {
        Kind::Ra => {
            if d.len() < 96 {
                return Vec::new();
            }
            blk.extend(de_int3(&idx, 96));
            96
        }
        Kind::Bc => 6,
        Kind::Ms => 32,
        _ => return Vec::new(),
    };
    let mut p = p0;
    while p + 64 <= d.len() && (k != Kind::Bc || p < 262) {
        let (o, e) = de_int2(&idx[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    let bits_of = |ps: &[usize]| -> Bits { ps.iter().map(|&q| d[q]).collect() };
    if k != Kind::Bc {
        let keep = if k == Kind::Ra { 5 } else { 3 };
        while blk.len() >= keep
            && is_fill(&bits_of(&blk[blk.len() - 2]), &bits_of(&blk[blk.len() - 1]))
        {
            blk.pop();
            blk.pop();
        }
    }
    blk
}

/// Chase search over one failing block: the 5 least reliable of its 32 bits in every combination; the candidate with the
/// smallest reliability sum wins, and only if every bit it changes is among the 7 least reliable of the block.
pub(super) fn chase_block(
    d: &mut [u8],
    rel: &[f32],
    ps: &[usize],
    bch: &Bch,
    changed: &mut i32,
) -> bool {
    let mut ord: Vec<usize> = (0..32).collect();
    ord.sort_by(|&a, &b| {
        rel[ps[a]]
            .partial_cmp(&rel[ps[b]])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut weak = [false; 32];
    for &o in &ord[..7] {
        weak[o] = true;
    }
    let mut orig = 0u32;
    for &p in ps.iter().take(32) {
        orig = (orig << 1) | (d[p] & 1) as u32;
    }
    let mut best_w = f32::MAX;
    let mut best = 0u32;
    let mut found = false;
    for t in 0u32..32 {
        let mut w = orig;
        for (j, &o) in ord.iter().take(5).enumerate() {
            if (t >> j) & 1 != 0 {
                w ^= 1 << (31 - o);
            }
        }
        let mut cw = w >> 1;
        if block32(&mut cw, (w & 1) as u8, bch) < 0 {
            continue;
        }
        let full = (cw << 1) | (cw.count_ones() & 1);
        let diff = full ^ orig;
        let mut ok = true;
        let mut wsum = 0.0;
        for i in 0..32 {
            if (diff >> (31 - i)) & 1 != 0 {
                if !weak[i] {
                    ok = false;
                    break;
                }
                wsum += rel[ps[i]];
            }
        }
        if ok && wsum < best_w {
            best_w = wsum;
            best = full;
            found = true;
        }
    }
    if !found {
        return false;
    }
    for (i, &p) in ps.iter().take(32).enumerate() {
        let v = ((best >> (31 - i)) & 1) as u8;
        if v != (d[p] & 1) {
            *changed += 1;
        }
        d[p] = v;
    }
    true
}

pub(super) fn soft_repair(d: &mut [u8], rel: &[f32], k: Kind) -> i32 {
    let blk = block_positions(d, k);
    if blk.len() < 3 {
        return -1;
    }
    let bch = if k == Kind::Ms { bch1897() } else { bch1207() };
    let mut bad = Vec::new();
    for (i, b) in blk.iter().enumerate() {
        let mut w = 0u32;
        for &q in b {
            w = (w << 1) | (d[q] & 1) as u32;
        }
        let mut cw = w >> 1;
        if block32(&mut cw, (w & 1) as u8, bch) < 0 {
            bad.push(i);
        }
    }
    if bad.is_empty() || bad.len() > 1 || blk.len() - bad.len() < 3 {
        return -1;
    }
    let mut changed = 0;
    for &i in &bad {
        if !chase_block(d, rel, &blk[i], bch, &mut changed) {
            return -1;
        }
    }
    changed
}

pub(super) fn decode_hard(b: &BurstBits, k_out: &mut Kind) -> Frame {
    let mut f = Frame::new();
    f.uplink = !b.downlink;
    let d = swap_pairs(&b.bits);
    if d.len() < 64 {
        f.type_name = "short".into();
        return f;
    }
    let mut ec = 0;
    let k = classify(&d, f.uplink, &mut ec);
    *k_out = k;
    match k {
        Kind::Ms => {
            decode_ms(&d, &mut f);
            if f.ftype == FrameType::Ims {
                f.corrected += ec;
            }
        }
        Kind::Tl => {
            f.ftype = FrameType::Itl;
            f.type_name = "ITL".into();
            f.ok = d.len() >= 96 + 768;
            f.corrected = ec;
        }
        Kind::Bc => decode_bc(&d, &mut f, b.ref_unix, ec > 0),
        Kind::Lw => decode_lw(&d, &mut f),
        Kind::Ra => decode_ra(&d, &mut f, ec > 0),
        Kind::Aq => {
            f.type_name = "IAQ".into();
        }
        Kind::None => f.type_name = "unknown".into(),
    }
    f
}

/// Classify and decode one burst.
pub fn decode_burst(b: &BurstBits) -> Frame {
    let mut k = Kind::None;
    let f = decode_hard(b, &mut k);
    if f.ok || !b.downlink || b.rel.len() != b.bits.len() || b.bits.len() < 96 {
        return f;
    }
    if k != Kind::None && k != Kind::Ra && k != Kind::Bc && k != Kind::Ms {
        return f;
    }
    let rel = swap_pairs(&b.rel);
    let d0 = swap_pairs(&b.bits);
    for t in [Kind::Ra, Kind::Bc, Kind::Ms] {
        if k != Kind::None && t != k {
            continue;
        }
        if t == Kind::Ms && bit_diff(&d0, 0, hdr_msg()) != 0 {
            continue;
        }
        let mut d = d0.clone();
        let ch = soft_repair(&mut d, &rel, t);
        if ch < 0 {
            continue;
        }
        let mut g = Frame::new();
        match t {
            Kind::Ra => decode_ra(&d, &mut g, true),
            Kind::Bc => decode_bc(&d, &mut g, b.ref_unix, true),
            _ => decode_ms(&d, &mut g),
        }
        if g.ok {
            g.corrected += ch;
            return g;
        }
    }
    f
}

pub(super) fn join_msg(fmt: i32, parts: &[String], have: &[bool]) -> (String, bool) {
    let mut t = String::new();
    let mut all = true;
    for (p, h) in parts.iter().zip(have) {
        if *h {
            t += p;
        } else {
            all = false;
            t += "[missing]";
        }
    }
    let pad = if fmt == 5 { '\u{3}' } else { 'c' };
    while t.ends_with(pad) {
        t.pop();
    }
    (t, all)
}

impl MsgAssembler {
    pub fn reset(&mut self) {
        self.buf.clear();
    }
    /// Gives up on messages older than 2000 s (as the toolkit does) and returns them as incomplete.
    pub fn expire(&mut self, t: f64) -> Vec<PagerMessage> {
        let mut out = Vec::new();
        self.buf.retain(|_, m| {
            if m.time + 2000.0 <= t {
                if !m.sent {
                    let (text, _) = join_msg(m.fmt, &m.parts, &m.have);
                    out.push(PagerMessage {
                        ric: m.ric,
                        seq: m.seq,
                        text: printable(text.as_bytes()),
                        complete: false,
                        fmt: m.fmt,
                        time_sec: m.time,
                    });
                }
                false
            } else {
                true
            }
        });
        out
    }
    pub fn feed(&mut self, f: &Frame, t: f64) -> Vec<PagerMessage> {
        let mut out = self.expire(t);
        if f.ftype != FrameType::Msg
            || !f.ok
            || (f.msg_fmt != 5 && f.msg_fmt != 3)
            || f.blocks < 1
            || f.block < 0
            || f.block >= f.blocks
        {
            return out;
        }
        let key = (f.ric, f.msg_seq, f.msg_fmt);
        if let Some(m) = self.buf.get(&key)
            && m.csum != f.msg_checksum
            && (t - m.time > 600.0 || f.block as usize >= m.parts.len())
        {
            self.buf.remove(&key);
        }
        if !self.buf.contains_key(&key) {
            if self.buf.len() >= 256 {
                // bounded: drop the oldest
                if let Some(old) = self
                    .buf
                    .iter()
                    .min_by(|a, b| {
                        a.1.time
                            .partial_cmp(&b.1.time)
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|(k, _)| *k)
                {
                    self.buf.remove(&old);
                }
            }
            self.buf.insert(
                key,
                PendingMsg {
                    ric: f.ric,
                    seq: f.msg_seq,
                    fmt: f.msg_fmt,
                    csum: f.msg_checksum,
                    time: t,
                    parts: vec![String::new(); f.blocks as usize],
                    have: vec![false; f.blocks as usize],
                    sent: false,
                },
            );
        }
        let Some(m) = self.buf.get_mut(&key) else {
            return out;
        };
        if (f.block as usize) < m.parts.len() {
            m.parts[f.block as usize] = f.msg_raw.clone();
            m.have[f.block as usize] = true;
        }
        let (text, all) = join_msg(m.fmt, &m.parts, &m.have);
        if all && !m.sent {
            let good = if m.fmt == 5 {
                msg_checksum7(text.as_bytes()) == m.csum
            } else {
                !text.is_empty() && text.bytes().all(|c| c.is_ascii_digit())
            };
            if good {
                m.sent = true;
                out.push(PagerMessage {
                    ric: m.ric,
                    seq: m.seq,
                    text: printable(text.as_bytes()),
                    complete: true,
                    fmt: m.fmt,
                    time_sec: t,
                });
            }
        }
        out
    }
}
