// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Layer {
    pub const fn new(segments: u8, modulation: u8, rate: u8, ti: u8) -> Layer {
        Layer {
            segments,
            modulation,
            rate,
            ti,
        }
    }
    pub fn used(&self) -> bool {
        self.segments > 0
    }
    pub(super) fn same(&self, o: &Layer) -> bool {
        self.segments == o.segments
            && (self.segments == 0
                || (self.modulation == o.modulation && self.rate == o.rate && self.ti == o.ti))
    }
}

impl Params {
    pub fn total_segments(&self) -> usize {
        self.layer.iter().map(|l| l.segments as usize).sum()
    }

    /// Same signal layout (mode, guard, partial, layers).
    pub fn same(&self, o: &Params) -> bool {
        self.mode == o.mode
            && self.guard == o.guard
            && self.partial == o.partial
            && (0..3).all(|i| self.layer[i].same(&o.layer[i]))
    }

    pub fn check(&self) -> Result<(), &'static str> {
        if !(1..=3).contains(&self.mode) {
            return Err("mode must be 1, 2 or 3");
        }
        if self.guard > 3 {
            return Err("guard interval");
        }
        let mut n = 0;
        for l in &self.layer {
            if l.segments as usize > SEGMENTS {
                return Err("segments per layer");
            }
            if !l.used() {
                continue;
            }
            if l.modulation > 3 || l.rate > 4 || l.ti > 3 {
                return Err("layer parameters");
            }
            n += l.segments as usize;
        }
        if !(1..=SEGMENTS).contains(&n) {
            return Err("the layers must use between 1 and 13 segments");
        }
        if !matches!(self.tsb, 0 | 1 | 3) {
            return Err("ISDB-TSB has one or three segments");
        }
        if self.tsb != 0 && n != self.tsb as usize {
            return Err("the layers must fill the ISDB-TSB band");
        }
        let u = |i: usize| self.layer[i].used();
        if (!u(0) && (u(1) || u(2))) || (!u(1) && u(2)) {
            return Err("unused layer before a used one");
        }
        if self.partial && self.layer[0].segments != 1 {
            return Err("partial reception needs layer A with one segment");
        }
        if segment_layout(self).is_none() {
            return Err("differential segments must come before the synchronous ones");
        }
        Ok(())
    }

    pub fn valid(&self) -> bool {
        self.check().is_ok()
    }
}

/// The segments' layers and groups; None for an impossible configuration.
pub fn segment_layout(p: &Params) -> Option<[SegmentInfo; SEGMENTS]> {
    let mut info = [SegmentInfo::default(); SEGMENTS];
    let mut s = 0;
    let mut saw_sync = false;
    for li in 0..3 {
        for _ in 0..p.layer[li].segments {
            if s >= SEGMENTS {
                return None;
            }
            info[s].layer = Some(li);
            info[s].diff = p.layer[li].modulation == DQPSK;
            if s == 0 && p.partial {
                info[s].partial = true;
                info[s].group = 0;
                s += 1;
                continue;
            }
            if info[s].diff && saw_sync {
                return None;
            }
            if !info[s].diff {
                saw_sync = true;
            }
            info[s].group = if info[s].diff { 1 } else { 2 };
            s += 1;
        }
    }
    let mut cnt = [0; 3];
    let mut idx = [0; 3];
    for i in info.iter() {
        if i.layer.is_some() {
            cnt[i.group] += 1;
        }
    }
    for i in info.iter_mut() {
        if i.layer.is_some() {
            i.index = idx[i.group];
            idx[i.group] += 1;
            i.group_size = cnt[i.group];
        }
    }
    Some(info)
}

/// Roles of the carriers of segment `seg` in symbol `sym` (carriers_per_segment entries).
pub fn segment_roles(mode: u8, seg: usize, diff: bool, sym: usize, roles: &mut [u8]) {
    let col = position_of_segment(seg);
    roles.fill(ROLE_DATA);
    if roles.is_empty() {
        return;
    }
    if diff {
        roles[0] = ROLE_CP;
        match mode {
            1 => {
                mark(roles, &t::DIFF_AC11, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC21, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC1, col, ROLE_TMCC);
            }
            2 => {
                mark(roles, &t::DIFF_AC12, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC22, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC2, col, ROLE_TMCC);
            }
            _ => {
                mark(roles, &t::DIFF_AC13, col, ROLE_AC1);
                mark(roles, &t::DIFF_AC23, col, ROLE_AC2);
                mark(roles, &t::DIFF_TMCC3, col, ROLE_TMCC);
            }
        }
    } else {
        let ph = 3 * (sym % 4);
        let n = roles.len();
        let mut i = ph;
        while i < n {
            roles[i] = ROLE_SP;
            i += 12;
        }
        match mode {
            1 => {
                mark(roles, &t::SYNC_AC11, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC1, col, ROLE_TMCC);
            }
            2 => {
                mark(roles, &t::SYNC_AC12, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC2, col, ROLE_TMCC);
            }
            _ => {
                mark(roles, &t::SYNC_AC13, col, ROLE_AC1);
                mark(roles, &t::SYNC_TMCC3, col, ROLE_TMCC);
            }
        }
    }
}

/// The pilot sequence W_i of segment `seg` (one bit per carrier of the segment).
pub fn prbs_w(mode: u8, seg: usize) -> &'static [u8] {
    static CACHE: OnceLock<Vec<Vec<Vec<u8>>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| {
        (1..=3u8)
            .map(|m| {
                let init = match m {
                    1 => &t::PRBS_INIT1,
                    2 => &t::PRBS_INIT2,
                    _ => &t::PRBS_INIT3,
                };
                (0..SEGMENTS)
                    .map(|s| {
                        let s0 = &init[position_of_segment(s)];
                        let mut r = [0u8; 11];
                        r.copy_from_slice(s0);
                        let cps = carriers_per_segment(m);
                        let mut v = vec![0u8; cps];
                        for x in v.iter_mut() {
                            *x = r[10];
                            let fb = r[8] ^ r[10];
                            for k in (1..11).rev() {
                                r[k] = r[k - 1];
                            }
                            r[0] = fb;
                        }
                        v
                    })
                    .collect()
            })
            .collect()
    });
    &c[mode.clamp(1, 3) as usize - 1][seg.min(SEGMENTS - 1)]
}

pub fn tmcc_pack(t: &Tmcc) -> [u8; TMCC_INFO_BITS] {
    let mut b = [0u8; TMCC_INFO_BITS];
    let mut p = 0;
    put(&mut b, &mut p, t.sys_id as u32, 2);
    put(&mut b, &mut p, t.switching as u32, 4);
    put(&mut b, &mut p, t.emergency as u32, 1);
    put(&mut b, &mut p, t.partial as u32, 1);
    for l in &t.cur {
        put(&mut b, &mut p, l.modulation as u32, 3);
        put(&mut b, &mut p, l.rate as u32, 3);
        put(&mut b, &mut p, l.ti as u32, 3);
        put(&mut b, &mut p, l.segments as u32, 4);
    }
    put(&mut b, &mut p, t.next_partial as u32, 1);
    for l in &t.next {
        put(&mut b, &mut p, l.modulation as u32, 3);
        put(&mut b, &mut p, l.rate as u32, 3);
        put(&mut b, &mut p, l.ti as u32, 3);
        put(&mut b, &mut p, l.segments as u32, 4);
    }
    put(&mut b, &mut p, 7, 3);
    put(&mut b, &mut p, 0xFFF, 12);
    b
}

pub fn tmcc_unpack(b: &[u8]) -> Tmcc {
    let mut p = 0;
    let mut t = Tmcc {
        sys_id: get(b, &mut p, 2) as u8,
        switching: get(b, &mut p, 4) as u8,
        emergency: get(b, &mut p, 1) != 0,
        partial: get(b, &mut p, 1) != 0,
        ..Tmcc::default()
    };
    for i in 0..3 {
        t.cur[i] = LayerInfo {
            modulation: get(b, &mut p, 3) as u8,
            rate: get(b, &mut p, 3) as u8,
            ti: get(b, &mut p, 3) as u8,
            segments: get(b, &mut p, 4) as u8,
        };
    }
    t.next_partial = get(b, &mut p, 1) != 0;
    for i in 0..3 {
        t.next[i] = LayerInfo {
            modulation: get(b, &mut p, 3) as u8,
            rate: get(b, &mut p, 3) as u8,
            ti: get(b, &mut p, 3) as u8,
            segments: get(b, &mut p, 4) as u8,
        };
    }
    t
}

/// Syndrome contribution of bit j (0 = B20 .. 183 = B203): x^(183 - j) mod g.
pub(super) fn unit_syndromes() -> &'static [u128; 184] {
    static T: OnceLock<[u128; 184]> = OnceLock::new();
    T.get_or_init(|| {
        let g = gen_low();
        let mut tab = [0u128; 184];
        let mut cur = 1u128;
        for e in 0..184 {
            tab[183 - e] = cur;
            let top = (cur >> 81) & 1 != 0;
            cur = (cur << 1) & MASK82;
            if top {
                cur ^= g;
            }
        }
        tab
    })
}

/// Corrects a received word with the reliabilities (larger = more reliable): up to four flips among the 18 least
/// reliable bits, found by meeting in the middle. True when the word is (now) a code word.
pub fn tmcc_correct(bits: &mut [u8; 184], rel: &[f32; 184]) -> bool {
    let s = syndrome(bits);
    if s == 0 {
        return true;
    }
    let t = unit_syndromes();
    const N: usize = 18;
    let mut idx: Vec<usize> = (0..184).collect();
    idx.sort_by(|&a, &b| {
        rel[a]
            .partial_cmp(&rel[b])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    // all sets of at most two of the N positions with their syndromes
    let mut subs: Vec<(u128, i8, i8)> = Vec::with_capacity(1 + N + N * (N - 1) / 2);
    subs.push((0, -1, -1));
    for i in 0..N {
        subs.push((t[idx[i]], i as i8, -1));
    }
    for i in 0..N {
        for j in i + 1..N {
            subs.push((t[idx[i]] ^ t[idx[j]], i as i8, j as i8));
        }
    }
    let mut map: std::collections::HashMap<u128, usize> =
        std::collections::HashMap::with_capacity(subs.len() * 2);
    for (k, sub) in subs.iter().enumerate() {
        map.entry(sub.0).or_insert(k);
    }
    let count = |x: &(u128, i8, i8)| (x.1 >= 0) as usize + (x.2 >= 0) as usize;
    let mut best: Option<(usize, usize, usize)> = None;
    for (bi, b) in subs.iter().enumerate() {
        if let Some(&ai) = map.get(&(s ^ b.0)) {
            let a = &subs[ai];
            let overlap = (a.1 >= 0 && (a.1 == b.1 || a.1 == b.2))
                || (a.2 >= 0 && (a.2 == b.1 || a.2 == b.2));
            let n = count(a) + count(b);
            if !overlap && n > 0 && best.is_none_or(|x| n < x.0) {
                best = Some((n, ai, bi));
            }
        }
    }
    let Some((_, ai, bi)) = best else {
        return false;
    };
    for k in [subs[bi].1, subs[bi].2, subs[ai].1, subs[ai].2] {
        if k >= 0 {
            bits[idx[k as usize]] ^= 1;
        }
    }
    true
}

/// The 204 bits B0..B203 of a frame.
pub fn tmcc_frame_bits(
    info: &[u8; TMCC_INFO_BITS],
    even: bool,
    diff: bool,
) -> [u8; SYMBOLS_PER_FRAME] {
    let mut b = [0u8; SYMBOLS_PER_FRAME];
    for i in 0..16 {
        b[1 + i] = if even {
            TMCC_SYNC0[i]
        } else {
            TMCC_SYNC0[i] ^ 1
        };
    }
    for x in b[17..20].iter_mut() {
        *x = diff as u8;
    }
    b[20..122].copy_from_slice(info);
    b[122..].copy_from_slice(&tmcc_parity(info));
    b
}

/// The layer parameters of a TMCC word put into `p` (mode, guard, width and tsb kept). A one-segment receiver takes
/// the partial-reception layer A out of a wider signal.
pub fn params_from_tmcc(t: &Tmcc, p: &Params) -> Option<Params> {
    let mut q = *p;
    for i in 0..3 {
        q.layer[i] = from_layer_info(&t.cur[i])?;
    }
    q.partial = t.partial;
    if q.tsb != 0 && q.total_segments() != q.tsb as usize {
        if q.tsb != 1 || !q.partial || q.layer[0].segments != 1 {
            return None;
        }
        q.layer[1] = Layer::default();
        q.layer[2] = Layer::default();
    }
    if !q.valid() {
        return None;
    }
    Some(q)
}

#[inline]
pub(super) fn demap_axis(m: u8, x: f32, inv: f32, llr: &mut [f32], o: usize, stride: usize) {
    match m {
        QAM16 => {
            let n = 1.0 / 10f32.sqrt();
            let u = x / n;
            let dpos = sq(u - 1.0).min(sq(u - 3.0));
            let dneg = sq(u + 1.0).min(sq(u + 3.0));
            let a = u.abs();
            llr[o] = (dneg - dpos) * 0.1 * inv;
            llr[o + stride] = (sq(a - 1.0) - sq(a - 3.0)) * 0.1 * inv;
        }
        QAM64 => {
            let n = 1.0 / 42f32.sqrt();
            let u = x / n;
            let a = u.abs();
            let lvl = |v: f32| {
                let v = v * 0.5;
                let v = if !(v >= 0.0) { 0.0 } else { v.min(3.0) };
                2.0 * (v as i32) as f32 + 1.0
            };
            let dpos = sq(u - lvl(u));
            let dneg = sq(u + lvl(-u));
            let d0b = sq(a - 5.0).min(sq(a - 7.0));
            let d1b = sq(a - 1.0).min(sq(a - 3.0));
            let d0c = sq(a - 1.0).min(sq(a - 7.0));
            let d1c = sq(a - 3.0).min(sq(a - 5.0));
            let n2 = 1.0 / 42.0;
            llr[o] = (dneg - dpos) * n2 * inv;
            llr[o + stride] = (d1b - d0b) * n2 * inv;
            llr[o + 2 * stride] = (d1c - d0c) * n2 * inv;
        }
        _ => {
            llr[o] = 4.0 * std::f32::consts::FRAC_1_SQRT_2 * x * inv;
        }
    }
}

/// Max-log bit LLRs (> 0: bit 0) of cells with noise variances `n0`, `bits_per_cell` values per cell, b0 first.
pub fn demap_cells(m: u8, z: &[Complex32], n0: &[f32], llr: &mut [f32]) {
    let bpc = bits_per_cell(m);
    for (c, (zz, nn)) in z.iter().zip(n0.iter()).enumerate() {
        let inv = 1.0 / nn.max(1e-12);
        let o = c * bpc;
        if o + bpc > llr.len() {
            break;
        }
        let (re, im) = if zz.re.is_finite() && zz.im.is_finite() {
            (zz.re, zz.im)
        } else {
            (0.0, 0.0)
        };
        demap_axis(m, re, inv, llr, o, 2);
        demap_axis(m, im, inv, llr, o + 1, 2);
    }
}
