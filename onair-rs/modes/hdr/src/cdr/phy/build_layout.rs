// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn build_layout(tm: i32, sm: i32) -> Option<Layout> {
    let tp = tx_params(tm)?;
    let sp = spectrum_mode(sm)?;
    let (ni, nv, sn) = (sp.ni, tp.nv, tp.sn);
    let cols = nv * ni;
    let mut carrier = Vec::new();
    let mut sync_carrier = Vec::new();
    for &(band, upper) in &sp.half[..sp.halves] {
        carrier.extend(half_carriers(tm, sp.class_a, band, upper, false));
        sync_carrier.extend(half_carriers(tm, sp.class_a, band, upper, true));
    }
    if carrier.len() != cols || sync_carrier.len() != tp.l * ni {
        return None;
    }
    // 5.9.1: Pb(n) = exp(-j (-1)^n 2 pi m (n (n + 1) / 2) / Nzc)
    let beacon_seq = (0..sync_carrier.len() as i64)
        .map(|n| {
            let tri = (n * (n + 1) / 2) % tp.nzc;
            let ph = 2.0 * PI * tp.m as f64 * tri as f64 / tp.nzc as f64
                * if n & 1 != 0 { -1.0 } else { 1.0 };
            C::new(ph.cos() as f32, -ph.sin() as f32)
        })
        .collect();
    let mut kind = vec![ELEM_DATA; sn * cols];
    let mut si_sym = vec![-1i16; sn * cols];
    let mut si_half = vec![-1i16; sn * cols];
    let mut pilot = vec![C::new(0.0, 0.0); sn * cols];
    for a in 0..sn {
        let pc = pilot_columns(tm, a % 3);
        for t in 0..ni {
            for u in 0..2 {
                for k in 0..tp.si_per_row {
                    let e = a * cols + t * nv + tp.si_pos[u][k] - 1;
                    kind[e] = ELEM_SI;
                    si_sym[e] = ((a % tp.si_rows) * tp.si_per_row + k) as i16;
                    si_half[e] = (2 * t + u) as i16;
                }
            }
            for &b in &pc {
                let e = a * cols + t * nv + b - 1;
                if kind[e] != ELEM_DATA {
                    return None;
                }
                kind[e] = ELEM_PILOT;
            }
        }
    }
    // 5.5 / 5.6.2: the pilot symbols from the x^11 + x^9 + 1 register (initial 10100101010), QPSK with beta = sqrt 2, rows 1 to 3;
    // later rows repeat them
    {
        let init = [1u16, 0, 1, 0, 0, 1, 0, 1, 0, 1, 0];
        let mut r: u16 = init.iter().enumerate().map(|(i, &b)| b << i).sum();
        for a in 0..3.min(sn) {
            for c in 0..cols {
                let e = a * cols + c;
                if kind[e] != ELEM_PILOT {
                    continue;
                }
                let b = [((r >> 10) & 1) as u8, ((r >> 2) & 1) as u8];
                let fb = ((r >> 8) ^ (r >> 10)) & 1;
                r = ((r << 1) | fb) & 0x7FF;
                pilot[e] = map_bits(&b, QPSK, 2f32.sqrt());
            }
        }
        for a in 3..sn {
            for c in 0..cols {
                let e = a * cols + c;
                if kind[e] == ELEM_PILOT {
                    pilot[e] = pilot[(a % 3) * cols + c];
                }
            }
        }
    }
    // 5.6.3: SDIS and MSDS fill orders
    let per_sub = sn * cols;
    let mut fill_index = vec![usize::MAX; 4 * per_sub];
    let mut is_msds = vec![false; 4 * per_sub];
    let mut fill = Vec::new();
    let mut sdis_pos = Vec::new();
    for t in 0..ni {
        for q in 0..4 {
            for a in 0..sn {
                let mut seen = 0;
                for b in 0..nv {
                    let c = t * nv + b;
                    if kind[a * cols + c] != ELEM_DATA {
                        continue;
                    }
                    let pos = q * per_sub + a * cols + c;
                    let sdis = a < tp.sdis_rows || (a == tp.sdis_rows && seen < tp.sdis_valid);
                    seen += 1;
                    if sdis {
                        sdis_pos.push(pos);
                    } else {
                        fill_index[pos] = fill.len();
                        fill.push(pos);
                        is_msds[pos] = true;
                    }
                }
            }
        }
    }
    if sdis_pos.len() != tp.sdis_per_band * ni || fill.len() != tp.msds_per_band * ni {
        return None;
    }
    // 5.7: interleaving blocks B_j
    let rows_per_sub = sn - tp.sdis_rows;
    let r = interleaver(tp.msds_per_band);
    let mut msds_pos = vec![usize::MAX; fill.len()];
    for j in 1..=ni {
        let mut list = Vec::with_capacity(tp.msds_per_band);
        for rp in 1..=4 * rows_per_sub {
            let k = (rp - 1) / rows_per_sub;
            let a = tp.sdis_rows + (rp - 1) % rows_per_sub;
            let lm1 = (((j as i64 - 1) - (rp as i64 - 1) * (ni as i64 - 1)).rem_euclid(ni as i64))
                as usize;
            for b in 0..nv {
                let pos = k * per_sub + a * cols + lm1 * nv + b;
                if is_msds[pos] {
                    list.push(pos);
                }
            }
        }
        if list.len() != tp.msds_per_band || r.len() != tp.msds_per_band {
            return None;
        }
        for n in 0..tp.msds_per_band {
            msds_pos[fill_index[list[r[n]]]] = list[n];
        }
    }
    if msds_pos.contains(&usize::MAX) {
        return None;
    }
    Some(Layout {
        tm,
        sm,
        ni,
        nv,
        cols,
        sn,
        tp,
        spec: sp,
        carrier,
        sync_carrier,
        beacon_seq,
        kind,
        si_sym,
        si_half,
        pilot,
        sdis_pos,
        msds_pos,
    })
}

/// Cached; None for invalid modes.
pub fn layout_for(tm: i32, sm: i32) -> Option<Arc<Layout>> {
    static CACHE: OnceLock<Mutex<HashMap<i32, Option<Arc<Layout>>>>> = OnceLock::new();
    let key = tm * 100 + sm;
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(c) = cache.lock()
        && let Some(v) = c.get(&key)
    {
        return v.clone();
    }
    let l = build_layout(tm, sm).map(Arc::new);
    if let Ok(mut c) = cache.lock() {
        c.insert(key, l.clone());
    }
    l
}

/// 5.10 sub-frame allocation: the logical frame p and logical sub-frame q that physical sub-frame `sub` of physical frame `frame`
/// carries. alloc 1..3.
pub fn phys_to_logical(alloc: i32, frame: usize, sub: usize) -> (usize, usize) {
    match alloc {
        2 => {
            let z = (frame & 1) * 4 + sub;
            ((frame & !1) + (z & 1), z >> 1)
        }
        3 => (sub, frame),
        _ => (frame, sub),
    }
}

pub fn logical_to_phys(alloc: i32, p: usize, q: usize) -> (usize, usize) {
    for f in 0..4 {
        for s in 0..4 {
            if phys_to_logical(alloc, f, s) == (p, q) {
                return (f, s);
            }
        }
    }
    (p, q)
}

/// 5.3.1: v_n = u_R(n) for a block of nmux.
pub fn interleaver(nmux: usize) -> Arc<Vec<usize>> {
    static CACHE: OnceLock<Mutex<HashMap<usize, Arc<Vec<usize>>>>> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Ok(c) = cache.lock()
        && let Some(v) = c.get(&nmux)
    {
        return v.clone();
    }
    let mut s = 1usize;
    while s < nmux {
        s <<= 1;
    }
    let g = (s / 4).saturating_sub(1);
    let mut v = Vec::with_capacity(nmux);
    let mut p = 0usize;
    for i in 0..s {
        if i > 0 {
            p = (5 * p + g) % s;
        }
        if p < nmux {
            v.push(p);
        }
    }
    let v = Arc::new(v);
    if let Ok(mut c) = cache.lock() {
        c.insert(nmux, v.clone());
    }
    v
}

// ---------------------------------------------------------------- constellations (5.4.1)

pub(super) fn level16(s: u8, a: u8) -> f32 {
    ((1 - 2 * s as i32) * (3 - 2 * a as i32)) as f32
}
pub(super) fn level64(s: u8, a: u8, b: u8) -> f32 {
    ((1 - 2 * s as i32) * (7 - 4 * a as i32 - 2 * (a ^ b) as i32)) as f32
}
pub(super) const Q16: f32 = 0.316_227_77;
pub(super) const Q64: f32 = 0.154_303_35;

/// bits: mod_bits(m) values; beta: 1 for the data, sqrt 2 for the SI and the pilots (QPSK only).
pub fn map_bits(b: &[u8], m: usize, beta: f32) -> C {
    let g = |i: usize| b.get(i).copied().unwrap_or(0) & 1;
    match m {
        QPSK => {
            let a = beta * std::f32::consts::FRAC_1_SQRT_2;
            C::new(
                (1 - 2 * g(0) as i32) as f32 * a,
                (1 - 2 * g(1) as i32) as f32 * a,
            )
        }
        QAM16 => C::new(level16(g(0), g(2)) * Q16, level16(g(1), g(3)) * Q16),
        _ => C::new(
            level64(g(0), g(2), g(4)) * Q64,
            level64(g(1), g(3), g(5)) * Q64,
        ),
    }
}

pub(super) fn axis_llr(x: f32, nvar: f32, m: usize, beta: f32, out: &mut [f32; 3]) {
    if m == QPSK {
        let a = beta * std::f32::consts::FRAC_1_SQRT_2;
        out[0] = 4.0 * a * x / nvar;
        return;
    }
    let nb = if m == QAM16 { 2 } else { 3 };
    let mut best = [[f32::MAX; 2]; 3];
    for v in 0..(1u8 << nb) {
        let s = (v >> (nb - 1)) & 1;
        let a = (v >> (nb - 2)) & 1;
        let b = if nb == 3 { v & 1 } else { 0 };
        let lv = if nb == 2 {
            level16(s, a) * Q16
        } else {
            level64(s, a, b) * Q64
        };
        let d = (x - lv) * (x - lv);
        let bits = [s, a, b];
        for k in 0..nb {
            let e = &mut best[k][bits[k] as usize];
            *e = e.min(d);
        }
    }
    for k in 0..nb {
        out[k] = (best[k][1] - best[k][0]) / nvar;
    }
}

/// Max-log LLRs, positive favours 0. nvar: noise variance of the complex point.
pub fn demap(z: C, nvar: f32, m: usize, llr: &mut [f32], beta: f32) {
    let nvar = if nvar.is_finite() {
        nvar.max(1e-6)
    } else {
        1.0
    };
    let (re, im) = if z.re.is_finite() && z.im.is_finite() {
        (z.re, z.im)
    } else {
        (0.0, 0.0)
    };
    let mut li = [0f32; 3];
    let mut lq = [0f32; 3];
    axis_llr(re, nvar, m, beta, &mut li);
    axis_llr(im, nvar, m, beta, &mut lq);
    let nb = m.min(2) + 1;
    for k in 0..nb {
        if 2 * k + 1 < llr.len() {
            llr[2 * k] = li[k];
            llr[2 * k + 1] = lq[k];
        }
    }
}

/// 5.1 PRBS x^12 + x^11 + x^8 + x^6 + 1, initial state 100000000000, restarted at every logical frame.
pub struct Prbs(pub(super) u16);

impl Default for Prbs {
    fn default() -> Self {
        Prbs(1)
    }
}

impl Prbs {
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> u8 {
        let s = self.0;
        let out = (s >> 11) & 1;
        let fb = ((s >> 5) ^ (s >> 7) ^ (s >> 10) ^ (s >> 11)) & 1;
        self.0 = ((s << 1) | fb) & 0xFFF;
        out as u8
    }
}

/// XOR with the PRBS from its start (scrambling and descrambling).
pub fn scramble_bits(bits: &mut [u8]) {
    let mut p = Prbs::default();
    for b in bits {
        *b ^= p.next();
    }
}

// ---------------------------------------------------------------- system information (4.6)

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SysInfo {
    pub multi_freq: bool,
    pub next_freq: i32,
    pub nominal: i32,
    pub spec: i32,
    pub frame: usize,
    pub subframe: usize,
    pub alloc: i32,
    pub sdi_mod: usize,
    pub msd_mod: usize,
    pub hier: i32,
    pub uniform: bool,
    pub rate_hi: usize,
    pub rate_lo: usize,
}

impl Default for SysInfo {
    fn default() -> Self {
        SysInfo {
            multi_freq: false,
            next_freq: 511,
            nominal: 0,
            spec: 1,
            frame: 0,
            subframe: 0,
            alloc: 1,
            sdi_mod: 0,
            msd_mod: 0,
            hier: 0,
            uniform: true,
            rate_hi: 3,
            rate_lo: 0,
        }
    }
}

/// The CRC of 4.6 (Figure 5): returns b42..b47 packed, MSB = b42.
pub fn crc6(bits: &[u8]) -> u32 {
    let mut r = [1u32; 6];
    for &b in bits {
        let f = (b as u32 & 1) ^ r[5];
        r[5] = r[4] ^ f;
        r[4] = r[3];
        r[3] = r[2] ^ f;
        r[2] = r[1] ^ f;
        r[1] = r[0] ^ f;
        r[0] = f;
    }
    (r[5] << 5) | (r[4] << 4) | (r[3] << 3) | (r[2] << 2) | (r[1] << 1) | r[0]
}

pub(super) fn put_bits(b: &mut [u8], pos: usize, n: usize, v: u32) {
    for i in 0..n {
        b[pos + i] = ((v >> (n - 1 - i)) & 1) as u8;
    }
}
pub(super) fn get_bits(b: &[u8], pos: usize, n: usize) -> u32 {
    (0..n).fold(0, |a, i| (a << 1) | (b[pos + i] & 1) as u32)
}

pub fn si_to_bits(si: &SysInfo) -> [u8; SI_BITS] {
    let mut b = [0u8; SI_BITS];
    b[0] = (!si.multi_freq) as u8;
    put_bits(
        &mut b,
        1,
        9,
        if si.multi_freq {
            si.next_freq as u32
        } else {
            511
        },
    );
    put_bits(&mut b, 10, 3, si.nominal as u32);
    put_bits(&mut b, 13, 6, si.spec as u32);
    put_bits(&mut b, 19, 2, si.frame as u32);
    put_bits(&mut b, 21, 2, si.subframe as u32);
    put_bits(&mut b, 23, 2, si.alloc as u32);
    put_bits(&mut b, 25, 2, si.sdi_mod as u32);
    put_bits(&mut b, 27, 2, si.msd_mod as u32);
    put_bits(&mut b, 29, 2, si.hier as u32);
    b[31] = si.uniform as u8;
    put_bits(&mut b, 32, 2, si.rate_hi as u32);
    put_bits(
        &mut b,
        34,
        2,
        if si.hier != 0 { si.rate_lo as u32 } else { 0 },
    );
    let c = crc6(&b[..42]);
    put_bits(&mut b, 42, 6, c);
    b
}

/// None: CRC error.
pub fn si_from_bits(b: &[u8]) -> Option<SysInfo> {
    if b.len() < SI_BITS || crc6(&b[..42]) != get_bits(b, 42, 6) {
        return None;
    }
    Some(SysInfo {
        multi_freq: b[0] == 0,
        next_freq: get_bits(b, 1, 9) as i32,
        nominal: get_bits(b, 10, 3) as i32,
        spec: get_bits(b, 13, 6) as i32,
        frame: get_bits(b, 19, 2) as usize,
        subframe: get_bits(b, 21, 2) as usize,
        alloc: get_bits(b, 23, 2) as i32,
        sdi_mod: get_bits(b, 25, 2) as usize,
        msd_mod: get_bits(b, 27, 2) as usize,
        hier: get_bits(b, 29, 2) as i32,
        uniform: b[31] != 0,
        rate_hi: get_bits(b, 32, 2) as usize,
        rate_lo: get_bits(b, 34, 2) as usize,
    })
}

/// 1/4 convolutional code (5.2.1), interleaver (5.3.2) and QPSK with beta = sqrt 2: 108 symbols.
pub fn si_symbols(si: &SysInfo) -> [C; SI_SYMBOLS] {
    let bits = si_to_bits(si);
    let mut code = [0u8; SI_CODED];
    conv_encode(&bits, &mut code);
    let r = interleaver(SI_CODED);
    let v: Vec<u8> = (0..SI_CODED).map(|n| code[r[n]]).collect();
    let mut out = [C::new(0.0, 0.0); SI_SYMBOLS];
    for (i, o) in out.iter_mut().enumerate() {
        *o = map_bits(&v[2 * i..2 * i + 2], QPSK, 2f32.sqrt());
    }
    out
}

// ---------------------------------------------------------------- convolutional code (5.2.1)

pub(super) const G: [u32; 4] = [0o133, 0o171, 0o145, 0o133];

pub(super) fn conv_out(state: u32, bit: u32) -> [u8; 4] {
    // register: bit 6 = a_i, bit 5 = a_i-1 ... bit 0 = a_i-6
    let r = (bit << 6) | state;
    G.map(|g| ((r & g).count_ones() & 1) as u8)
}
