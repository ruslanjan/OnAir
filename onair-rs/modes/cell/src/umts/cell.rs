// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS / WCDMA downlink cell search (3GPP TS 25.213): primary and secondary synchronisation channels and the CPICH at
//! 3.84 Mchip/s, from a block at 7.68 Msps. For every cell heard: its primary scrambling code, the code group, level
//! and Ec/Io, the frame timing and the frequency offset; the P-CCPCH is decoded for the operator (MIB), core network
//! (SIB 1) and cell identity (SIB 3). Code tables: TS 25.213 clauses 5.1.2, 5.2.3 and table 4.

use super::bch::{BchInfo, BchParser, bch_decode, bch_encode, make_mib, make_sib3};
use super::ssc::SEQ;
use onair_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub const CHIP_RATE: f64 = 3.84e6;
pub const CHIPS_PER_SLOT: usize = 2560;
pub const CHIPS_PER_FRAME: usize = 38400;

const A: [i8; 16] = [1, 1, 1, 1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1];
const Z: [i8; 16] = [1, 1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1, -1];
const PSC_SEQ: [i8; 16] = [1, 1, 1, -1, -1, 1, -1, -1, 1, 1, 1, -1, 1, -1, 1, 1];

static PSC: LazyLock<[f32; 256]> = LazyLock::new(|| {
    let mut o = [0f32; 256];
    for i in 0..16 {
        for k in 0..16 {
            o[i * 16 + k] = (PSC_SEQ[i] * A[k]) as f32;
        }
    }
    o
});

static SSC: LazyLock<Vec<[f32; 256]>> = LazyLock::new(|| {
    let b: Vec<i8> = (0..16).map(|i| if i < 8 { A[i] } else { -A[i] }).collect();
    (0..16)
        .map(|k| {
            let m = 16 * k;
            let mut v = [0f32; 256];
            for (i, x) in v.iter_mut().enumerate() {
                let h = if (i & m).count_ones() & 1 != 0 { -1 } else { 1 };
                *x = (h * Z[i >> 4] * b[i & 15]) as f32;
            }
            v
        })
        .collect()
});

struct Gold {
    x: Vec<u8>,
    y: Vec<u8>,
}

static GOLD: LazyLock<Gold> = LazyLock::new(|| {
    let l = 262_143 + 131_072 + 38_400 + 1;
    let mut x = vec![0u8; l];
    let mut y = vec![0u8; l];
    x[0] = 1;
    y[..18].iter_mut().for_each(|v| *v = 1);
    for i in 0..l - 18 {
        x[i + 18] = x[i + 7] ^ x[i];
        y[i + 18] = y[i + 10] ^ y[i + 7] ^ y[i + 5] ^ y[i];
    }
    Gold { x, y }
});

/// The downlink scrambling code n, one frame of chips (+-1 +-j).
pub fn scramble(n: usize) -> Vec<Complex32> {
    let g = &*GOLD;
    const NN: usize = 262_143;
    (0..CHIPS_PER_FRAME)
        .map(|i| {
            let zi = g.x[(i + n) % NN] ^ g.y[i];
            let ii = (i + 131_072) % NN;
            let zq = g.x[(ii + n) % NN] ^ g.y[ii];
            Complex32::new(
                if zi != 0 { -1.0 } else { 1.0 },
                if zq != 0 { -1.0 } else { 1.0 },
            )
        })
        .collect()
}

/// One cell found in a block.
#[derive(Clone, Debug, Default)]
pub struct UmtsCell {
    pub psc: usize,
    pub group: usize,
    pub frame_offset: usize,
    pub cfo_hz: f64,
    pub ec_io_db: f64,
    pub rscp_dbfs: f64,
    pub info: BchInfo,
    pub bch_blocks: usize,
}

#[derive(Clone, Copy, Default)]
struct Strongest {
    ok: bool,
    pos: usize,
    phase: usize,
    cfo: f64,
}

#[derive(Clone, Copy)]
struct Pk {
    pos: usize,
    phase: usize,
    m: f64,
    cfo: f64,
}

/// e^{-j w n} for n = 0.. len, built exactly per call.
fn derot(w: f64, start: f64, len: usize) -> Vec<Complex32> {
    (0..len)
        .map(|i| {
            let p = start + w * i as f64;
            Complex32::new(p.cos() as f32, -(p.sin() as f32))
        })
        .collect()
}

fn search_block(
    x2: &[Complex32],
    max_cfo: f64,
    max_cells: usize,
    st: Option<&mut Strongest>,
) -> Vec<UmtsCell> {
    let mut found = Vec::new();
    let n = x2.len() / 2;
    if n < CHIPS_PER_FRAME * 2 {
        return found;
    }
    let c: Vec<Complex32> = (0..n).map(|i| x2[2 * i]).collect();
    let ptot = c.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
    if ptot <= 0.0 || !ptot.is_finite() {
        return found;
    }
    let p = &*PSC;
    let bins = ((max_cfo / 2500.0).ceil() as i32).max(1);
    let nb = (2 * bins + 1) as usize;
    let bin_rot: Vec<Vec<Complex32>> = (-bins..=bins)
        .map(|d| derot(2.0 * PI * d as f64 * 2500.0 * 16.0 / CHIP_RATE, 0.0, 16))
        .collect();
    let mut peaks: Vec<Pk> = Vec::new();
    for phase in 0..2 {
        let ch: Vec<Complex32> = (0..n).map(|i| x2[2 * i + phase]).collect();
        let mut bin_p = vec![0f64; CHIPS_PER_SLOT * nb];
        let mut cnt = vec![0u32; CHIPS_PER_SLOT];
        let lim = n - 256;
        let mut sub = [Complex32::new(0.0, 0.0); 16];
        let mut s = 0;
        while s + 256 <= lim {
            for (b, sb) in sub.iter_mut().enumerate() {
                let mut acc = Complex32::new(0.0, 0.0);
                let o = s + b * 16;
                for k in 0..16 {
                    acc += ch[o + k] * p[b * 16 + k];
                }
                *sb = acc;
            }
            let slot = s % CHIPS_PER_SLOT;
            for (d, rot) in bin_rot.iter().enumerate() {
                let mut acc = Complex32::new(0.0, 0.0);
                for b in 0..16 {
                    acc += sub[b] * rot[b];
                }
                bin_p[slot * nb + d] += acc.norm_sqr() as f64;
            }
            cnt[slot] += 1;
            s += 1;
        }
        let mut pwr = vec![0f64; CHIPS_PER_SLOT];
        let mut frq = vec![0f64; CHIPS_PER_SLOT];
        for i in 0..CHIPS_PER_SLOT {
            let (mut bm, mut bd) = (-1.0, 0);
            for d in 0..nb {
                if bin_p[i * nb + d] > bm {
                    bm = bin_p[i * nb + d];
                    bd = d;
                }
            }
            pwr[i] = if cnt[i] > 0 { bm / cnt[i] as f64 } else { bm };
            frq[i] = (bd as i32 - bins) as f64 * 2500.0;
        }
        let floor = pwr.iter().sum::<f64>() / CHIPS_PER_SLOT as f64;
        let mut order: Vec<usize> = (0..CHIPS_PER_SLOT).collect();
        order.sort_by(|&a, &b| {
            pwr[b]
                .partial_cmp(&pwr[a])
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        for &o in order.iter().take(40) {
            if pwr[o] < floor * 2.5 {
                break;
            }
            let near = peaks.iter().any(|q| {
                let d = q.pos.abs_diff(o);
                d.min(CHIPS_PER_SLOT - d) < 4
            });
            if !near {
                peaks.push(Pk {
                    pos: o,
                    phase,
                    m: pwr[o],
                    cfo: frq[o],
                });
            }
        }
        if phase == 0 && !peaks.is_empty() {
            break; // the first pass found something: its timing is good enough
        }
    }
    peaks.sort_by(|a, b| b.m.partial_cmp(&a.m).unwrap_or(std::cmp::Ordering::Equal));
    if let (Some(st), Some(b)) = (st, peaks.first()) {
        *st = Strongest {
            ok: true,
            pos: b.pos,
            phase: b.phase,
            cfo: b.cfo,
        };
    }
    let ssc = &*SSC;
    for pk in &peaks {
        if found.len() >= max_cells {
            break;
        }
        let slots = ((n - pk.pos) / CHIPS_PER_SLOT)
            .saturating_sub(1)
            .min(15 * 6);
        let mut ms = vec![[0f64; 16]; slots];
        for (sl, row) in ms.iter_mut().enumerate() {
            let base = pk.pos + sl * CHIPS_PER_SLOT;
            let w = 2.0 * PI * pk.cfo / CHIP_RATE;
            let rot = derot(w, w * base as f64, 256);
            let y: Vec<Complex32> = (0..256).map(|i| c[base + i] * rot[i]).collect();
            for k in 0..16 {
                let mut acc = Complex32::new(0.0, 0.0);
                for i in 0..256 {
                    acc += y[i] * ssc[k][i];
                }
                row[k] = acc.norm_sqr() as f64;
            }
        }
        let (mut best, mut bg, mut bo) = (-1.0, None, 0);
        for g in 0..64 {
            for o in 0..15 {
                let m: f64 = (0..slots)
                    .map(|sl| ms[sl][SEQ[g][(sl + o) % 15] as usize])
                    .sum();
                if m > best {
                    best = m;
                    bg = Some(g);
                    bo = o;
                }
            }
        }
        let Some(bg) = bg else { continue };
        let start_slot = (15 - bo) % 15;
        let frame0 = pk.pos + start_slot * CHIPS_PER_SLOT;
        if frame0 + CHIPS_PER_FRAME > n {
            continue;
        }
        // the CPICH on the eight codes of the group: symbol (1+j), all-ones spreading, coherent per slot
        let (mut best_c, mut bcode, mut b_cfo) = (-1.0, None, pk.cfo);
        let mut per_code = [0f64; 8];
        for k in 0..8 {
            let code = scramble(16 * (bg * 8 + k));
            let y: Vec<Complex32> = (0..CHIPS_PER_FRAME)
                .map(|i| c[frame0 + i] * code[i].conj())
                .collect();
            for fb in -3..=3 {
                let cfo = pk.cfo + fb as f64 * 400.0;
                let w = 2.0 * PI * cfo / CHIP_RATE;
                let mut m = 0.0;
                for sl in 0..15 {
                    let s0 = sl * CHIPS_PER_SLOT;
                    let rot = derot(w, w * (frame0 + s0) as f64, 1);
                    let step = Complex32::new((w.cos()) as f32, -(w.sin() as f32));
                    let mut r = rot[0];
                    let mut acc = Complex32::new(0.0, 0.0);
                    for i in 0..CHIPS_PER_SLOT {
                        acc += y[s0 + i] * r;
                        r *= step;
                    }
                    m += acc.norm_sqr() as f64;
                }
                m /= 2560.0 * 2560.0 * 15.0;
                per_code[k] = per_code[k].max(m);
                if m > best_c {
                    best_c = m;
                    bcode = Some(k);
                    b_cfo = cfo;
                }
            }
        }
        let Some(bcode) = bcode else { continue };
        let sec = (0..8)
            .filter(|&k| k != bcode)
            .map(|k| per_code[k])
            .fold(0.0, f64::max);
        if best_c < 2.5 * sec {
            continue;
        }
        let cpich = best_c / 2.0;
        let psc = bg * 8 + bcode;
        let mut cell = UmtsCell {
            psc,
            group: bg,
            frame_offset: frame0 % CHIPS_PER_FRAME,
            cfo_hz: b_cfo,
            ec_io_db: 10.0 * (cpich.max(1e-12) / ptot).log10(),
            rscp_dbfs: 10.0 * cpich.max(1e-12).log10(),
            ..UmtsCell::default()
        };
        // the broadcast channel: P-CCPCH on code 1 of SF 256, off for the first 256 chips of a slot
        let code = scramble(16 * psc);
        let w = 2.0 * PI * b_cfo / CHIP_RATE;
        let step = Complex32::new(w.cos() as f32, -(w.sin() as f32));
        let mut parser = BchParser::default();
        for parity in 0..2 {
            let mut good = 0;
            let mut tti = 0;
            loop {
                let start = frame0 + parity * CHIPS_PER_FRAME + tti * 2 * CHIPS_PER_FRAME;
                if start + 2 * CHIPS_PER_FRAME > n {
                    break;
                }
                let mut soft = [0f32; 540];
                for fr in 0..2 {
                    for sl in 0..15 {
                        let sb = start + fr * CHIPS_PER_FRAME + sl * CHIPS_PER_SLOT;
                        let mut r = derot(w, w * sb as f64, 1)[0];
                        let mut cp = Complex32::new(0.0, 0.0);
                        let mut z = [Complex32::new(0.0, 0.0); 9];
                        for i in 0..CHIPS_PER_SLOT {
                            let v = c[sb + i] * code[sl * CHIPS_PER_SLOT + i].conj() * r;
                            r *= step;
                            cp += v;
                            if i >= 256 {
                                let j = i - 256;
                                let sy = j / 256;
                                if j % 256 < 128 {
                                    z[sy] += v;
                                } else {
                                    z[sy] -= v;
                                }
                            }
                        }
                        let h = cp / Complex32::new(1.0, 1.0);
                        for sy in 0..9 {
                            let q = z[sy] * h.conj();
                            let idx = fr * 270 + sl * 18 + sy * 2;
                            soft[idx] = q.re;
                            soft[idx + 1] = q.im;
                        }
                    }
                }
                if let Some(tb) = bch_decode(&soft) {
                    parser.feed(&tb);
                    good += 1;
                }
                tti += 1;
            }
            cell.bch_blocks += good;
            if good > 0 {
                break;
            }
        }
        cell.info = parser.info;
        if !found.iter().any(|f: &UmtsCell| f.psc == cell.psc) {
            found.push(cell);
        }
    }
    found
}

/// The sample clock of the block from the strongest P-SCH: its peak in every frame, a line through them.
fn clock_of(x2: &[Complex32], st: &Strongest) -> Option<(f64, f64)> {
    let n = x2.len();
    let p = &*PSC;
    let w = 2.0 * PI * st.cfo / (2.0 * CHIP_RATE);
    let pr: Vec<Complex32> = (0..256)
        .map(|k| {
            let ph = w * 2.0 * k as f64;
            Complex32::new(ph.cos() as f32, -(ph.sin() as f32)) * p[k]
        })
        .collect();
    const R: i64 = 48;
    let mut pts = Vec::new();
    for f in 0..64i64 {
        let mut m = vec![0f64; (2 * R + 1) as usize];
        let mut used = 0;
        for j in 0..15i64 {
            let c0 = 2 * (st.pos as i64 + (15 * f + j) * CHIPS_PER_SLOT as i64) + st.phase as i64;
            if c0 + R + 512 > n as i64 {
                break;
            }
            if c0 - R < 0 {
                continue;
            }
            used += 1;
            for d in -R..=R {
                let x = &x2[(c0 + d) as usize..];
                let mut a = Complex32::new(0.0, 0.0);
                for k in 0..256 {
                    a += x[2 * k] * pr[k];
                }
                m[(d + R) as usize] += a.norm_sqr() as f64;
            }
        }
        if used < 8 {
            break;
        }
        let mut pk = 1;
        for i in 1..(2 * R) as usize {
            if m[i] > m[pk] {
                pk = i;
            }
        }
        let mean = m.iter().sum::<f64>() / m.len() as f64;
        if m[pk] < 3.0 * mean {
            continue;
        }
        let (a, b, c) = (m[pk - 1], m[pk], m[pk + 1]);
        let den = a - 2.0 * b + c;
        let frac = if den < 0.0 { 0.5 * (a - c) / den } else { 0.0 };
        pts.push((
            f as f64,
            2.0 * (st.pos as f64 + 15.0 * f as f64 * CHIPS_PER_SLOT as f64)
                + st.phase as f64
                + (pk as f64 - R as f64)
                + frac,
        ));
    }
    if pts.len() < 3 {
        return None;
    }
    let k = pts.len() as f64;
    let (sx, sy) = pts.iter().fold((0.0, 0.0), |a, q| (a.0 + q.0, a.1 + q.1));
    let sxx: f64 = pts.iter().map(|q| q.0 * q.0).sum();
    let sxy: f64 = pts.iter().map(|q| q.0 * q.1).sum();
    let den = k * sxx - sx * sx;
    if den <= 0.0 {
        return None;
    }
    let slope = (k * sxy - sx * sy) / den;
    let pos0 = (sy - slope * sx) / k;
    let rate = slope / (2.0 * CHIPS_PER_FRAME as f64);
    ((rate - 1.0).abs() < 300e-6).then_some((pos0, rate))
}

pub(crate) fn lagrange(x: &[Complex32], t: f64) -> Complex32 {
    let i = t as usize;
    let fr = (t - i as f64) as f32;
    let w0 = -fr * (fr - 1.0) * (fr - 2.0) / 6.0;
    let w1 = (fr + 1.0) * (fr - 1.0) * (fr - 2.0) / 2.0;
    let w2 = -(fr + 1.0) * fr * (fr - 2.0) / 2.0;
    let w3 = (fr + 1.0) * fr * (fr - 1.0) / 6.0;
    x[i - 1] * w0 + x[i] * w1 + x[i + 1] * w2 + x[i + 2] * w3
}

/// Finds the cells in a block of samples at 7.68 Msps. `max_cfo`: the carrier offset range to search.
pub fn cell_search(x2: &[Complex32], max_cfo: f64, max_cells: usize) -> Vec<UmtsCell> {
    let mut st = Strongest::default();
    let mut found = search_block(x2, max_cfo, max_cells, Some(&mut st));
    // a sample clock a few ppm off moves the chips through the samples within the block: with the clock measured on
    // the P-SCH the block is resampled to the cell's chip clock and searched again; the better search is kept
    if st.ok
        && let Some((pos0, rate)) = clock_of(x2, &st)
    {
        let k0 = 2.0 * (pos0 / 2.0).floor();
        let off = pos0 - k0 - (pos0 - k0).round();
        if (rate - 1.0).abs() > 0.5e-6 || off.abs() > 0.2 {
            let n = x2.len();
            let mut y = Vec::with_capacity(n);
            for k in 0.. {
                let t = pos0 + (k as f64 - k0) * rate;
                if t + 2.0 >= n as f64 {
                    break;
                }
                if t < 1.0 {
                    y.push(Complex32::new(0.0, 0.0));
                    continue;
                }
                y.push(lagrange(x2, t));
            }
            if y.len() % 2 == 1 {
                y.pop();
            }
            let again = search_block(&y, max_cfo, max_cells, None);
            let score = |v: &[UmtsCell]| v.iter().map(|c| 100 + c.bch_blocks).sum::<usize>();
            if score(&again) > score(&found) {
                found = again;
            }
        }
    }
    found
}

/// A test cell of the generator.
#[derive(Clone, Debug)]
pub struct TxCell {
    pub code: usize,
    pub cfo_hz: f64,
    pub amp: f32,
    pub chip_offset: usize,
    pub data_power: f32,
    pub mcc: u32,
    pub mnc: u32,
    pub cell_identity: u32,
}

/// SCH + CPICH + P-CCPCH (MIB and SIB 3 alternating) and a dummy code channel of one cell: 4 frames at 7.68 Msps,
/// without frequency offset or noise (the generator adds them).
pub fn generate_loop(c: &TxCell, seed: u64) -> Vec<Complex32> {
    let samples = CHIPS_PER_FRAME * 2 * 4;
    let mut rng = crate::util::Rng::new(seed);
    let (p, s) = (&*PSC, &*SSC);
    let g = c.code / 8;
    let code = scramble(16 * c.code);
    let tb = [
        bch_encode(&make_mib(c.mcc, c.mnc, 2)),
        bch_encode(&make_sib3(c.cell_identity)),
    ];
    let one = Complex32::new(1.0, 1.0);
    let mut chips: Vec<Complex32> = code.iter().map(|&x| x * one * 0.3).collect();
    if c.data_power > 0.0 {
        let a = c.data_power.sqrt();
        for (i, ch) in chips.iter_mut().enumerate() {
            let b = rng.next_u32() & 3;
            let sym = Complex32::new(
                if b & 1 != 0 { 1.0 } else { -1.0 },
                if b & 2 != 0 { 1.0 } else { -1.0 },
            );
            *ch += code[i] * sym * a;
        }
    }
    for sl in 0..15 {
        let cc = SEQ[g][sl] as usize;
        for i in 0..256 {
            chips[sl * CHIPS_PER_SLOT + i] += one * 0.35 * p[i] + one * 0.35 * s[cc][i];
        }
    }
    let frames: Vec<Vec<Complex32>> = (0..4)
        .map(|f| {
            let mut fr = chips.clone();
            let t = &tb[(f / 2) % 2];
            for sl in 0..15 {
                for sy in 0..9 {
                    let o = (f & 1) * 270 + sl * 18 + sy * 2;
                    let sv = Complex32::new(
                        if t[o] != 0 { -1.0 } else { 1.0 },
                        if t[o + 1] != 0 { -1.0 } else { 1.0 },
                    );
                    for i in 0..256 {
                        let ci = sl * CHIPS_PER_SLOT + 256 + sy * 256 + i;
                        fr[ci] += code[ci] * sv * if i < 128 { 0.3 } else { -0.3 };
                    }
                }
            }
            fr
        })
        .collect();
    (0..samples)
        .map(|i| {
            let ch0 = (i / 2 + c.chip_offset) % (4 * CHIPS_PER_FRAME);
            frames[ch0 / CHIPS_PER_FRAME][ch0 % CHIPS_PER_FRAME] * c.amp
        })
        .collect()
}
