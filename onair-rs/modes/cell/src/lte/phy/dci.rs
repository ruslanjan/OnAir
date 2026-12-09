// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DCI format 1A, resource allocation and transport block sizes.

pub(super) fn ceil_log2(v: usize) -> usize {
    let mut b = 0;
    while (1usize << b) < v {
        b += 1;
    }
    b
}

pub fn dci1a_size(n_rb: usize) -> usize {
    let s = 15 + ceil_log2(n_rb * (n_rb + 1) / 2);
    if [12, 14, 16, 20, 24, 26, 32, 40, 44, 56].contains(&s) {
        s + 1
    } else {
        s
    }
}

/// A DCI format 1A on SI-RNTI.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DciSi {
    pub distributed: bool,
    pub gap: usize,
    pub rb_start: usize,
    pub l_crb: usize,
    pub mcs: usize,
    pub rv: usize,
    /// The TBS table column (2 or 3).
    pub n_prb_1a: usize,
    pub tbs: usize,
}

pub fn riv_make(s: usize, l: usize, n: usize) -> usize {
    if l - 1 <= n / 2 {
        n * (l - 1) + s
    } else {
        n * (n - l + 1) + (n - 1 - s)
    }
}

pub fn riv_parse(riv: usize, n: usize) -> Option<(usize, usize)> {
    (1..=n).find_map(|l| {
        (0..=n - l)
            .find(|&s| riv_make(s, l, n) == riv)
            .map(|s| (s, l))
    })
}

pub(super) fn gaps_for(n_rb: usize) -> (usize, usize) {
    match n_rb {
        0..=10 => (n_rb.div_ceil(2), 0),
        11 => (4, 0),
        12..=19 => (8, 0),
        20..=26 => (12, 0),
        27..=44 => (18, 0),
        45..=49 => (27, 0),
        50..=63 => (27, 9),
        64..=79 => (32, 16),
        _ => (48, 16),
    }
}

pub(super) fn n_vrb_gap1(n_rb: usize) -> usize {
    let (g1, _) = gaps_for(n_rb);
    2 * g1.min(n_rb - g1)
}

pub(super) fn take(b: &[u8], p: &mut usize, n: usize) -> usize {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | b.get(*p).copied().unwrap_or(0) as usize;
        *p += 1;
    }
    v
}

pub fn dci_parse(b: &[u8], n_rb: usize) -> Option<DciSi> {
    if b.len() != dci1a_size(n_rb) {
        return None;
    }
    let mut p = 0;
    if take(b, &mut p, 1) != 1 {
        return None;
    }
    let mut d = DciSi {
        distributed: take(b, &mut p, 1) != 0,
        ..DciSi::default()
    };
    let riv = take(b, &mut p, ceil_log2(n_rb * (n_rb + 1) / 2));
    d.mcs = take(b, &mut p, 5);
    take(b, &mut p, 3);
    let ndi = take(b, &mut p, 1);
    d.rv = take(b, &mut p, 2);
    let tpc = take(b, &mut p, 2);
    d.n_prb_1a = if tpc & 1 != 0 { 3 } else { 2 };
    d.gap = if d.distributed && n_rb >= 50 { ndi } else { 0 };
    let (s, l) = riv_parse(riv, n_rb)?;
    d.rb_start = s;
    d.l_crb = l;
    if d.distributed {
        let (_, g2) = gaps_for(n_rb);
        let nv = if d.gap == 1 {
            (n_rb / (2 * g2.max(1))) * 2 * g2
        } else {
            n_vrb_gap1(n_rb)
        };
        if s + l > nv {
            return None;
        }
    }
    if d.mcs > 26 {
        return None;
    }
    d.tbs = tbs(d.mcs, d.n_prb_1a);
    (d.tbs > 0).then_some(d)
}

pub fn dci_build(d: &DciSi, n_rb: usize) -> Vec<u8> {
    let mut b = Vec::new();
    let mut put = |v: usize, n: usize| {
        for i in (0..n).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    };
    put(1, 1);
    put(d.distributed as usize, 1);
    put(
        riv_make(d.rb_start, d.l_crb, n_rb),
        ceil_log2(n_rb * (n_rb + 1) / 2),
    );
    put(d.mcs, 5);
    put(0, 3);
    put(
        if d.distributed && n_rb >= 50 {
            d.gap
        } else {
            0
        },
        1,
    );
    put(d.rv, 2);
    put(if d.n_prb_1a == 3 { 1 } else { 0 }, 2);
    b.resize(dci1a_size(n_rb), 0);
    b
}

/// 36.213 Table 7.1.7.2.1-1, the columns N_PRB 1..10.
pub(super) const TBS: [[u16; 10]; 27] = [
    [16, 32, 56, 88, 120, 152, 176, 208, 224, 256],
    [24, 56, 88, 144, 176, 208, 224, 256, 328, 344],
    [32, 72, 144, 176, 208, 256, 296, 328, 376, 424],
    [40, 104, 176, 208, 256, 328, 392, 440, 504, 568],
    [56, 120, 208, 256, 328, 408, 488, 552, 632, 696],
    [72, 144, 224, 328, 424, 504, 600, 680, 776, 872],
    [88, 176, 256, 392, 504, 600, 712, 808, 936, 1032],
    [104, 224, 328, 472, 584, 712, 840, 968, 1096, 1224],
    [120, 256, 392, 536, 680, 808, 968, 1096, 1256, 1384],
    [136, 296, 456, 616, 776, 936, 1096, 1256, 1416, 1544],
    [144, 328, 504, 680, 872, 1032, 1224, 1384, 1544, 1736],
    [176, 376, 584, 776, 1000, 1192, 1384, 1608, 1800, 2024],
    [208, 440, 680, 904, 1128, 1352, 1608, 1800, 2024, 2280],
    [224, 488, 744, 1000, 1256, 1544, 1800, 2024, 2280, 2536],
    [256, 552, 840, 1128, 1416, 1736, 1992, 2280, 2600, 2856],
    [280, 600, 904, 1224, 1544, 1800, 2152, 2472, 2728, 3112],
    [328, 632, 968, 1288, 1608, 1928, 2280, 2600, 2984, 3240],
    [336, 696, 1064, 1416, 1800, 2152, 2536, 2856, 3240, 3624],
    [376, 776, 1160, 1544, 1992, 2344, 2792, 3112, 3624, 4008],
    [408, 840, 1288, 1736, 2152, 2600, 2984, 3496, 3880, 4264],
    [440, 904, 1384, 1864, 2344, 2792, 3240, 3752, 4136, 4584],
    [488, 1000, 1480, 1992, 2472, 2984, 3496, 4008, 4584, 4968],
    [520, 1064, 1608, 2152, 2664, 3240, 3752, 4264, 4776, 5352],
    [552, 1128, 1736, 2280, 2856, 3496, 4008, 4584, 5160, 5736],
    [584, 1192, 1800, 2408, 2984, 3624, 4264, 4968, 5544, 5992],
    [616, 1256, 1864, 2536, 3112, 3752, 4392, 5160, 5736, 6200],
    [712, 1480, 2216, 2984, 3752, 4392, 5160, 5992, 6712, 7480],
];

pub fn tbs(itbs: usize, n_prb: usize) -> usize {
    if itbs < 27 && (1..=10).contains(&n_prb) {
        TBS[itbs][n_prb - 1] as usize
    } else {
        0
    }
}

pub(super) fn rbg_size(n: usize) -> usize {
    match n {
        0..=10 => 1,
        11..=26 => 2,
        27..=63 => 3,
        _ => 4,
    }
}

/// PRBs of slot 0 and slot 1 of an allocation.
pub fn prbs(d: &DciSi, n_rb: usize) -> (Vec<usize>, Vec<usize>) {
    if !d.distributed {
        let v: Vec<usize> = (d.rb_start..d.rb_start + d.l_crb).collect();
        return (v.clone(), v);
    }
    let (g1, g2) = gaps_for(n_rb);
    let ngap = if d.gap == 1 { g2 } else { g1 };
    let nt = if d.gap == 1 { 2 * g2 } else { n_vrb_gap1(n_rb) };
    if nt == 0 {
        return (Vec::new(), Vec::new());
    }
    let p = rbg_size(n_rb);
    let nrow = nt.div_ceil(4 * p) * p;
    let nnull = 4 * nrow - nt;
    let fin = |x: usize| if x < nt / 2 { x } else { x + ngap - nt / 2 };
    let (mut s0, mut s1) = (Vec::new(), Vec::new());
    for v in d.rb_start..d.rb_start + d.l_crb {
        let (vt, base) = (v % nt, nt * (v / nt));
        let n1 = 2 * nrow * (vt % 2) + vt / 2 + base;
        let n2 = nrow * (vt % 4) + vt / 4 + base;
        let pp = if nnull != 0 && vt >= nt - nnull && vt % 2 == 1 {
            n1.saturating_sub(nrow)
        } else if nnull != 0 && vt >= nt - nnull {
            n1.saturating_sub(nrow / 2)
        } else if nnull != 0 && vt % 4 >= 2 {
            n2.saturating_sub(nnull / 2)
        } else {
            n2
        };
        let q = (pp.saturating_sub(base) + nt / 2) % nt + base;
        s0.push(fin(pp));
        s1.push(fin(q));
    }
    s0.sort_unstable();
    s1.sort_unstable();
    (s0, s1)
}
