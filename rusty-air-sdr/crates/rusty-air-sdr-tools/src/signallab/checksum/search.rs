// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) const fn crc(
    name: &'static str,
    width: u32,
    poly: u32,
    init: u32,
    refl: bool,
    xorout: u32,
    check: u32,
) -> CheckAlgo {
    CheckAlgo {
        name,
        kind: CheckKind::Crc,
        width,
        poly,
        init,
        refin: refl,
        refout: refl,
        xorout,
        check,
    }
}

pub(super) const fn sum(name: &'static str, kind: CheckKind, width: u32, check: u32) -> CheckAlgo {
    CheckAlgo {
        name,
        kind,
        width,
        poly: 0,
        init: 0,
        refin: false,
        refout: false,
        xorout: 0,
        check,
    }
}

fn reflect(v: u32, w: u32) -> u32 {
    let mut r = 0;
    for i in 0..w {
        if v & (1 << i) != 0 {
            r |= 1 << (w - 1 - i);
        }
    }
    r
}

fn mask_of(w: u32) -> u32 {
    if w >= 32 { u32::MAX } else { (1 << w) - 1 }
}

fn tables() -> &'static Vec<[u32; 256]> {
    static T: OnceLock<Vec<[u32; 256]>> = OnceLock::new();
    T.get_or_init(|| {
        CHECK_ALGOS
            .iter()
            .map(|a| {
                let mut tab = [0u32; 256];
                if a.kind == CheckKind::Crc {
                    let m = mask_of(a.width);
                    for (b, tv) in tab.iter_mut().enumerate() {
                        let b = b as u32;
                        let r = if a.refin {
                            let rp = reflect(a.poly, a.width);
                            let mut r = b;
                            for _ in 0..8 {
                                r = if r & 1 != 0 { (r >> 1) ^ rp } else { r >> 1 };
                            }
                            r
                        } else {
                            let mut r = b << (a.width - 8);
                            let top = 1u32 << (a.width - 1);
                            for _ in 0..8 {
                                r = if r & top != 0 {
                                    ((r << 1) ^ a.poly) & m
                                } else {
                                    (r << 1) & m
                                };
                            }
                            r
                        };
                        *tv = r & m;
                    }
                }
                tab
            })
            .collect()
    })
}

impl Run {
    fn new(idx: usize) -> Run {
        let a = &CHECK_ALGOS[idx];
        let reg = if a.kind == CheckKind::Crc {
            if a.refin {
                reflect(a.init, a.width)
            } else {
                a.init
            }
        } else {
            0
        };
        Run {
            a,
            tab: &tables()[idx],
            reg,
            s1: 0,
            s2: 0,
        }
    }
    pub(super) fn feed(&mut self, b: u8) {
        let a = self.a;
        match a.kind {
            CheckKind::Crc => {
                if a.refin {
                    self.reg = (self.reg >> 8) ^ self.tab[((self.reg ^ b as u32) & 0xFF) as usize];
                } else {
                    self.reg = ((self.reg << 8)
                        ^ self.tab[(((self.reg >> (a.width - 8)) ^ b as u32) & 0xFF) as usize])
                        & mask_of(a.width);
                }
            }
            CheckKind::Fletcher16 => {
                self.s1 = (self.s1 + b as u32) % 255;
                self.s2 = (self.s2 + self.s1) % 255;
            }
            CheckKind::Sum8 => self.reg = (self.reg + b as u32) & 0xFF,
            CheckKind::Xor8 => self.reg ^= b as u32,
            CheckKind::Sum16 => self.reg = (self.reg + b as u32) & 0xFFFF,
        }
    }
    pub(super) fn value(&self) -> u32 {
        match self.a.kind {
            CheckKind::Crc => (self.reg ^ self.a.xorout) & mask_of(self.a.width),
            CheckKind::Fletcher16 => (self.s2 << 8) | self.s1,
            _ => self.reg,
        }
    }
}

/// The checksum of catalogue entry `algo` over `d`.
pub fn checksum(algo: usize, d: &[u8]) -> u32 {
    if algo >= CHECK_ALGOS.len() {
        return 0;
    }
    let mut r = Run::new(algo);
    for &b in d {
        r.feed(b);
    }
    r.value()
}

/// Bits to bytes, `n_bits` from `from` (whole bytes only).
pub fn pack_bytes(b: &[u8], from: usize, n_bits: usize, lsb_first: bool) -> Vec<u8> {
    let mut o = Vec::with_capacity(n_bits / 8);
    let mut i = 0;
    while i + 8 <= n_bits && from + i + 8 <= b.len() {
        let mut v = 0u8;
        for k in 0..8 {
            let bit = b[from + i + k] & 1;
            v |= if lsb_first { bit << k } else { bit << (7 - k) };
        }
        o.push(v);
        i += 8;
    }
    o
}

fn read_value(f: &[u8], at: usize, w: u32, lsb: bool, little: bool) -> u32 {
    let nb = (w / 8) as usize;
    let mut v = 0u32;
    for k in 0..nb {
        let mut byte = 0u32;
        for i in 0..8 {
            let bit = (f[at + k * 8 + i] & 1) as u32;
            byte |= if lsb { bit << i } else { bit << (7 - i) };
        }
        if little {
            v |= byte << (8 * k);
        } else {
            v = (v << 8) | byte;
        }
    }
    v
}

impl ChecksumHit {
    pub fn rate(&self) -> f64 {
        if self.tested > 0 {
            self.matched as f64 / self.tested as f64
        } else {
            0.0
        }
    }
    pub fn algo(&self) -> &'static CheckAlgo {
        &CHECK_ALGOS[self.algo.min(CHECK_ALGOS.len() - 1)]
    }
}

/// Search the catalogue over coverage starts, checksum positions, bit orders
/// and polarity.
pub fn find_checksums(frames0: &[Bits], sync: &[u8], max_hits: usize) -> Vec<ChecksumHit> {
    let mut hits: Vec<ChecksumHit> = Vec::new();
    if frames0.len() < 2 {
        return hits;
    }
    let frames = &frames0[..frames0.len().min(48)];
    let l = frames.iter().map(|f| f.len()).min().unwrap_or(0);
    let lmax = frames.iter().map(|f| f.len()).max().unwrap_or(0);
    let variable = lmax > l + 16;
    let nf = frames.len();
    let need = ((0.8 * nf as f64).ceil() as usize).max(2);
    let sync_bytes = sync.len() >= 8 && sync.len().is_multiple_of(8);
    for inv in [false, true] {
        let fr: Vec<Bits> = if inv {
            frames.iter().map(|f| invert(f)).collect()
        } else {
            frames.to_vec()
        };
        for with_sync in [false, true] {
            if with_sync && !sync_bytes {
                continue;
            }
            let data: Vec<Bits> = if with_sync {
                let s = if inv { invert(sync) } else { sync.to_vec() };
                fr.iter()
                    .map(|f| {
                        let mut v = s.clone();
                        v.extend_from_slice(f);
                        v
                    })
                    .collect()
            } else {
                fr.clone()
            };
            let off = if with_sync { sync.len() } else { 0 };
            let max_start = if with_sync {
                0
            } else if l > 24 {
                (l - 24).min(40)
            } else {
                0
            };
            for s in 0..=max_start {
                // columns that vary from frame to frame, counted from s
                let mut var_cols = vec![0usize; l + off + 1];
                for k in s..l + off {
                    let o = data.iter().any(|f| f[k] != 0);
                    let z = data.iter().any(|f| f[k] == 0);
                    var_cols[k - s + 1] = var_cols[k - s] + (z && o) as usize;
                }
                for lsb in [false, true] {
                    let bytes: Vec<Vec<u8>> = data
                        .iter()
                        .map(|f| pack_bytes(f, s, f.len().saturating_sub(s), lsb))
                        .collect();
                    for (ai, a) in CHECK_ALGOS.iter().enumerate() {
                        let w = a.width as usize;
                        let nb = (l + off).saturating_sub(s) / 8;
                        let mut cnt = vec![0usize; 2 * (nb + 1)];
                        let mut cnt_v = [0usize; 18];
                        let mut varied: Vec<BTreeSet<u32>> = vec![BTreeSet::new(); 2 * (nb + 1)];
                        let mut content: Vec<BTreeSet<u8>> = vec![BTreeSet::new(); nb + 1];
                        let n_order = if w > 8 { 2 } else { 1 };
                        for (fi, f) in data.iter().enumerate() {
                            let by = &bytes[fi];
                            let mut r = Run::new(ai);
                            let mut vals = Vec::with_capacity(by.len() + 1);
                            vals.push(r.value());
                            for &b in by {
                                r.feed(b);
                                vals.push(r.value());
                            }
                            for j in 2..=nb.min(vals.len().saturating_sub(1)) {
                                let at = s + 8 * j;
                                if at + w > l + off {
                                    break;
                                }
                                for little in 0..n_order {
                                    if read_value(f, at, a.width, lsb, little == 1) == vals[j] {
                                        cnt[2 * j + little] += 1;
                                        let vs = &mut varied[2 * j + little];
                                        if vs.len() < 3 {
                                            vs.insert(vals[j]);
                                        }
                                        let cs = &mut content[j];
                                        for q in 0..j {
                                            if cs.len() >= 8 {
                                                break;
                                            }
                                            cs.insert(by[q]);
                                        }
                                    }
                                }
                            }
                            if variable {
                                for t in 0..=8usize {
                                    if f.len() < s + w + t + 16 {
                                        continue;
                                    }
                                    let at = f.len() - w - t;
                                    if !(at - s).is_multiple_of(8) {
                                        continue;
                                    }
                                    let j = (at - s) / 8;
                                    if j >= vals.len() {
                                        continue;
                                    }
                                    for little in 0..n_order {
                                        if read_value(f, at, a.width, lsb, little == 1) == vals[j] {
                                            cnt_v[2 * t + little] += 1;
                                        }
                                    }
                                }
                            }
                        }
                        // plain sums and 8-bit checks are easy to hit by chance: ask for more frames
                        let mut need_w = if w == 8 { need.max(4) } else { need };
                        if a.kind != CheckKind::Crc {
                            need_w = need_w.max(6).max((0.9 * nf as f64).ceil() as usize);
                        }
                        let mut here = Vec::new();
                        for j in 2..=nb {
                            for little in 0..2 {
                                let c = cnt[2 * j + little];
                                if c < need_w
                                    || varied[2 * j + little].len() < 2
                                    || content[j].len() < (j + 2).min(6)
                                {
                                    continue;
                                }
                                if var_cols[(8 * j).min(var_cols.len() - 1)] < (w + 4).min(4 * j) {
                                    continue;
                                }
                                here.push(ChecksumHit {
                                    algo: ai,
                                    covers_sync: with_sync,
                                    cover_start: if with_sync { 0 } else { s },
                                    cover_end: (s + 8 * j).saturating_sub(off),
                                    lsb_first: lsb,
                                    inverted: inv,
                                    matched: c,
                                    tested: nf,
                                    little_endian: little == 1,
                                    ..Default::default()
                                });
                            }
                        }
                        // a real check holds at one end position; one that
                        // holds almost anywhere comes from the decoding
                        if here.len() <= 2 {
                            hits.extend(here);
                        }
                        if variable {
                            for t in 0..=8usize {
                                for little in 0..2 {
                                    let c = cnt_v[2 * t + little];
                                    if c < need_w {
                                        continue;
                                    }
                                    hits.push(ChecksumHit {
                                        algo: ai,
                                        covers_sync: with_sync,
                                        cover_start: if with_sync { 0 } else { s },
                                        tail_bits: t,
                                        lsb_first: lsb,
                                        inverted: inv,
                                        matched: c,
                                        tested: nf,
                                        length_from_end: true,
                                        little_endian: little == 1,
                                        ..Default::default()
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    hits.sort_by(|a, b| {
        let (aa, ba) = (a.algo(), b.algo());
        b.matched
            .cmp(&a.matched)
            .then(ba.width.cmp(&aa.width))
            .then((ba.kind == CheckKind::Crc).cmp(&(aa.kind == CheckKind::Crc)))
            .then(b.covers_sync.cmp(&a.covers_sync))
            // a reflected CRC on LSB-first bytes is the same check as its
            // plain twin on MSB-first bytes: prefer the natural pairing
            .then((ba.refin == b.lsb_first).cmp(&(aa.refin == a.lsb_first)))
            .then(a.inverted.cmp(&b.inverted))
            .then(a.cover_start.cmp(&b.cover_start))
    });
    let mut out: Vec<ChecksumHit> = Vec::new();
    for h in hits {
        let dup = out.iter().any(|o| {
            o.algo == h.algo
                && o.cover_end == h.cover_end
                && o.length_from_end == h.length_from_end
                && o.tail_bits == h.tail_bits
        });
        if !dup {
            out.push(h);
        }
        if out.len() >= max_hits {
            break;
        }
    }
    out
}
