// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn search_crc(pk: &[Vec<u8>], hint: usize, o: &CrcOptions) -> Vec<CrcHit> {
    let mut hits: Vec<CrcHit> = Vec::new();
    let mut usable: Vec<&Vec<u8>> = Vec::new();
    for p in pk {
        // a repeated packet is one observation, not two
        if p.len() >= 4 && !usable.contains(&p) {
            usable.push(p);
        }
    }
    if usable.len() < 3 {
        return hits;
    }
    let total = usable.len();
    let need = ((total * 6).div_ceil(10)).max(2);
    let starts = starts_for(o.max_start, hint);
    let add_hit = |hits: &mut Vec<CrcHit>, h: CrcHit| {
        for e in hits.iter_mut() {
            if e.name == h.name
                && e.width == h.width
                && e.data_start == h.data_start
                && e.end_slack == h.end_slack
                && e.crc_big_endian == h.crc_big_endian
            {
                if h.matches > e.matches {
                    *e = h;
                }
                return;
            }
        }
        hits.push(h);
    };
    // phase 1: the catalogue, with the common init / xorout variants
    for w in [8u32, 16, 32] {
        if w < o.min_width {
            continue;
        }
        for s in 0..=o.max_slack {
            for &d in &starts {
                for be in [true, false] {
                    if w == 8 && !be {
                        continue;
                    }
                    let g = Geo { w, d, s, be };
                    let rd: Vec<Option<(u32, usize)>> =
                        usable.iter().map(|p| read_crc(p, &g)).collect();
                    if rd.iter().flatten().count() < need {
                        continue;
                    }
                    for fm in models().iter().filter(|f| f.m.width == w) {
                        let (mut matched, mut seen) = (0, 0);
                        for (i, r) in rd.iter().enumerate() {
                            let Some((val, len)) = r else { continue };
                            seen += 1;
                            if fast_crc(fm, &usable[i][d..d + len]) == *val {
                                matched += 1;
                            } else if seen - matched > total - need {
                                break;
                            }
                        }
                        if matched >= need {
                            let mm = &fm.m;
                            let mut name = if mm.name.is_empty() {
                                name_of(w, mm.poly, mm.init, mm.refin, mm.refout, mm.xorout)
                            } else {
                                mm.name.to_owned()
                            };
                            if mm.name.is_empty() && name.contains("unnamed") {
                                name.push_str(" (init/xorout variant)");
                            }
                            let covered = rd.iter().flatten().next().map(|r| r.1).unwrap_or(0);
                            add_hit(
                                &mut hits,
                                CrcHit {
                                    name,
                                    width: w,
                                    poly: mm.poly,
                                    init: mm.init,
                                    xorout: mm.xorout,
                                    refin: mm.refin,
                                    refout: mm.refout,
                                    crc_big_endian: be,
                                    data_start: d,
                                    end_slack: s,
                                    covered_bytes: covered,
                                    matches: matched,
                                    total,
                                    is_checksum: false,
                                },
                            );
                        }
                    }
                }
            }
        }
    }
    // phase 2: simple checksums
    for s in 0..=o.max_slack {
        for &d in &starts {
            for kind in 0..4 {
                let w = if kind == 3 { 16 } else { 8 };
                for be in [true, false] {
                    if w == 8 && !be {
                        continue;
                    }
                    let g = Geo { w, d, s, be };
                    let mut matched = 0;
                    for p in &usable {
                        let Some((val, len)) = read_crc(p, &g) else {
                            continue;
                        };
                        let data = &p[d..d + len];
                        let sum: u32 = data.iter().map(|v| *v as u32).sum();
                        let x = data.iter().fold(0u32, |a, v| a ^ *v as u32);
                        let want = match kind {
                            0 => sum & 0xFF,
                            1 => x,
                            2 => 0u32.wrapping_sub(sum) & 0xFF,
                            _ => sum & 0xFFFF,
                        };
                        if want == val {
                            matched += 1;
                        }
                    }
                    if matched >= need {
                        let name = [
                            "sum of bytes (8 bit)",
                            "XOR of bytes",
                            "two's complement sum (8 bit)",
                            "sum of bytes (16 bit)",
                        ][kind];
                        add_hit(
                            &mut hits,
                            CrcHit {
                                name: name.into(),
                                width: w,
                                crc_big_endian: be,
                                data_start: d,
                                end_slack: s,
                                matches: matched,
                                total,
                                is_checksum: true,
                                covered_bytes: read_crc(usable[0], &g).map(|r| r.1).unwrap_or(0),
                                ..Default::default()
                            },
                        );
                    }
                }
            }
        }
    }
    // phase 3: solve the polynomial from the differences of packets of equal length
    let has_crc = hits
        .iter()
        .any(|h| !h.is_checksum && h.matches >= need && total >= 3);
    if o.generic && !has_crc && total >= o.min_packets {
        for w in [8u32, 16] {
            if w < o.min_width {
                continue;
            }
            for s in 0..=o.max_slack {
                for &d in &starts {
                    for be in [true, false] {
                        if w == 8 && !be {
                            continue;
                        }
                        let g = Geo { w, d, s, be };
                        solve_generic(&usable, &g, o.min_packets, total, &mut |h| {
                            add_hit(&mut hits, h)
                        });
                    }
                }
            }
        }
    }
    hits.sort_by(|a, b| {
        b.matches
            .cmp(&a.matches)
            .then(a.is_checksum.cmp(&b.is_checksum))
            .then((b.data_start == hint).cmp(&(a.data_start == hint)))
            .then(a.end_slack.cmp(&b.end_slack))
            .then(b.width.cmp(&a.width))
    });
    hits.truncate(12);
    hits
}

/// The raw CRC (init 0, xorout 0) bit by bit; `rp` is the reflected
/// polynomial (used when `ri`).
#[inline]
fn raw_crc(w: u32, poly: u32, rp: u32, ri: bool, ro: bool, d: &[u8]) -> u32 {
    let mask = mask_of(w);
    let mut reg = 0u32;
    if ri {
        for &b in d {
            reg ^= b as u32;
            for _ in 0..8 {
                reg = (reg >> 1) ^ (rp & 0u32.wrapping_sub(reg & 1));
            }
        }
    } else {
        let sh = w - 1;
        for &b in d {
            reg ^= (b as u32) << (w - 8);
            for _ in 0..8 {
                reg = ((reg << 1) ^ (poly & 0u32.wrapping_sub((reg >> sh) & 1))) & mask;
            }
        }
    }
    if ri != ro { reflect(reg, w) } else { reg }
}

fn solve_generic(
    usable: &[&Vec<u8>],
    g: &Geo,
    min_packets: usize,
    total: usize,
    add: &mut dyn FnMut(CrcHit),
) {
    let w = g.w;
    let d = g.d;
    let rd: Vec<Option<(u32, usize)>> = usable.iter().map(|p| read_crc(p, g)).collect();
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, r) in rd.iter().enumerate() {
        if let Some((_, l)) = r {
            groups.entry(*l).or_default().push(i);
        }
    }
    let Some(best) = groups.values().fold(None::<&Vec<usize>>, |b, v| match b {
        Some(b) if b.len() >= v.len() => Some(b),
        _ => Some(v),
    }) else {
        return;
    };
    if best.len() < min_packets {
        return;
    }
    let (v0, l) = rd[best[0]].unwrap_or((0, 0));
    let r0 = &usable[best[0]][d..d + l];
    let mut diff: Vec<Vec<u8>> = Vec::new();
    let mut dval: Vec<u32> = Vec::new();
    for &k in best.iter().skip(1) {
        let (vk, _) = rd[k].unwrap_or((0, 0));
        let q = &usable[k][d..d + l];
        let x: Vec<u8> = r0.iter().zip(q.iter()).map(|(a, b)| a ^ b).collect();
        let dv = v0 ^ vk;
        if x.iter().all(|v| *v == 0) || dv == 0 {
            continue; // the same message tells nothing about the polynomial
        }
        diff.push(x);
        dval.push(dv);
    }
    if diff.len() + 1 < min_packets {
        return;
    }
    let ones = mask_of(w);
    let npoly = 1u32 << w;
    for ri in [false, true] {
        for ro in [false, true] {
            let mut i = 0u32;
            while i < npoly / 2 {
                let poly = 2 * i + 1;
                i += 1;
                let rp = reflect(poly, w);
                if !diff
                    .iter()
                    .zip(dval.iter())
                    .all(|(x, v)| raw_crc(w, poly, rp, ri, ro, x) == *v)
                {
                    continue;
                }
                // init and xorout: K(L) = value ^ raw = crc(init, L zero bytes) ^ xorout.
                // One length cannot tell init and xorout apart (the first
                // "nice" pair is taken); two lengths or more fix them.
                let base = CrcModel {
                    name: "",
                    width: w,
                    poly,
                    init: 0,
                    refin: ri,
                    refout: ro,
                    xorout: 0,
                };
                let mut kmap: BTreeMap<usize, u32> = BTreeMap::new();
                let mut consistent = true;
                for (k, r) in rd.iter().enumerate() {
                    let Some((val, len)) = r else { continue };
                    let kk = val ^ crc_compute(&base, &usable[k][d..d + len]);
                    match kmap.get(len) {
                        None => {
                            kmap.insert(*len, kk);
                        }
                        Some(e) if *e != kk => {
                            consistent = false;
                            break;
                        }
                        _ => {}
                    }
                }
                if !consistent || kmap.is_empty() {
                    continue;
                }
                let zero_crc = |init: u32, len: usize| {
                    crc_compute(&CrcModel { init, ..base }, &vec![0u8; len])
                };
                let (&fl, &fk) = kmap.iter().next().unwrap_or((&0, &0));
                let mut found: Option<(u32, u32)> = None;
                if kmap.len() == 1 {
                    for init in [0, ones] {
                        let xo = fk ^ zero_crc(init, fl);
                        if xo == 0 || xo == ones {
                            found = Some((init, xo));
                            break;
                        }
                    }
                    if found.is_none() {
                        found = Some((0, fk ^ zero_crc(0, fl)));
                    }
                } else {
                    let order = [0, ones].into_iter().chain(1..ones);
                    for init in order {
                        let xo = fk ^ zero_crc(init, fl);
                        if kmap.iter().all(|(len, k)| (k ^ zero_crc(init, *len)) == xo) {
                            found = Some((init, xo));
                            break;
                        }
                    }
                }
                let Some((fi, fx)) = found else { continue };
                let mm = CrcModel {
                    init: fi,
                    xorout: fx,
                    ..base
                };
                let matched = rd
                    .iter()
                    .enumerate()
                    .filter(|(k, r)| {
                        r.is_some_and(|(v, len)| crc_compute(&mm, &usable[*k][d..d + len]) == v)
                    })
                    .count();
                add(CrcHit {
                    name: name_of(w, poly, fi, ri, ro, fx),
                    width: w,
                    poly,
                    init: fi,
                    xorout: fx,
                    refin: ri,
                    refout: ro,
                    crc_big_endian: g.be,
                    data_start: d,
                    end_slack: g.s,
                    covered_bytes: l,
                    matches: matched,
                    total,
                    is_checksum: false,
                });
            }
        }
    }
}
