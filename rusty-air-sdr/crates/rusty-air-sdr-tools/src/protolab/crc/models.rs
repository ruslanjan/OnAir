// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) const fn m(
    name: &'static str,
    width: u32,
    poly: u32,
    init: u32,
    refl: bool,
    xorout: u32,
) -> CrcModel {
    CrcModel {
        name,
        width,
        poly,
        init,
        refin: refl,
        refout: refl,
        xorout,
    }
}

pub(super) fn reflect(v: u32, w: u32) -> u32 {
    let mut r = 0;
    for i in 0..w {
        if v & (1 << i) != 0 {
            r |= 1 << (w - 1 - i);
        }
    }
    r
}

pub(super) fn mask_of(w: u32) -> u32 {
    if w >= 32 { u32::MAX } else { (1 << w) - 1 }
}

/// The CRC of `d` with a model (bit by bit).
pub fn crc_compute(m: &CrcModel, d: &[u8]) -> u32 {
    let w = m.width;
    let mask = mask_of(w);
    let mut reg;
    if m.refin {
        reg = reflect(m.init, w);
        let rp = reflect(m.poly, w);
        for &b in d {
            reg ^= b as u32;
            for _ in 0..8 {
                reg = if reg & 1 != 0 {
                    (reg >> 1) ^ rp
                } else {
                    reg >> 1
                };
            }
        }
    } else {
        reg = m.init & mask;
        let top = 1u32 << (w - 1);
        for &b in d {
            reg ^= (b as u32) << (w - 8);
            for _ in 0..8 {
                reg = if reg & top != 0 {
                    ((reg << 1) ^ m.poly) & mask
                } else {
                    (reg << 1) & mask
                };
            }
        }
    }
    if m.refin != m.refout {
        reg = reflect(reg, w);
    }
    (reg ^ m.xorout) & mask
}

impl Default for CrcOptions {
    fn default() -> Self {
        CrcOptions {
            generic: true,
            max_start: 12,
            max_slack: 2,
            min_packets: 3,
            min_width: 8,
        }
    }
}

pub(super) fn name_of(w: u32, poly: u32, init: u32, ri: bool, ro: bool, xo: u32) -> String {
    CRC_CATALOG
        .iter()
        .find(|m| {
            m.width == w
                && m.poly == poly
                && m.init == init
                && m.refin == ri
                && m.refout == ro
                && m.xorout == xo
        })
        .map(|m| m.name.to_owned())
        .unwrap_or_else(|| format!("CRC-{w}/unnamed"))
}

/// The stored CRC value and the covered length of a packet.
pub(super) fn read_crc(p: &[u8], g: &Geo) -> Option<(u32, usize)> {
    let cb = (g.w / 8) as usize;
    if p.len() < g.d + cb + g.s + 1 {
        return None;
    }
    let at = p.len() - g.s - cb;
    let mut val = 0u32;
    for i in 0..cb {
        let b = p[at + i] as u32;
        if g.be {
            val = (val << 8) | b;
        } else {
            val |= b << (8 * i);
        }
    }
    Some((val, at - g.d))
}

pub(super) fn starts_for(max_start: usize, hint: usize) -> Vec<usize> {
    let mut s = Vec::new();
    for d in [hint, hint + 1, hint + 2, hint + 3, hint + 4, 0, 1, 2] {
        if d <= max_start && !s.contains(&d) {
            s.push(d);
        }
    }
    for d in 0..=max_start {
        if !s.contains(&d) {
            s.push(d);
        }
    }
    s
}

fn build_tab(w: u32, poly: u32, refin: bool) -> [u32; 256] {
    let mask = mask_of(w);
    let mut t = [0u32; 256];
    for (b, tv) in t.iter_mut().enumerate() {
        let b = b as u32;
        *tv = if refin {
            let rp = reflect(poly, w);
            let mut r = b;
            for _ in 0..8 {
                r = if r & 1 != 0 { (r >> 1) ^ rp } else { r >> 1 };
            }
            r
        } else {
            let mut r = b << (w - 8);
            for _ in 0..8 {
                r = if r & (1 << (w - 1)) != 0 {
                    ((r << 1) ^ poly) & mask
                } else {
                    (r << 1) & mask
                };
            }
            r
        };
    }
    t
}

pub(super) fn models() -> &'static Vec<Fast> {
    static F: OnceLock<Vec<Fast>> = OnceLock::new();
    F.get_or_init(|| {
        let same = |k: &CrcModel, m: &CrcModel, init: u32, xo: u32| {
            k.width == m.width
                && k.poly == m.poly
                && k.refin == m.refin
                && k.refout == m.refout
                && k.init == init
                && k.xorout == xo
        };
        let mut list: Vec<CrcModel> = Vec::new();
        for m in CRC_CATALOG {
            list.push(*m);
            let ones = mask_of(m.width);
            for init in [0, ones] {
                for xo in [0, ones] {
                    let known = CRC_CATALOG.iter().any(|k| same(k, m, init, xo))
                        || list.iter().any(|k| same(k, m, init, xo));
                    if !known {
                        list.push(CrcModel {
                            name: "",
                            init,
                            xorout: xo,
                            ..*m
                        });
                    }
                }
            }
        }
        list.into_iter()
            .map(|m| Fast {
                tab: build_tab(m.width, m.poly, m.refin),
                init_reg: if m.refin {
                    reflect(m.init, m.width)
                } else {
                    m.init
                },
                m,
            })
            .collect()
    })
}

pub(super) fn fast_crc(f: &Fast, d: &[u8]) -> u32 {
    let w = f.m.width;
    let mut reg = f.init_reg;
    if f.m.refin {
        for &b in d {
            reg = (reg >> 8) ^ f.tab[((reg ^ b as u32) & 0xFF) as usize];
        }
    } else {
        for &b in d {
            reg =
                ((reg << 8) ^ f.tab[(((reg >> (w - 8)) ^ b as u32) & 0xFF) as usize]) & mask_of(w);
        }
    }
    if f.m.refin != f.m.refout {
        reg = reflect(reg, w);
    }
    (reg ^ f.m.xorout) & mask_of(w)
}
