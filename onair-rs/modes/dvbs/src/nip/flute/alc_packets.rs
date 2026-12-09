// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// UDP payloads of one object: `fdt` true for the FDT (TOI 0, EXT_FDT), else a file with `toi`.
pub fn alc_packets(
    p: &AlcParams,
    toi: u64,
    data: &[u8],
    fdt: bool,
    e: u32,
    b: u32,
) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let n = data.len();
    let Some(bp) = BlockPlan::new(n as u64, b, e) else {
        return out;
    };
    let wide_tsi = p.tsi > 0xFFFF;
    let wide_toi = p.toi_bits > 16;
    let tsi_bytes = if wide_tsi { 6 } else { 2 };
    let toi_bytes = if wide_toi { 6 } else { 2 };
    let fti = p.fti || fdt;
    let ext = if fdt { 4 } else { 0 } + if fti { 12 } else { 0 };
    let hdr = 8 + tsi_bytes + toi_bytes + ext;
    for sbn in 0..bp.n {
        for esi in 0..bp.symbols(sbn) {
            let start = ((bp.first_symbol(sbn) + esi) * e as u64) as usize;
            let len = (e as usize).min(n - start);
            let last = sbn + 1 == bp.n && esi + 1 == bp.symbols(sbn);
            let mut v = Vec::with_capacity(hdr + 4 + len);
            v.push(0x10);
            v.push(
                if wide_tsi { 0x80 } else { 0 }
                    | if wide_toi { 0x20 } else { 0 }
                    | 0x10
                    | last as u8,
            );
            v.push((hdr / 4) as u8);
            v.push(0);
            v.extend_from_slice(&[0; 4]); // CCI
            for i in 0..tsi_bytes {
                v.push((p.tsi >> (8 * (tsi_bytes - 1 - i))) as u8);
            }
            for i in 0..toi_bytes {
                v.push((toi >> (8 * (toi_bytes - 1 - i))) as u8);
            }
            if fdt {
                v.extend_from_slice(&[
                    192,
                    0x10 | ((p.fdt_instance >> 16) & 15) as u8,
                    (p.fdt_instance >> 8) as u8,
                    p.fdt_instance as u8,
                ]);
            }
            if fti {
                v.extend_from_slice(&[64, 3]);
                v.extend_from_slice(&(n as u64).to_be_bytes()[2..]);
                v.extend_from_slice(&(e as u16).to_be_bytes());
                v.extend_from_slice(&(b as u16).to_be_bytes());
            }
            v.extend_from_slice(&(sbn as u16).to_be_bytes());
            v.extend_from_slice(&(esi as u16).to_be_bytes());
            v.extend_from_slice(&data[start..start + len]);
            out.push(v);
        }
    }
    out
}
