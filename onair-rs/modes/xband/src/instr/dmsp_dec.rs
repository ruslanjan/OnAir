// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Instrument decoders of the links (port of core/src/xband/xband_instr.cpp), next to the packet builders
// of the test signal. Packet layouts from SatDump's plugins jpss_support, eos_support, noaa_metop_support,
// gcom_support, metopsg_support, landsat_support, proba_support, oceansat_support, kanopus_support and
// dmsp_support (GPL-3.0, Copyright Aang23 and contributors), as the C++ has them.

use super::*;

/// An AVHRR packet (12960 bytes of user data): day, ms of day, ten-bit words from byte 14, the five channels interleaved from word 55.
pub fn avhrr_packet(
    day: u16,
    ms: u32,
    px: &dyn Fn(usize, usize) -> u16,
    extra: &[(usize, u16)],
) -> Vec<u8> {
    let mut u = vec![0u8; AVHRR_USER];
    u[0..2].copy_from_slice(&day.to_be_bytes());
    u[2..6].copy_from_slice(&ms.to_be_bytes());
    let mut w = vec![0u16; AVHRR_WORDS];
    for x in 0..AVHRR_W {
        for c in 0..5 {
            w[AVHRR_FIRST + x * 5 + c] = px(c, x) & 0x3FF;
        }
    }
    for &(i, v) in extra {
        if i < w.len() {
            w[i] = v & 0x3FF;
        }
    }
    pack10(&w, &mut u[AVHRR_DATA..]);
    u
}

impl AvhrrDec {
    pub(super) fn new(s: &mut Store) -> Self {
        const UM: [f64; 5] = [0.63, 0.865, 1.6, 10.8, 12.0];
        let mut plane = [0; 5];
        for i in 0..5 {
            plane[i] = s.add(&format!("AVHRR {}", i + 1), UM[i], AVHRR_W);
        }
        AvhrrDec {
            plane,
            lines: 0,
            last_ms: None,
            cal: AvhrrCal::default(),
        }
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        if (p.apid != APID_3A && p.apid != APID_3B) || p.data.len() < AVHRR_USER {
            return;
        }
        let ms = u32::from_be_bytes([p.data[2], p.data[3], p.data[4], p.data[5]]);
        if let Some(last) = self.last_ms {
            if ms >= last && ms - last < 3_600_000 {
                self.lines += (((ms - last + 83) / 167) as usize).max(1);
            } else {
                self.lines += 1;
            }
        }
        self.last_ms = Some(ms);
        let y = self.lines;
        let mut w = vec![0u16; AVHRR_WORDS];
        unpack10(&p.data[AVHRR_DATA..], AVHRR_WORDS, &mut w);
        let mut row = vec![0u16; AVHRR_W];
        for c in 0..5 {
            for (x, r) in row.iter_mut().enumerate() {
                *r = w[AVHRR_FIRST + x * 5 + c] << 6;
            }
            s.plane_mut(self.plane[c]).set_row(y, &row);
        }
        // on-board targets: PRT counts, 10 black body and space views of channels 3b / 4 / 5 (SatDump's avhrr_reader)
        self.cal.set_line(y, p.apid == APID_3B, &w);
    }
}

impl Amsr2Dec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut plane = [0; 20];
        for (i, p) in plane.iter_mut().enumerate() {
            *p = s.add(&format!("AMSR2 {}", i + 1), 0.0, 243);
        }
        Amsr2Dec {
            plane,
            lines: 0,
            cur: 0,
        }
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        if p.apid != 1576 || p.data.len() < 1018 {
            return;
        }
        if self.cur < 20 {
            for i in 0..25 {
                for c in 0..20 {
                    let off = 10 + 2 * (i * 20 + c);
                    let mut v = (p.data[off] as u16) << 8 | p.data[off + 1] as u16;
                    let sign = (v >> 11) & 1 != 0;
                    v &= 0x7FF;
                    if !sign {
                        v += 2048;
                    }
                    let px = self.cur * 25 + i;
                    if px < 243 {
                        s.plane_mut(self.plane[c]).set_pixel(self.lines, px, v << 4);
                    }
                }
            }
        }
        self.cur += 1;
        if p.seq_flag == 1 {
            self.lines += 1;
            self.cur = 0;
        }
    }
}

impl TirsDec {
    pub(super) fn new(s: &mut Store) -> Self {
        const UM: [f64; 3] = [10.9, 12.0, 12.0];
        let mut plane = [0; 3];
        for i in 0..3 {
            plane[i] = s.add(&format!("TIRS {}", i + 1), UM[i], 1280);
        }
        TirsDec {
            plane,
            lines: [0; 3],
        }
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        if !(1792..=1794).contains(&p.apid) || p.data.len() < TIRS_PKT {
            return;
        }
        let r = (p.apid - 1792) as usize;
        let mut w = vec![0u16; TIRS_WORDS];
        unpack12(&p.data[31..], TIRS_WORDS, &mut w);
        // the first of the three detector rows (the C++ read all three and kept the first)
        let mut row = vec![0u16; 1280];
        for i in 0..640 {
            row[i * 2] = w[i] << 4;
            row[i * 2 + 1] = w[1941 + i] << 4;
        }
        s.plane_mut(self.plane[r]).set_row(self.lines[r], &row);
        self.lines[r] += 1;
    }
}

pub fn tirs_packet(line: usize) -> Vec<u8> {
    let mut w = vec![0u16; TIRS_WORDS];
    for i in 0..640 {
        w[i] = test_pixel(0, i * 2, line);
        w[1941 + i] = test_pixel(0, i * 2 + 1, line);
    }
    let mut d = vec![0u8; TIRS_PKT];
    pack12(&w, &mut d[31..]);
    d
}

pub(super) const fn mc(marker: u8, idx: usize, depth: u32, rev: bool) -> MetCfg {
    MetCfg {
        marker,
        idx,
        depth,
        rev,
    }
}

pub(super) fn unpack_bits(inp: &[u8], bits: u32, n: usize, out: &mut [u32]) {
    let (mut sr, mut have, mut b) = (0u64, 0u32, 0usize);
    for o in out.iter_mut().take(n) {
        while have < bits {
            sr = sr << 8 | inp.get(b).copied().unwrap_or(0) as u64;
            b += 1;
            have += 8;
        }
        *o = ((sr >> (have - bits)) & ((1u64 << bits) - 1)) as u32;
        have -= bits;
    }
}

impl MetimageDec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut plane = [0; 20];
        for (i, p) in plane.iter_mut().enumerate() {
            *p = s.add(&format!("METimage {}", i + 1), 0.0, MET_WIDTH - MET_TRIM);
        }
        MetimageDec {
            plane,
            wip: vec![0; 20 * 24 * MET_WIDTH],
            segs: 0,
            any: false,
            line_count: 0,
        }
    }
    pub(super) fn flush(&mut self, s: &mut Store) {
        for c in 0..20 {
            for l in 0..24 {
                let r = &mut self.wip[(c * 24 + l) * MET_WIDTH..(c * 24 + l + 1) * MET_WIDTH];
                r.reverse();
                s.plane_mut(self.plane[c])
                    .set_row(self.segs * 24 + l, &r[MET_TRIM..]);
                r.fill(0);
            }
        }
        self.segs += 1;
        self.line_count += 24;
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        if (p.apid != 1443 && p.apid != 1444) || p.data.len() < 21 {
            return;
        }
        let ch = p.data[15];
        let offset = (p.data[19] as usize) << 8 | p.data[20] as usize;
        if offset == 0 && ch == 30 {
            if self.any {
                self.flush(s);
            }
            self.any = true;
        }
        let Some(c) = METIMAGE.iter().find(|c| c.marker == ch) else {
            return;
        };
        if offset + MET_SUB > MET_WIDTH {
            return;
        }
        let bytes = if c.depth == 17 { 2975 } else { 3150 };
        if 44 + bytes > p.data.len() {
            return;
        }
        let mut vals = [0u32; 1400];
        unpack_bits(&p.data[44..], c.depth, 1400, &mut vals);
        for i in 0..MET_SUB {
            for l in 0..24 {
                let v = vals[i * 25 + 1 + if c.rev { 23 - l } else { l }] >> (c.depth - 16);
                self.wip[(c.idx * 24 + l) * MET_WIDTH + offset + i] = v as u16;
            }
        }
    }
}

/// One METimage packet of the test signal: channel `c`, packet `pk` of a segment (24 lines from `seg` * 24).
pub fn metimage_packet(c: usize, pk: usize, seg: usize) -> Vec<u8> {
    let cfg = &METIMAGE[c];
    let depth = cfg.depth;
    let mut d = vec![0u8; if depth == 17 { 3027 - 6 } else { 3202 - 6 }];
    d[15] = cfg.marker;
    let offset = pk * MET_SUB;
    d[19] = (offset >> 8) as u8;
    d[20] = offset as u8;
    let mut vals = vec![0u32; 1400];
    for i in 0..MET_SUB {
        for l in 0..24 {
            // rows are reversed left to right after reassembly, and 56 columns trimmed
            let plane_x = MET_WIDTH as i64 - 1 - (offset + i) as i64 - MET_TRIM as i64;
            let v = if plane_x >= 0 {
                test_pixel(c, plane_x as usize, seg * 24 + l)
            } else {
                0
            };
            vals[i * 25 + 1 + if cfg.rev { 23 - l } else { l }] = (v as u32) << (depth - 12);
        }
    }
    let (mut sr, mut have, mut o) = (0u64, 0u32, 44usize);
    for v in vals {
        sr = sr << depth | v as u64;
        have += depth;
        while have >= 8 && o < d.len() {
            d[o] = (sr >> (have - 8)) as u8;
            o += 1;
            have -= 8;
        }
    }
    d
}

impl DmspDec {
    pub(super) fn new(s: &mut Store) -> Self {
        DmspDec {
            vis: s.add("OLS visible", 0.65, OLS_W),
            ir: s.add("OLS infrared", 11.0, OLS_W),
            lines: 0,
            pos: 0,
            dir: 0,
            sync: 0,
            alarm_lines: 0,
            vrow: vec![0; OLS_W],
            irow: vec![0; OLS_W],
        }
    }
    pub(super) fn flush_line(&mut self, s: &mut Store) {
        let a: Vec<u16> = self.vrow.iter().rev().copied().collect();
        let b: Vec<u16> = self.irow.iter().rev().copied().collect();
        s.plane_mut(self.vis).set_row(self.lines, &a);
        s.plane_mut(self.ir).set_row(self.lines, &b);
        self.vrow.fill(0);
        self.irow.fill(0);
    }
    /// A 150-bit frame (19 bytes), starting at the 13-bit sync word.
    pub(super) fn frame(&mut self, f: &[u8], s: &mut Store) {
        if f.len() < 19 {
            return;
        }
        let mut w = [0u8; 19];
        for i in 0..19 {
            w[i] = (f[i] << 6) | if i < 18 { f[i + 1] >> 2 } else { 0 };
        }
        let mut matched = 0;
        for (i, &wi) in w.iter().enumerate().take(13).skip(1) {
            let (mut code, mut v) = (if i & 1 == 0 { 0x07u8 } else { 0xFB }, wi);
            for _ in 1..9 {
                if v & 1 == code & 1 {
                    matched += 1;
                }
                v >>= 1;
                code >>= 1;
            }
        }
        if matched > 70 && (self.alarm_lines == 0 || self.pos > 400) {
            self.dir = (w[15] >> 2) & 1;
            self.sync = ((w[13] & 0xFC) as usize) | (w[14] >> 6) as usize;
            self.pos = 0;
            if self.alarm_lines > 0 {
                self.flush_line(s);
                self.lines += 1;
            }
            self.alarm_lines += 1;
            return;
        }
        if w[1] == 0 && w[2] == 0 {
            return;
        }
        if self.alarm_lines == 0 || self.pos >= 490 {
            return;
        }
        let mut fine = [0u8; 15];
        let mut smooth = [0u8; 15];
        for i in 0..15 {
            fine[i] = w[1 + i] & 0xFC;
        }
        for k in 0..3 {
            let a = 1 + k * 5;
            let v = (w[a] & 3) << 6 | (w[a + 1] & 3) << 4 | (w[a + 2] & 3) << 2 | (w[a + 3] & 3);
            for i in 0..5 {
                smooth[k * 5 + i] = v;
            }
        }
        let shift = (self.sync / 10) as i64;
        for i in 0..15 {
            if self.dir == 0 {
                let px = (self.pos * 15 + i) as i64 - shift;
                if px > 0 && (px as usize) < OLS_W {
                    self.vrow[px as usize] = (fine[i] as u16) << 8;
                    self.irow[px as usize] = (smooth[i] as u16) << 8;
                }
            } else {
                let px = (self.pos * 15) as i64 - i as i64 - shift;
                if px > 0 && (px as usize) < OLS_W {
                    self.vrow[OLS_W - 1 - px as usize] = (fine[14 - i] as u16) << 8;
                    self.irow[OLS_W - 1 - px as usize] = (smooth[14 - i] as u16) << 8;
                }
            }
        }
        self.pos += 1;
    }
}

/// The bits of one OLS line of the test signal: an alarm (line start) frame and 490 pixel frames.
pub fn dmsp_line_bits(line: usize, bits: &mut Vec<u8>) {
    let frame = |bits: &mut Vec<u8>, words: &[u8; 16]| {
        let start = bits.len();
        for i in (0..13).rev() {
            bits.push((DMSP_SYNC >> i & 1) as u8);
        }
        bits.push(0);
        for &wd in &words[1..16] {
            for k in (0..8).rev() {
                bits.push(wd >> k & 1);
            }
        }
        while bits.len() - start < 150 {
            bits.push(0);
        }
    };
    let mut alarm = [0u8; 16];
    for (i, a) in alarm.iter_mut().enumerate().take(13).skip(1) {
        *a = if i & 1 == 0 { 0x07 } else { 0xFB };
    }
    frame(bits, &alarm);
    for pos in 0..490 {
        let mut w = [0u8; 16];
        for i in 0..15 {
            w[1 + i] = (((test_pixel(0, pos * 15 + i, line) >> 6) & 63) << 2) as u8;
        }
        for k in 0..3 {
            let v = (test_pixel(1, pos * 15 + k * 5, line) >> 4) as u8;
            let a = 1 + k * 5;
            w[a] |= (v >> 6) & 3;
            w[a + 1] |= (v >> 4) & 3;
            w[a + 2] |= (v >> 2) & 3;
            w[a + 3] |= v & 3;
        }
        w[1] |= 1;
        frame(bits, &w);
    }
}

pub(super) const fn vs(apid: u16, frm: usize, width: usize) -> VegSpec {
    VegSpec { apid, frm, width }
}

impl VegDec {
    pub(super) fn new(s: &mut Store) -> Self {
        const G: [&str; 3] = ["VEG-1", "VEG-2", "VEG-3"];
        let mut plane = [0; 18];
        for i in 0..18 {
            plane[i] = s.add(&format!("{} {}", G[i / 6], i % 6 + 1), 0.0, VEG[i].width);
        }
        VegDec {
            plane,
            lines: [0; 18],
        }
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        let Some(i) = VEG.iter().position(|v| v.apid == p.apid) else {
            return;
        };
        let sp = &VEG[i];
        if p.data.len() < sp.frm {
            return;
        }
        let mut w = vec![0u16; sp.width];
        unpack12(&p.data[18..], sp.width, &mut w);
        for v in &mut w {
            *v <<= 4;
        }
        s.plane_mut(self.plane[i]).set_row(self.lines[i], &w);
        self.lines[i] += 1;
    }
}

pub fn veg_packet(line: usize) -> Vec<u8> {
    let mut d = vec![0u8; 7818];
    let w: Vec<u16> = (0..5200).map(|x| test_pixel(0, x, line)).collect();
    pack12(&w, &mut d[18..]);
    d
}
