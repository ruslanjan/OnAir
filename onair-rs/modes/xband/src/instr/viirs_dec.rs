// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Instrument decoders of the links (port of core/src/xband/xband_instr.cpp), next to the packet builders
// of the test signal. Packet layouts from SatDump's plugins jpss_support, eos_support, noaa_metop_support,
// gcom_support, metopsg_support, landsat_support, proba_support, oceansat_support, kanopus_support and
// dmsp_support (GPL-3.0, Copyright Aang23 and contributors), as the C++ has them.

use super::*;

/// The test picture: two waves over a ramp, different per channel (a wrong channel or an off-by-one line shows).
pub fn test_pixel(ch: usize, x: usize, y: usize) -> u16 {
    let (ch, x, y) = (ch as i64, x as i64, y as i64);
    let v = (x * 3
        + y * (ch + 2) * 5
        + (ch * 311) % 997
        + if (x / 16 + y / 8) & 1 != 0 { 200 } else { 0 }
        + (((x * x * (ch + 3) + y * y * 7) >> 4) & 63))
        & 4095;
    v as u16
}

pub(super) const fn vc(
    apid: u16,
    name: &'static str,
    um: f64,
    zw: [usize; 6],
    zh: usize,
    width: usize,
    os: [usize; 6],
    scale: u32,
    reference: i32,
    decim: usize,
) -> ViirsCh {
    ViirsCh {
        apid,
        name,
        um,
        zw,
        zh,
        width,
        os,
        scale,
        reference,
        decim,
    }
}

pub fn viirs_idx(apid: u16) -> Option<usize> {
    VIIRS.iter().position(|c| c.apid == apid)
}

impl ViirsDec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut plane = [0; 22];
        for (i, c) in VIIRS.iter().enumerate() {
            plane[i] = s.add(&format!("VIIRS {}", c.name), c.um, c.width);
        }
        ViirsDec {
            plane,
            groups: BTreeMap::new(),
            cur_key: [0; 22],
            have: [false; 22],
            end_seq: [0; 22],
            next_idx: 0,
            lines: 0,
        }
    }
    pub(super) fn make_seg(c: usize) -> Seg {
        let k = &VIIRS[c];
        let mut det = Vec::with_capacity(k.zh * 6);
        for _ in 0..k.zh {
            for z in 0..6 {
                det.push(vec![0u16; k.zw[z] * k.os[z]]);
            }
        }
        Seg { det, done: true }
    }
    pub(super) fn finalize(&mut self, g: &mut Group, s: &mut Store) {
        // the differential channels hold the difference from their reference channel, in this order
        const ORDER: [u16; 11] = [801, 802, 803, 804, 809, 810, 816, 819, 820, 813, 817];
        for a in ORDER {
            let Some(c) = viirs_idx(a) else { continue };
            let Some(r) = viirs_idx(VIIRS[c].reference as u16) else {
                continue;
            };
            if !g.ch[c].done {
                continue;
            }
            if !g.ch[r].done {
                g.ch[c].done = false;
                continue;
            }
            let k = &VIIRS[c];
            let dec = k.decim;
            let rs = g.ch[r].clone();
            for l in 0..k.zh {
                for z in 0..6 {
                    let d = &mut g.ch[c].det[l * 6 + z];
                    let Some(rd) = rs.det.get((l / dec) * 6 + z) else {
                        continue;
                    };
                    for x in 0..k.zw[z].min(d.len()) {
                        if x / dec >= rd.len() {
                            break;
                        }
                        d[x] = (d[x] as i32 + rd[x / dec] as i32 - 16383).clamp(0, 65535) as u16;
                    }
                }
            }
        }
        for (c, k) in VIIRS.iter().enumerate() {
            if !g.ch[c].done {
                continue;
            }
            let mut row = vec![0u16; k.width];
            for l in 0..k.zh {
                let mut w = 0;
                for z in 0..6 {
                    let d = &g.ch[c].det[l * 6 + z];
                    for &v in d.iter().take(k.zw[z]) {
                        if w < row.len() {
                            row[w] = (v as u32 * k.scale).min(65535) as u16;
                        }
                        w += 1;
                    }
                }
                s.plane_mut(self.plane[c])
                    .set_row(g.idx * k.zh + (k.zh - 1 - l), &row);
                self.lines += 1;
            }
        }
    }
    pub(super) fn flush_old(&mut self, s: &mut Store) {
        while self.groups.len() > 4 {
            let Some((&k, _)) = self.groups.iter().next() else {
                break;
            };
            if let Some(mut g) = self.groups.remove(&k) {
                self.finalize(&mut g, s);
            }
        }
    }
    pub(super) fn flush_all(&mut self, s: &mut Store) {
        let keys: Vec<u64> = self.groups.keys().copied().collect();
        for k in keys {
            if let Some(mut g) = self.groups.remove(&k) {
                self.finalize(&mut g, s);
            }
        }
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        let Some(c) = viirs_idx(p.apid) else { return };
        let k = &VIIRS[c];
        if p.seq_flag == 1 {
            if p.data.len() < 12 {
                return;
            }
            let key = p.data[..8].iter().fold(0u64, |a, &b| a << 8 | b as u64);
            if !self.groups.contains_key(&key) {
                let g = Group {
                    idx: self.next_idx,
                    ch: vec![Seg::default(); 22],
                };
                self.next_idx += 1;
                self.groups.insert(key, g);
                self.flush_old(s);
            }
            if let Some(g) = self.groups.get_mut(&key) {
                g.ch[c] = Self::make_seg(c);
            }
            self.cur_key[c] = key;
            self.have[c] = true;
            self.end_seq[c] = p.seq as u32 + p.data[8] as u32 + 2;
            return;
        }
        if !self.have[c] || p.seq as u32 > self.end_seq[c] {
            return;
        }
        let Some(g) = self.groups.get_mut(&self.cur_key[c]) else {
            return;
        };
        let sg = &mut g.ch[c];
        if p.data.len() < 96 || sg.det.is_empty() {
            return;
        }
        let det = p.data[19] as usize;
        if det >= k.zh {
            return;
        }
        let pat = u32::from_be_bytes([p.data[20], p.data[21], p.data[22], p.data[23]]);
        let mut off = 88usize;
        for z in 0..6 {
            if off >= p.data.len() || p.data.len() - off < 8 {
                break;
            }
            let d = &p.data[off..];
            let fill = d[0] as i64;
            let co = (d[2] as usize) << 8 | d[3] as usize;
            let mut sz = co as i64 - 4;
            if sz <= 0 {
                continue;
            }
            if co + 8 > d.len() {
                continue;
            }
            let sw = u32::from_be_bytes([d[co + 4], d[co + 5], d[co + 6], d[co + 7]]);
            let mut fs = fill;
            while fs % 8 != 0 {
                fs -= 1;
            }
            let bytes = sz - fs / 8;
            if bytes >= 0 && bytes <= sz {
                sz = bytes + 1;
            }
            if sz > 8 && (sw == pat || sw == 0xC000_FFEE) {
                let n = (sz - 1) as usize;
                let out = &mut sg.det[det * 6 + z];
                let v = rice_decode(&d[4..(4 + n).min(d.len())], &VIIRS_RICE, out.len());
                out[..v.len()].copy_from_slice(&v);
                let os = k.os[z];
                if os > 1 {
                    for x in (0..k.zw[z] * os).step_by(os) {
                        let sum: u32 = out[x..x + os].iter().map(|&v| v as u32).sum();
                        out[x / os] = (sum / os as u32) as u16;
                    }
                }
            }
            off += co + 8;
        }
    }
}

pub fn viirs_segment_header(time: &[u8; 8], n: usize) -> Vec<u8> {
    let mut h = vec![0u8; 32];
    h[..8].copy_from_slice(time);
    h[8] = n as u8;
    h
}

/// One detector line as a VIIRS body packet: the zones hold zw * os samples, the sync word follows each zone.
pub fn viirs_body(det: usize, sync: u32, zones: &[Vec<u16>]) -> Vec<u8> {
    let mut p = vec![0u8; 88];
    p[19] = det as u8;
    p[20..24].copy_from_slice(&sync.to_be_bytes());
    for z in zones {
        let enc = rice_encode(z, &VIIRS_RICE);
        let co = 4 + enc.len() + 3;
        let at = p.len();
        p.resize(at + co + 8, 0);
        p[at] = 16;
        p[at + 2] = (co >> 8) as u8;
        p[at + 3] = co as u8;
        p[at + 4..at + 4 + enc.len()].copy_from_slice(&enc);
        p[at + co + 4..at + co + 8].copy_from_slice(&sync.to_be_bytes());
    }
    p
}

pub(super) fn modis_csum(d: &[u16]) -> u16 {
    d.iter().fold(0u16, |c, &v| c.wrapping_add(v)) >> 4
}

impl ModisDec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut d = ModisDec {
            p250: [0; 2],
            p500: [0; 5],
            p1k: [0; 31],
            lines: 0,
            last_scan: -1,
            started: false,
            bad: 0,
        };
        for i in 0..2 {
            d.p250[i] = s.add(&format!("MODIS {}", i + 1), MODIS_250_UM[i], 1354 * 4);
        }
        for i in 0..5 {
            d.p500[i] = s.add(&format!("MODIS {}", i + 3), MODIS_500_UM[i], 1354 * 2);
        }
        for i in 0..31 {
            d.p1k[i] = s.add(
                &format!("MODIS {}", MODIS_1KM_NAME[i]),
                MODIS_1KM_UM[i],
                1354,
            );
        }
        d
    }
    pub(super) fn packet(&mut self, p: &Packet, s: &mut Store) {
        if p.data.len() < 12 {
            return;
        }
        let typ = (p.data[8] >> 4) & 7;
        let scan = ((p.data[8] >> 1) & 7) as i32;
        let calib = p.data[9] >> 7 != 0;
        let pos1 = ((p.data[9] as usize & 0x7F) << 4) | (p.data[10] as usize >> 4);
        let mut w = [0u16; 416];
        if typ == 0 {
            if p.data.len() < 636 {
                return;
            }
            unpack12(&p.data[12..], 416, &mut w);
            if modis_csum(&w[..415]) != w[415] {
                self.bad += 1;
                return;
            }
            if calib || pos1 > 1354 || pos1 == 0 {
                return;
            }
            let pos = pos1 - 1;
            if pos == 0 && p.seq_flag == 1 && self.last_scan != scan {
                if self.started {
                    self.lines += 10;
                }
                self.started = true;
            }
            self.last_scan = scan;
            if !self.started {
                return;
            }
            if p.seq_flag == 1 {
                self.put(pos, 5, &w, s);
            } else if p.seq_flag == 2 {
                self.put(pos, 0, &w, s);
            }
        } else if typ == 1 {
            if p.data.len() < 270 {
                return;
            }
            unpack12(&p.data[12..], 172, &mut w);
            if modis_csum(&w[..171]) != w[171] {
                self.bad += 1;
                return;
            }
            if calib || pos1 > 1354 || pos1 == 0 {
                return;
            }
            let pos = pos1 - 1;
            if pos == 0 && self.last_scan != scan {
                if self.started {
                    self.lines += 10;
                }
                self.started = true;
            }
            self.last_scan = scan;
            if !self.started {
                return;
            }
            for i in 0..17 {
                for f in 0..10 {
                    s.plane_mut(self.p1k[14 + i]).set_pixel(
                        self.lines + f,
                        pos,
                        w[(9 - f) * 17 + i] << 4,
                    );
                }
            }
        }
    }
    pub(super) fn put(&self, pos: usize, off: usize, w: &[u16; 416], s: &mut Store) {
        let base = self.lines + off;
        for c in 0..2 {
            for i in 0..4 {
                for y in 0..4 {
                    for f in 0..5 {
                        s.plane_mut(self.p250[c]).set_pixel(
                            (base + f) * 4 + (3 - y),
                            pos * 4 + i,
                            w[(4 - f) * 83 + if c == 0 { 0 } else { 16 } + i * 4 + y] << 4,
                        );
                    }
                }
            }
        }
        for c in 0..5 {
            for i in 0..2 {
                for y in 0..2 {
                    for f in 0..5 {
                        s.plane_mut(self.p500[c]).set_pixel(
                            (base + f) * 2 + (1 - y),
                            pos * 2 + i,
                            w[(4 - f) * 83 + 32 + c * 4 + i * 2 + y] << 4,
                        );
                    }
                }
            }
        }
        for i in 0..31 {
            for f in 0..5 {
                s.plane_mut(self.p1k[i])
                    .set_pixel(base + f, pos, w[(4 - f) * 83 + 52 + i] << 4);
            }
        }
    }
}

/// A MODIS day packet of the test signal (636 bytes of packet data).
pub fn modis_day_packet(scan: usize, pos1: usize, part_two: bool, line: usize) -> Vec<u8> {
    let mut p = vec![0u8; 636];
    p[8] = (scan << 1) as u8;
    p[9] = (pos1 >> 4) as u8;
    p[10] = ((pos1 & 15) << 4) as u8;
    let mut w = [0u16; 416];
    let off = if part_two { 0 } else { 5 };
    for f in 0..5 {
        let base = (4 - f) * 83;
        let ln = line + off + f;
        for c in 0..2 {
            for i in 0..4 {
                for y in 0..4 {
                    w[base + if c == 0 { 0 } else { 16 } + i * 4 + y] =
                        test_pixel(c, (pos1 - 1) * 4 + i, ln * 4 + (3 - y));
                }
            }
        }
        for c in 0..5 {
            for i in 0..2 {
                for y in 0..2 {
                    w[base + 32 + c * 4 + i * 2 + y] =
                        test_pixel(2 + c, (pos1 - 1) * 2 + i, ln * 2 + (1 - y));
                }
            }
        }
        for c in 0..31 {
            w[base + 52 + c] = test_pixel(7 + c, pos1 - 1, ln);
        }
    }
    w[415] = modis_csum(&w[..415]);
    pack12(&w, &mut p[12..]);
    p
}
