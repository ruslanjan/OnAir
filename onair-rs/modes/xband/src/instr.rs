// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Instrument decoders of the links (port of core/src/xband/xband_instr.cpp), next to the packet builders
//! of the test signal. Packet layouts from SatDump's plugins jpss_support, eos_support, noaa_metop_support,
//! gcom_support, metopsg_support, landsat_support, proba_support, oceansat_support, kanopus_support and
//! dmsp_support (GPL-3.0, Copyright Aang23 and contributors), as the C++ has them.

use crate::cadu::{Demux, Header, Packet, pack10, pack12, parse_header, unpack10, unpack12};
use crate::ccsds::{RiceParams, rice_decode, rice_encode};
use crate::link::{Link, Profile};
use crate::oceansat_pn::OS_PN;
use crate::products::AvhrrCal;
use crate::store::Store;
use std::collections::BTreeMap;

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

// ------------------------------------------------------------------ VIIRS
pub struct ViirsCh {
    pub apid: u16,
    pub name: &'static str,
    pub um: f64,
    pub zw: [usize; 6],
    pub zh: usize,
    pub width: usize,
    pub os: [usize; 6],
    pub scale: u32,
    pub reference: i32,
    pub decim: usize,
}

const ZM: [usize; 6] = [640, 368, 592, 592, 368, 640];
const ZI: [usize; 6] = [1280, 736, 1184, 1184, 736, 1280];
const ZD: [usize; 6] = [784, 488, 760, 760, 488, 784];
const O3: [usize; 6] = [1, 2, 3, 3, 2, 1];
const O1: [usize; 6] = [1; 6];

const fn vc(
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

pub const VIIRS: [ViirsCh; 22] = [
    vc(804, "M1", 0.412, ZM, 16, 3200, O3, 8, 803, 1),
    vc(803, "M2", 0.445, ZM, 16, 3200, O3, 8, 802, 1),
    vc(802, "M3", 0.488, ZM, 16, 3200, O3, 8, 800, 1),
    vc(800, "M4", 0.555, ZM, 16, 3200, O3, 8, -1, 1),
    vc(801, "M5", 0.672, ZM, 16, 3200, O3, 8, 800, 1),
    vc(805, "M6", 0.746, ZM, 16, 3200, O1, 16, -1, 1),
    vc(806, "M7", 0.865, ZM, 16, 3200, O3, 8, -1, 1),
    vc(809, "M8", 1.24, ZM, 16, 3200, O1, 16, 808, 1),
    vc(807, "M9", 1.378, ZM, 16, 3200, O1, 16, -1, 1),
    vc(808, "M10", 1.61, ZM, 16, 3200, O1, 16, -1, 1),
    vc(810, "M11", 2.25, ZM, 16, 3200, O1, 16, 808, 1),
    vc(812, "M12", 3.7, ZM, 16, 3200, O1, 16, -1, 1),
    vc(811, "M13", 4.05, ZM, 16, 3200, O3, 8, -1, 1),
    vc(816, "M14", 8.55, ZM, 16, 3200, O1, 16, 815, 1),
    vc(815, "M15", 10.763, ZM, 16, 3200, O1, 16, -1, 1),
    vc(814, "M16", 12.013, ZM, 16, 3200, O1, 16, -1, 1),
    vc(818, "I1", 0.64, ZI, 32, 6400, O1, 16, -1, 1),
    vc(819, "I2", 0.865, ZI, 32, 6400, O1, 16, 818, 1),
    vc(820, "I3", 1.61, ZI, 32, 6400, O1, 16, 819, 1),
    vc(813, "I4", 3.74, ZI, 32, 6400, O1, 16, 812, 2),
    vc(817, "I5", 11.45, ZI, 32, 6400, O1, 16, 815, 2),
    vc(821, "DNB", 0.7, ZD, 16, 4064, O1, 2, -1, 1),
];

pub fn viirs_idx(apid: u16) -> Option<usize> {
    VIIRS.iter().position(|c| c.apid == apid)
}

const VIIRS_RICE: RiceParams = RiceParams {
    bits_per_sample: 15,
    block_size: 8,
    rsi_blocks: 128,
    preprocess: true,
    byte_align_rsi: false,
};

#[derive(Clone, Default)]
struct Seg {
    det: Vec<Vec<u16>>, // [line * 6 + zone], zw * os values
    done: bool,
}

struct Group {
    idx: usize,
    ch: Vec<Seg>,
}

struct ViirsDec {
    plane: [usize; 22],
    groups: BTreeMap<u64, Group>,
    cur_key: [u64; 22],
    have: [bool; 22],
    end_seq: [u32; 22],
    next_idx: usize,
    lines: u64,
}

impl ViirsDec {
    fn new(s: &mut Store) -> Self {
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
    fn make_seg(c: usize) -> Seg {
        let k = &VIIRS[c];
        let mut det = Vec::with_capacity(k.zh * 6);
        for _ in 0..k.zh {
            for z in 0..6 {
                det.push(vec![0u16; k.zw[z] * k.os[z]]);
            }
        }
        Seg { det, done: true }
    }
    fn finalize(&mut self, g: &mut Group, s: &mut Store) {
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
    fn flush_old(&mut self, s: &mut Store) {
        while self.groups.len() > 4 {
            let Some((&k, _)) = self.groups.iter().next() else {
                break;
            };
            if let Some(mut g) = self.groups.remove(&k) {
                self.finalize(&mut g, s);
            }
        }
    }
    fn flush_all(&mut self, s: &mut Store) {
        let keys: Vec<u64> = self.groups.keys().copied().collect();
        for k in keys {
            if let Some(mut g) = self.groups.remove(&k) {
                self.finalize(&mut g, s);
            }
        }
    }
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ MODIS
const MODIS_1KM_UM: [f64; 31] = [
    0.412, 0.443, 0.488, 0.531, 0.551, 0.667, 0.667, 0.678, 0.678, 0.748, 0.869, 0.905, 0.936,
    0.94, 3.75, 3.959, 3.959, 4.05, 4.465, 4.515, 1.375, 6.715, 7.325, 8.55, 9.73, 11.03, 12.02,
    13.335, 13.635, 13.935, 14.235,
];
const MODIS_1KM_NAME: [&str; 31] = [
    "8", "9", "10", "11", "12", "13L", "13H", "14L", "14H", "15", "16", "17", "18", "19", "20",
    "21", "22", "23", "24", "25", "26", "27", "28", "29", "30", "31", "32", "33", "34", "35", "36",
];
const MODIS_500_UM: [f64; 5] = [0.469, 0.555, 1.24, 1.64, 2.13];
const MODIS_250_UM: [f64; 2] = [0.645, 0.858];

struct ModisDec {
    p250: [usize; 2],
    p500: [usize; 5],
    p1k: [usize; 31],
    lines: usize,
    last_scan: i32,
    started: bool,
    bad: u64,
}

fn modis_csum(d: &[u16]) -> u16 {
    d.iter().fold(0u16, |c, &v| c.wrapping_add(v)) >> 4
}

impl ModisDec {
    fn new(s: &mut Store) -> Self {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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
    fn put(&self, pos: usize, off: usize, w: &[u16; 416], s: &mut Store) {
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

// ------------------------------------------------------------------ AVHRR (MetOp packets)
pub const APID_3A: u16 = 103;
pub const APID_3B: u16 = 104;
pub const AVHRR_USER: usize = 12960;
const AVHRR_DATA: usize = 14;
const AVHRR_FIRST: usize = 55;
pub const AVHRR_W: usize = 2048;
const AVHRR_WORDS: usize = (AVHRR_USER - AVHRR_DATA) * 8 / 10;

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

struct AvhrrDec {
    plane: [usize; 5],
    lines: usize,
    last_ms: Option<u32>,
    cal: AvhrrCal,
}

impl AvhrrDec {
    fn new(s: &mut Store) -> Self {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ AMSR2
struct Amsr2Dec {
    plane: [usize; 20],
    lines: usize,
    cur: usize,
}

impl Amsr2Dec {
    fn new(s: &mut Store) -> Self {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ Landsat TIRS
struct TirsDec {
    plane: [usize; 3],
    lines: [usize; 3],
}

const TIRS_PKT: usize = 5848;
const TIRS_WORDS: usize = (TIRS_PKT - 31) * 2 / 3;

impl TirsDec {
    fn new(s: &mut Store) -> Self {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ METimage
pub struct MetCfg {
    pub marker: u8,
    pub idx: usize,
    pub depth: u32,
    pub rev: bool,
}
const fn mc(marker: u8, idx: usize, depth: u32, rev: bool) -> MetCfg {
    MetCfg {
        marker,
        idx,
        depth,
        rev,
    }
}
pub const METIMAGE: [MetCfg; 20] = [
    mc(30, 0, 18, true),
    mc(28, 1, 18, true),
    mc(26, 2, 18, true),
    mc(25, 3, 17, true),
    mc(23, 4, 17, true),
    mc(24, 5, 17, true),
    mc(22, 6, 17, true),
    mc(4, 7, 17, false),
    mc(12, 8, 17, false),
    mc(8, 9, 17, false),
    mc(17, 10, 17, false),
    mc(15, 11, 18, false),
    mc(16, 12, 18, false),
    mc(20, 13, 18, false),
    mc(40, 14, 18, false),
    mc(39, 15, 18, false),
    mc(37, 16, 17, false),
    mc(34, 17, 17, false),
    mc(35, 18, 17, false),
    mc(33, 19, 17, false),
];
const MET_SUB: usize = 56;
const MET_SEG: usize = 58;
pub const MET_WIDTH: usize = MET_SUB * MET_SEG;
const MET_TRIM: usize = 56;

struct MetimageDec {
    plane: [usize; 20],
    wip: Vec<u16>,
    segs: usize,
    any: bool,
    line_count: u64,
}

fn unpack_bits(inp: &[u8], bits: u32, n: usize, out: &mut [u32]) {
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
    fn new(s: &mut Store) -> Self {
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
    fn flush(&mut self, s: &mut Store) {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ DMSP OLS (RTD frames)
pub const DMSP_SYNC: u64 = 0b1010110011111;
const OLS_W: usize = 490 * 15;

struct DmspDec {
    vis: usize,
    ir: usize,
    lines: usize,
    pos: usize,
    dir: u8,
    sync: usize,
    alarm_lines: u64,
    vrow: Vec<u16>,
    irow: Vec<u16>,
}

impl DmspDec {
    fn new(s: &mut Store) -> Self {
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
    fn flush_line(&mut self, s: &mut Store) {
        let a: Vec<u16> = self.vrow.iter().rev().copied().collect();
        let b: Vec<u16> = self.irow.iter().rev().copied().collect();
        s.plane_mut(self.vis).set_row(self.lines, &a);
        s.plane_mut(self.ir).set_row(self.lines, &b);
        self.vrow.fill(0);
        self.irow.fill(0);
    }
    /// A 150-bit frame (19 bytes), starting at the 13-bit sync word.
    fn frame(&mut self, f: &[u8], s: &mut Store) {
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

// ------------------------------------------------------------------ Proba-V VEGETATION (S-band, 12-bit lines)
struct VegSpec {
    apid: u16,
    frm: usize,
    width: usize,
}
const fn vs(apid: u16, frm: usize, width: usize) -> VegSpec {
    VegSpec { apid, frm, width }
}
const VEG: [VegSpec; 18] = [
    vs(290, 7818, 5200),
    vs(274, 7818, 5200),
    vs(322, 7818, 5200),
    vs(282, 1554, 1024),
    vs(298, 1554, 1024),
    vs(330, 1554, 1024),
    vs(289, 7818, 5200),
    vs(273, 7818, 5200),
    vs(321, 7818, 5200),
    vs(281, 1554, 1024),
    vs(297, 1554, 1024),
    vs(329, 1554, 1024),
    vs(292, 7818, 5200),
    vs(276, 7818, 5200),
    vs(324, 7818, 5200),
    vs(284, 1554, 1024),
    vs(300, 1554, 1024),
    vs(332, 1554, 1024),
];

struct VegDec {
    plane: [usize; 18],
    lines: [usize; 18],
}

impl VegDec {
    fn new(s: &mut Store) -> Self {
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
    fn packet(&mut self, p: &Packet, s: &mut Store) {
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

// ------------------------------------------------------------------ Oceansat-2 OCM (92220-byte frames)
pub const OCM_FRAME: usize = 92220;
pub const OCM_SYNC: u64 = 0b0000000111111011111000010011001101;
const OCM_W: usize = 4072;

fn ocm_mask() -> Vec<u8> {
    let pn = OS_PN.as_bytes();
    let mut mask = vec![0u8; 102_350];
    let (mut o, mut b, mut sh) = (0usize, 0, 0u8);
    'outer: for _ in 0..400 {
        for &c in pn.iter().take(2047) {
            sh = sh << 1 | (c - b'0');
            b += 1;
            if b == 8 {
                mask[o] = sh;
                o += 1;
                b = 0;
                if o >= mask.len() {
                    break 'outer;
                }
            }
        }
    }
    mask
}

fn ocm_derand(mask: &[u8], d: &mut [u8]) {
    for i in 0..59 {
        d[i] ^= 0xFF - mask[i + 2047 - 59];
    }
    for i in 59..OCM_FRAME {
        d[i] ^= 0xFF - mask[i - 59];
    }
}

const OCM_START: usize = 1889 + 964 * 15 + 2;

/// A frame of the test signal: the OCM reader's layout, randomised as the link sends it, the sync word over the first 34 bits.
pub fn ocm_frame(line: usize, mask: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; OCM_FRAME];
    let mut pos = OCM_START;
    let mut lb = vec![0u16; OCM_W * 10];
    for x in 0..OCM_W {
        for c in 0..8 {
            lb[x * 10 + c] = test_pixel(c, x, line);
        }
    }
    for i in (0..OCM_W * 10).step_by(2) {
        f[pos] = (lb[i] >> 4) as u8;
        f[pos + 1] = ((lb[i] & 15) << 4 | lb[i + 1] >> 8) as u8;
        f[pos + 2] = lb[i + 1] as u8;
        pos += 3;
    }
    ocm_derand(mask, &mut f);
    for i in 0..34 {
        let m = 0x80u8 >> (i & 7);
        if OCM_SYNC >> (33 - i) & 1 != 0 {
            f[i >> 3] |= m;
        } else {
            f[i >> 3] &= !m;
        }
    }
    f
}

pub struct OcmDec {
    plane: [usize; 8],
    lines: usize,
    pub mask: Vec<u8>,
}

impl OcmDec {
    fn new(s: &mut Store) -> Self {
        let mut plane = [0; 8];
        for (i, p) in plane.iter_mut().enumerate() {
            *p = s.add(&format!("OCM {}", i + 1), 0.0, OCM_W);
        }
        OcmDec {
            plane,
            lines: 0,
            mask: ocm_mask(),
        }
    }
    fn frame(&mut self, f: &[u8], s: &mut Store) {
        if f.len() < OCM_FRAME {
            return;
        }
        let mut d = f[..OCM_FRAME].to_vec();
        ocm_derand(&self.mask, &mut d);
        let mut pos = OCM_START;
        let mut lb = vec![0u16; OCM_W * 10];
        for i in (0..OCM_W * 10).step_by(2) {
            lb[i] = (d[pos] as u16) << 4 | (d[pos + 1] as u16) >> 4;
            lb[i + 1] = (d[pos + 1] as u16 & 15) << 8 | d[pos + 2] as u16;
            pos += 3;
        }
        let mut row = vec![0u16; OCM_W];
        for c in 0..8 {
            for (x, r) in row.iter_mut().enumerate() {
                *r = lb[x * 10 + c] << 4;
            }
            s.plane_mut(self.plane[c]).set_row(self.lines, &row);
        }
        self.lines += 1;
    }
}

// ------------------------------------------------------------------ Kanopus-V PMSS (1960-byte frames)
pub const PMSS_FRAME: usize = 1960;
const PMSS_LINES: usize = 495;
const PMSS_PX: usize = 1928;

struct KanopusDec {
    plane: [usize; 10],
    lines: usize,
    global: usize,
    cnt: bool,
    bad_cnt: u32,
    wip: Vec<u8>,
    wip_id: [u32; 16],
    images: u64,
    n_lines: [usize; 10],
}

impl KanopusDec {
    fn new(s: &mut Store) -> Self {
        let mut plane = [0; 10];
        for (i, p) in plane.iter_mut().enumerate().take(6) {
            *p = s.add(&format!("PSS swath {}", i + 1), 0.64, 1920);
        }
        for i in 0..4 {
            plane[6 + i] = s.add(&format!("MSS {}", i + 1), 0.0, 1920);
        }
        KanopusDec {
            plane,
            lines: 0,
            global: 0,
            cnt: false,
            bad_cnt: 0,
            wip: vec![0; PMSS_PX * PMSS_LINES],
            wip_id: [0; 16],
            images: 0,
            n_lines: [0; 10],
        }
    }
    fn frame(&mut self, f: &[u8], s: &mut Store) {
        if f.len() < PMSS_FRAME {
            return;
        }
        let mut counter = (((f[1946] as usize & 0xF) << 8) | f[1945] as usize) >> 1;
        if !self.cnt {
            if counter == (self.global + 1) % PMSS_LINES {
                self.cnt = true;
            } else {
                self.global = counter;
            }
        }
        if self.cnt {
            let orig = counter;
            counter = self.global + 1;
            self.global = counter;
            if orig != self.global {
                self.bad_cnt += 1;
            } else {
                self.bad_cnt = 0;
            }
            if self.bad_cnt > 2 {
                self.cnt = false;
            }
        }
        self.global %= PMSS_LINES;
        if !self.cnt {
            return;
        }
        let counter = self.global;
        let id = (f[1944] & 0xF) as usize;
        self.wip[PMSS_PX * counter..PMSS_PX * (counter + 1)].copy_from_slice(&f[16..16 + PMSS_PX]);
        self.wip_id[id] += 1;
        if counter == PMSS_LINES - 1 {
            let mut cid = 0;
            let mut best = 0;
            for (i, &n) in self.wip_id.iter().enumerate() {
                if n > best {
                    best = n;
                    cid = i;
                }
            }
            self.wip_id = [0; 16];
            let p = match cid {
                1..=6 => Some(cid - 1),
                7..=10 => Some(6 + cid - 7),
                _ => None,
            };
            if let Some(p) = p {
                let mut row = vec![0u16; 1920];
                for y in 30..493 {
                    for (x, r) in row.iter_mut().enumerate() {
                        *r = (self.wip[y * PMSS_PX + 4 + x] as u16) << 8;
                    }
                    s.plane_mut(self.plane[p]).set_row(self.n_lines[p], &row);
                    self.n_lines[p] += 1;
                }
                self.lines = self.n_lines.iter().copied().max().unwrap_or(0);
                self.images += 1;
            }
            self.wip.fill(0);
        }
    }
}

// ------------------------------------------------------------------ the instruments of a link
enum Dec {
    None,
    Viirs(Box<ViirsDec>),
    Modis(Box<ModisDec>),
    Avhrr(Box<AvhrrDec>),
    Amsr2(Box<Amsr2Dec>),
    Tirs(Box<TirsDec>),
    Metimage(Box<MetimageDec>),
    Dmsp(Box<DmspDec>),
    Veg(Box<VegDec>),
    Ocm(Box<OcmDec>),
    Kanopus(Box<KanopusDec>),
}

pub struct Instruments {
    profile: Profile,
    link: Link,
    pub store: Store,
    dec: Dec,
    demux: Vec<Demux>,
    pkts: Vec<Packet>,
    /// Packets per APID.
    pub apids: BTreeMap<u16, u64>,
    pub sat: String,
    pub scid: Option<u32>,
}

impl Instruments {
    pub fn new(profile: Profile) -> Self {
        let mut store = Store::default();
        use Profile::*;
        let dec = match profile {
            Npp | Jpss2 => Dec::Viirs(Box::new(ViirsDec::new(&mut store))),
            AquaAura | Terra => Dec::Modis(Box::new(ModisDec::new(&mut store))),
            MetopDump => Dec::Avhrr(Box::new(AvhrrDec::new(&mut store))),
            GcomW1 => Dec::Amsr2(Box::new(Amsr2Dec::new(&mut store))),
            LandsatX => Dec::Tirs(Box::new(TirsDec::new(&mut store))),
            MetopSg => Dec::Metimage(Box::new(MetimageDec::new(&mut store))),
            Dmsp => Dec::Dmsp(Box::new(DmspDec::new(&mut store))),
            ProbaS => Dec::Veg(Box::new(VegDec::new(&mut store))),
            Oceansat2 => Dec::Ocm(Box::new(OcmDec::new(&mut store))),
            Kanopus => Dec::Kanopus(Box::new(KanopusDec::new(&mut store))),
            _ => Dec::None,
        };
        Instruments {
            profile,
            link: *profile.link(),
            store,
            dec,
            demux: vec![Demux::default(); 64],
            pkts: Vec::new(),
            apids: BTreeMap::new(),
            sat: String::new(),
            scid: None,
        }
    }

    /// A CADU after `Cadu::decode`.
    pub fn frame(&mut self, c: &[u8]) {
        let Some(h): Option<Header> = parse_header(&self.link, c) else {
            return;
        };
        self.scid = Some(h.scid);
        if let Some(n) = self.profile.sat_name(h.scid) {
            self.sat = n.to_owned();
        }
        if let Dec::Avhrr(a) = &mut self.dec {
            a.cal.sat_index = if h.scid == 13 { 1 } else { 0 };
        }
        let m = self.link.mpdu;
        if m == 0 || !self.profile.wanted_vcid(h.vcid) || h.data + m > c.len() {
            return;
        }
        let mut pk = std::mem::take(&mut self.pkts);
        pk.clear();
        self.demux[(h.vcid & 63) as usize].push(
            &h,
            &c[h.data..h.data + m],
            !self.link.tm_frames,
            &mut pk,
        );
        for p in &pk {
            self.packet(p);
        }
        self.pkts = pk;
    }

    fn packet(&mut self, p: &Packet) {
        if self.apids.len() < 2048 || self.apids.contains_key(&p.apid) {
            *self.apids.entry(p.apid).or_insert(0) += 1;
        }
        let s = &mut self.store;
        match &mut self.dec {
            Dec::Viirs(d) if (800..=823).contains(&p.apid) => d.packet(p, s),
            Dec::Modis(d) if p.apid == 64 => d.packet(p, s),
            Dec::Avhrr(d) => d.packet(p, s),
            Dec::Amsr2(d) => d.packet(p, s),
            Dec::Tirs(d) => d.packet(p, s),
            Dec::Metimage(d) => d.packet(p, s),
            Dec::Veg(d) => d.packet(p, s),
            _ => {}
        }
    }

    /// A DMSP RTD frame (150 bits from the sync word).
    pub fn raw_frame(&mut self, f: &[u8]) {
        if let Dec::Dmsp(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }
    /// A 92220-byte Oceansat-2 frame, randomised.
    pub fn oceansat_frame(&mut self, f: &[u8]) {
        if let Dec::Ocm(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }
    /// A 1960-byte Kanopus-V PMSS frame.
    pub fn kanopus_frame(&mut self, f: &[u8]) {
        if let Dec::Kanopus(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }

    pub fn packets(&self) -> u64 {
        self.demux.iter().map(|d| d.packets).sum()
    }
    pub fn packets_dropped(&self) -> u64 {
        self.demux.iter().map(|d| d.dropped).sum()
    }
    pub fn lines(&self) -> u64 {
        match &self.dec {
            Dec::None => 0,
            Dec::Viirs(d) => d.lines,
            Dec::Modis(d) => d.lines as u64,
            Dec::Avhrr(d) => d.lines as u64 + d.last_ms.is_some() as u64,
            Dec::Amsr2(d) => d.lines as u64,
            Dec::Tirs(d) => d.lines.iter().copied().max().unwrap_or(0) as u64,
            Dec::Metimage(d) => d.line_count,
            Dec::Dmsp(d) => d.lines as u64,
            Dec::Veg(d) => d.lines.iter().copied().max().unwrap_or(0) as u64,
            Dec::Ocm(d) => d.lines as u64,
            Dec::Kanopus(d) => d.lines as u64,
        }
    }
    /// Frames of a MODIS packet that failed their checksum, Kanopus-V images.
    pub fn extra(&self) -> Option<(&'static str, u64)> {
        match &self.dec {
            Dec::Modis(d) => Some(("MODIS packets failing the checksum", d.bad)),
            Dec::Kanopus(d) => Some(("PMSS images", d.images)),
            _ => None,
        }
    }
    pub fn avhrr_cal(&self) -> Option<&AvhrrCal> {
        match &self.dec {
            Dec::Avhrr(d) => Some(&d.cal),
            _ => None,
        }
    }
    pub fn ocm_mask(&self) -> Option<&[u8]> {
        match &self.dec {
            Dec::Ocm(d) => Some(&d.mask),
            _ => None,
        }
    }
    /// The end of a pass: what is still buffered goes to the channels.
    pub fn finish(&mut self) {
        let s = &mut self.store;
        match &mut self.dec {
            Dec::Viirs(d) => d.flush_all(s),
            Dec::Metimage(d) if d.any => {
                d.flush(s);
                d.any = false;
            }
            _ => {}
        }
    }
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
    }
}

pub fn ocm_mask_table() -> Vec<u8> {
    ocm_mask()
}
