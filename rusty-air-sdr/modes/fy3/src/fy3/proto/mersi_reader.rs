// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 (Fengyun-3 polar orbit) AHRPT and MPT, the layers above the demodulator, both directions
// (port of core/src/fy3/fy3_proto.cpp). The instrument formats follow SatDump's fengyun3 plug-in
// (GPL-3.0-or-later, Aang23 and contributors, https://github.com/SatDump/SatDump,
// plugins/fengyun3_support): the frame layouts, sync words and field positions are its findings;
// the code is written for RustyAirSDR.

use super::*;

impl FrameSync {
    pub fn new(sync: u64, sync_bits: usize, frame_bits: usize) -> Self {
        FrameSync {
            sync,
            sync_bits,
            frame_bits,
            mask: if sync_bits >= 64 {
                !0
            } else {
                (1u64 << sync_bits) - 1
            },
            shift: 0,
            inside: false,
            cur: Vec::new(),
            nbits: 0,
            acc: 0,
        }
    }
    #[inline]
    pub(super) fn bit(&mut self, bit: u8) {
        self.acc = self.acc << 1 | bit;
        self.nbits += 1;
        if self.nbits.is_multiple_of(8) {
            self.cur.push(self.acc);
        }
    }
    /// Bytes in; each complete frame to `cb`. A new sync word inside a frame ends the old one padded.
    pub fn push(&mut self, d: &[u8], cb: &mut impl FnMut(&[u8])) {
        for &byte in d {
            for k in (0..8).rev() {
                let bit = byte >> k & 1;
                self.shift = (self.shift << 1 | bit as u64) & self.mask;
                if self.inside {
                    self.bit(bit);
                    if self.nbits == self.frame_bits {
                        cb(&self.cur);
                        self.inside = false;
                        self.cur.clear();
                    }
                }
                if self.shift == self.sync {
                    if self.inside {
                        self.cur.resize(self.frame_bits / 8, 0);
                        cb(&self.cur);
                    }
                    self.inside = true;
                    self.cur.clear();
                    self.nbits = 0;
                    self.acc = 0;
                    for s in (0..self.sync_bits).rev() {
                        self.bit((self.sync >> s & 1) as u8);
                    }
                }
            }
        }
    }
    /// Lost data: zeros stand in for it, so a frame in progress stays the right length.
    pub fn gap(&mut self, bytes: usize, cb: &mut impl FnMut(&[u8])) {
        self.shift = 0;
        if !self.inside {
            return;
        }
        let room = self.frame_bits - self.nbits;
        if bytes * 8 >= room {
            self.cur.resize(self.frame_bits / 8, 0);
            cb(&self.cur);
            self.inside = false;
            self.cur.clear();
            self.nbits = 0;
            return;
        }
        for _ in 0..bytes * 8 {
            self.bit(0);
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) const fn mc(
    ch250: usize,
    ch1000: usize,
    width250: usize,
    head_bits: usize,
    scan250_bits: usize,
    scan1000_bits: usize,
    img_byte: usize,
    ms_scale: f64,
    time3g: bool,
) -> MersiCfg {
    MersiCfg {
        ch250,
        ch1000,
        width250,
        head_bits,
        scan250_bits,
        scan1000_bits,
        img_byte,
        img_bit: 6,
        ms_scale,
        time3g,
    }
}

pub fn mersi_cfg(inst: Inst) -> &'static MersiCfg {
    match inst {
        Inst::Mersi2 => &MERSI2,
        Inst::Mersi3 => &MERSI3,
        Inst::MersiLL => &MERSILL,
        Inst::MersiRM => &MERSIRM,
        _ => &MERSI1,
    }
}

impl MersiReader {
    pub fn new(inst: Inst) -> Self {
        let cfg = mersi_cfg(inst);
        let w = cfg.width250 / 4;
        MersiReader {
            cfg,
            sh_head: 0,
            sh_scan: 0,
            cur: Vec::new(),
            cur_bits: 0,
            cur_size: 0,
            byte_acc: 0,
            inside: false,
            was_head: false,
            last_time: 0.0,
            scan: None,
            scan_time: 0.0,
            acc: vec![0; cfg.ch250 * 10 * w],
            cnt: vec![0; cfg.ch250 * 10],
            scans: 0,
            lines: 0,
        }
    }

    pub(super) fn grid(&self) -> usize {
        self.cfg.width250 / 4
    }

    #[inline]
    pub(super) fn take_bit(&mut self, bit: u8, out: &mut Vec<MersiRow>) {
        self.byte_acc = self.byte_acc << 1 | bit;
        self.cur_bits += 1;
        if self.cur_bits.is_multiple_of(8) {
            self.cur.push(self.byte_acc);
        }
        if self.cur_bits == 80 && !self.was_head && self.cur.len() >= 2 {
            // the marker says which kind of scan line this is: its length
            let marker = (self.cur[0] as usize) << 2 | (self.cur[1] as usize) >> 6;
            self.cur_size = if self.cfg.ch250 > 0 && marker < self.cfg.ch250 * 40 {
                self.cfg.scan250_bits
            } else {
                self.cfg.scan1000_bits
            };
        }
        if self.cur_bits >= self.cur_size {
            self.frame_done(out);
        }
    }

    /// Payload bytes of the virtual channel; the rows that changed go to `out`.
    pub fn push(&mut self, d: &[u8], out: &mut Vec<MersiRow>) {
        for &byte in d {
            for k in (0..8).rev() {
                let bit = byte >> k & 1;
                self.sh_head = (self.sh_head << 1 | bit as u64) & 0xFFFF_FFFF_FFFF;
                self.sh_scan = (self.sh_scan << 1 | bit as u32) & 0x0FFF_FFFF;
                if self.inside {
                    // the frames have fixed lengths: no sync search inside one (12-bit pixels hold
                    // the 28-bit scan sync now and then; the C++ restarted the frame there)
                    self.take_bit(bit, out);
                    continue;
                }
                if self.sh_head == MERSI_HEAD_SYNC {
                    self.start(true, self.cfg.head_bits);
                } else if self.sh_scan == MERSI_SCAN_SYNC {
                    let n = if self.cfg.ch250 > 0 {
                        self.cfg.scan250_bits
                    } else {
                        self.cfg.scan1000_bits
                    };
                    self.start(false, n);
                }
            }
        }
    }

    pub(super) fn start(&mut self, head: bool, size: usize) {
        self.inside = true;
        self.was_head = head;
        self.cur.clear();
        self.cur_bits = 0;
        self.cur_size = size;
        self.byte_acc = 0;
    }

    /// Lost data: zeros stand in for the lost bits; a frame that would end inside the gap ends there.
    pub fn gap(&mut self, bytes: usize, out: &mut Vec<MersiRow>) {
        self.sh_head = 0;
        self.sh_scan = 0;
        let mut n = bytes * 8;
        while self.inside && n > 0 {
            self.take_bit(0, out);
            n -= 1;
        }
    }

    pub(super) fn frame_done(&mut self, out: &mut Vec<MersiRow>) {
        self.inside = false;
        if self.was_head {
            self.head();
        } else {
            self.scan_line(out);
        }
        self.cur.clear();
    }

    pub(super) fn head(&mut self) {
        if self.cur.len() < 24 {
            return;
        }
        let f = &self.cur;
        let c = self.cfg;
        let t = if !c.time3g {
            let n = |a: u8, b: u8| ((a & 15) << 4) | (b >> 4);
            let t0 = n(f[12], f[13]);
            let t1 = n(f[13], f[11]);
            let t2 = n(f[11], f[12]);
            let t3 = n(f[9], f[10]);
            let t4 = n(f[10], f[8]);
            let t5 = n(f[8], f[9]);
            let days = (t0 as u32) << 8 | t1 as u32;
            let ms = (t2 as u64) << 24 | (t3 as u64) << 16 | (t4 as u64) << 8 | t5 as u64;
            let sub = ((f[19] & 15) as u32) << 8 | f[17] as u32;
            (EPOCH_2000_DAYS + days as f64) * 86400.0
                + ms as f64 / c.ms_scale
                + sub as f64 / 3950.0
                + 12.0 * 3600.0
        } else {
            let days = (f[9] as u32) << 8 | f[10] as u32;
            let ms =
                (f[11] as u64) << 24 | (f[12] as u64) << 16 | (f[13] as u64) << 8 | f[14] as u64;
            (EPOCH_2000_DAYS + days as f64) * 86400.0 + ms as f64 / c.ms_scale + 12.0 * 3600.0
        };
        self.last_time = if t > 1.1e9 && t < 3.0e9 { t } else { 0.0 };
    }

    pub(super) fn scan_line(&mut self, out: &mut Vec<MersiRow>) {
        if self.cur.len() < 4 {
            return;
        }
        let c = self.cfg;
        let marker = (self.cur[0] as usize) << 2 | (self.cur[1] as usize) >> 6;
        let c250end = c.ch250 * 40;
        if marker >= c250end + c.ch1000 * 10 {
            return;
        }
        if marker == 0 {
            self.scan = Some(self.scan.map_or(0, |s| s + 1));
            self.scan_time = self.last_time;
            self.acc.fill(0);
            self.cnt.fill(0);
            self.scans += 1;
        }
        let Some(scan) = self.scan else { return };
        let w = self.grid();
        let base = c.img_byte * 8 + c.img_bit;
        let f = &self.cur;
        let (ch, row, px) = if marker < c250end {
            let ch = marker / 40;
            let row = (marker % 40) / 4;
            let a = &mut self.acc[(ch * 10 + row) * w..(ch * 10 + row + 1) * w];
            let mut x = 0;
            while x < c.width250 {
                let b = get_bits(f, base + x * 12, 24);
                a[x / 4] += b >> 12;
                a[(x + 1) / 4] += b & 0xFFF;
                x += 2;
            }
            let k = &mut self.cnt[ch * 10 + row];
            *k = k.saturating_add(1);
            let d = 4 * *k as u32;
            let px: Vec<u8> = a.iter().map(|&v| ((v / d) >> 4).min(255) as u8).collect();
            (ch, row, px)
        } else {
            let m = marker - c250end;
            let px: Vec<u8> = (0..w)
                .map(|x| (get_bits(f, base + x * 12, 12) >> 4) as u8)
                .collect();
            (c.ch250 + m / 10, m % 10, px)
        };
        self.lines += 1;
        out.push(MersiRow {
            scan,
            time: self.scan_time,
            row,
            ch,
            px,
        });
    }
}

/// A scan for the test signal: a head frame and the lines of every channel. `pixel(ch, x, y)` is the
/// 12-bit value at the 250 m or 1 km grid position of that channel, y counted in lines of that grid.
pub fn encode_mersi_scan(
    inst: Inst,
    scan: usize,
    time: f64,
    pixel: &dyn Fn(usize, usize, usize) -> u16,
    out: &mut BitWriter,
) {
    let c = mersi_cfg(inst);
    let w = c.width250 / 4;
    out.put(MERSI_HEAD_SYNC, 48);
    let mut head = vec![0u8; c.head_bits / 8];
    let tt = time - 12.0 * 3600.0 - EPOCH_2000_DAYS * 86400.0;
    let days = (tt / 86400.0).floor().max(0.0) as u32;
    let rem = tt - days as f64 * 86400.0;
    let ms = (rem * c.ms_scale).round() as u64;
    if !c.time3g {
        let (t0, t1) = ((days >> 8) as u8, days as u8);
        let (t2, t3, t4, t5) = (
            (ms >> 24) as u8,
            (ms >> 16) as u8,
            (ms >> 8) as u8,
            ms as u8,
        );
        head[8] = ((t4 & 15) << 4) | (t5 >> 4);
        head[9] = ((t5 & 15) << 4) | (t3 >> 4);
        head[10] = ((t3 & 15) << 4) | (t4 >> 4);
        head[11] = ((t1 & 15) << 4) | (t2 >> 4);
        head[12] = ((t2 & 15) << 4) | (t0 >> 4);
        head[13] = ((t0 & 15) << 4) | (t1 >> 4);
    } else {
        head[9] = (days >> 8) as u8;
        head[10] = days as u8;
        head[11] = (ms >> 24) as u8;
        head[12] = (ms >> 16) as u8;
        head[13] = (ms >> 8) as u8;
        head[14] = ms as u8;
    }
    for (i, b) in head.iter_mut().enumerate().take(4000).skip(24) {
        *b = (0x20 + i * 13) as u8;
    }
    for &b in &head {
        out.put(b as u64, 8);
    }
    let base = c.img_byte * 8 + c.img_bit;
    let mut scan_line = |marker: usize, bits: usize, npx: usize, ch: usize, y: usize| {
        out.put(MERSI_SCAN_SYNC as u64, 28);
        let mut body = vec![0u8; bits / 8 + 2];
        put_bits(&mut body, 0, 10, marker as u32);
        for x in 0..npx {
            put_bits(
                &mut body,
                base + x * 12,
                12,
                (pixel(ch, x, y) & 0xFFF) as u32,
            );
        }
        for i in 0..bits {
            out.put((body[i >> 3] >> (7 - (i & 7)) & 1) as u64, 1);
        }
    };
    for ch in 0..c.ch250 {
        for l in 0..40 {
            scan_line(ch * 40 + l, c.scan250_bits, c.width250, ch, scan * 40 + l);
        }
    }
    for ch in 0..c.ch1000 {
        for l in 0..10 {
            scan_line(
                c.ch250 * 40 + ch * 10 + l,
                c.scan1000_bits,
                w,
                c.ch250 + ch,
                scan * 10 + l,
            );
        }
    }
}

// ------------------------------------------------------------------ test picture
/// The test pictures' 10-bit pixel of a channel at (x, y) (the C++ constants, 6.283 included).
#[allow(clippy::approx_constant)]
pub fn test_pixel(c: usize, x: usize, y: usize) -> u16 {
    let fx = x as f64 / 2048.0;
    let fy = (y % 64) as f64 / 64.0;
    let mut v = match c % 3 {
        0 => 100.0 + 700.0 * fx + 100.0 * (fy * 6.283).sin(),
        1 => 200.0 + 600.0 * fy + 100.0 * (fx * 25.13).cos(),
        _ => {
            let dx = x as f64 - 1024.0;
            let dy = ((y % 64) * 8) as f64 - 256.0;
            512.0 + 350.0 * ((dx * dx + dy * dy).sqrt() / 60.0).cos()
        }
    };
    if c >= 7 {
        v = 1023.0 - v;
    }
    if x % 256 < 3 || y % 16 < 1 {
        v = 940.0;
    }
    v.round().clamp(0.0, 1023.0) as u16
}
