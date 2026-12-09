// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
// interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
// Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
// Validated on simulated signals only.

use super::*;

pub fn imet54_frame(t: &Truth, serial: u32) -> Vec<u8> {
    let mut f = vec![0u8; 108];
    put_be(&mut f, 0, serial.into(), 4);
    let s = t.unix_time.max(0.0) as i64;
    put_be(
        &mut f,
        4,
        ((s / 3600 % 24) * 10_000_000 + (s / 60 % 60) * 100_000 + (s % 60) * 1000) as u64,
        4,
    );
    let g = |d: f64| {
        let dd = d.trunc();
        (dd * 1e6 + (d - dd) * 60.0 * 1e4).round() as i32 as u32 as u64
    };
    put_be(&mut f, 8, g(t.lat), 4);
    put_be(&mut f, 12, g(t.lon), 4);
    put_be(&mut f, 16, (t.alt_m * 10.0).round() as i32 as u32 as u64, 4);
    put_be(&mut f, 0x1C, (t.temp_c as f32).to_bits().into(), 4);
    let (a0, a1) = imet54_crc(&f);
    put_be(&mut f, 100, ((a0 ^ 0x5000) & 0xFFFF).into(), 2);
    put_be(&mut f, 106, ((a1 ^ 0x1DAD) & 0xFFFF).into(), 2);
    f
}

pub fn imet54_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s = Vec::new();
    for _ in 0..10 {
        uart(&mut s, 0x00);
        uart(&mut s, 0xAA);
    }
    for b in [0x24, 0x24, 0x24, 0x24, 0x42] {
        uart(&mut s, b);
    }
    let c: Vec<u8> = frame
        .iter()
        .flat_map(|&b| [ham_enc_nib(b >> 4), ham_enc_nib(b & 15)])
        .collect();
    let mut d = vec![0u8; 1728];
    for (i, &cw) in c.iter().enumerate().take(216) {
        for b in 0..8 {
            d[i * 8 + b] = (cw >> b) & 1;
        }
    }
    let mut inl = vec![0u8; 1728];
    for n in (0..1728).step_by(64) {
        for i in 0..8 {
            for j in 0..8 {
                inl[n + 8 * i + j] = d[n + 8 * j + i];
            }
        }
    }
    for ch in inl.chunks(8) {
        s.push(0);
        s.extend_from_slice(ch);
        s.push(1);
    }
    // idle after the frame (the receiver reads a few symbols past the end when it realigns the bytes)
    s.extend([1u8; 16]);
    s
}

pub(super) fn meisei_rem(cw: u64) -> u32 {
    let mut r = cw;
    for i in (12..=45).rev() {
        if (r >> i) & 1 == 1 {
            r ^= MEISEI_GEN << (i - 12);
        }
    }
    (r & 0xFFF) as u32
}

impl Default for Meisei {
    fn default() -> Self {
        Self::new()
    }
}

impl Meisei {
    pub fn new() -> Meisei {
        let mut syn = [0u32; 46];
        for (i, s) in syn.iter_mut().enumerate() {
            *s = meisei_rem(1 << i);
        }
        Meisei {
            hdr: 0,
            run: false,
            raw: Vec::with_capacity(560),
            which: 0,
            inv: false,
            syn,
            cfg: [0.0; 64],
            sn: 0,
            cnt: -1,
            ms: -1,
            hh: -1,
            mm: -1,
            date: -1,
            cfg_t: 0.0,
            t_push: 0.0,
            pos: None,
            v_h: 0.0,
            v_d: 0.0,
            v_u: 0.0,
        }
    }
    pub(super) fn fix_cw(&self, cw: &mut u64) -> Option<i32> {
        let s = meisei_rem(*cw);
        if s == 0 {
            return Some(0);
        }
        if let Some(i) = self.syn.iter().position(|&x| x == s) {
            *cw ^= 1 << i;
            return Some(1);
        }
        for i in 0..46 {
            for j in i + 1..46 {
                if self.syn[i] ^ self.syn[j] == s {
                    *cw ^= (1 << i) | (1 << j);
                    return Some(2);
                }
            }
        }
        None
    }
    pub(super) fn step(&mut self, s: u8, out: &mut Vec<Fix>) {
        if !self.run {
            self.hdr = (self.hdr << 1) | u64::from(s & 1);
            let m = (1u64 << 48) - 1;
            let v = self.hdr & m;
            let (w, inv) = if (v ^ SYNC0).count_ones() <= 3 {
                (0, false)
            } else if (v ^ SYNC1).count_ones() <= 3 {
                (1, false)
            } else if (v ^ SYNC0 ^ m).count_ones() <= 3 {
                (0, true)
            } else if (v ^ SYNC1 ^ m).count_ones() <= 3 {
                (1, true)
            } else {
                return;
            };
            self.which = w;
            self.inv = inv;
            self.run = true;
            self.raw.clear();
            return;
        }
        self.raw.push(s & 1);
        if self.raw.len() == 552 {
            self.sub(out);
        }
    }
    pub(super) fn sub(&mut self, out: &mut Vec<Fix>) {
        self.run = false;
        // biphase-S: bit = 1 when the two symbols are equal (either polarity)
        let bit = |b: usize| u64::from(self.raw[b * 2] == self.raw[b * 2 + 1]);
        let mut blk = [0u64; 6];
        let mut corr = 0;
        for (b, bl) in blk.iter_mut().enumerate() {
            let mut cw = (0..46).fold(0u64, |c, i| (c << 1) | bit(b * 46 + i));
            match self.fix_cw(&mut cw) {
                Some(c) => corr += c,
                None => return,
            }
            *bl = cw;
        }
        let word = |k: usize| ((blk[k / 2] >> if k % 2 == 1 { 13 } else { 30 }) & 0xFFFF) as u32;
        for k in 0..12 {
            let pb = ((blk[k / 2] >> if k % 2 == 1 { 12 } else { 29 }) & 1) as u32;
            if pb != u32::from(word(k).count_ones() % 2 == 0) {
                return;
            }
        }
        if self.which == 0 {
            self.cnt = i64::from(word(0));
            let w = (word(3) << 16) | word(2);
            let fl = f32::from_bits(
                ((w & 0xFF00_0000) >> 1 & 0x7F80_0000)
                    | ((w & 0x0080_0000) << 8)
                    | (w & 0x007F_FFFF),
            ) / 4.0;
            self.cfg[(self.cnt & 63) as usize] = fl;
            if self.cnt & 1 == 0 {
                self.ms = i64::from(word(10));
                self.hh = i64::from(word(11) >> 8);
                self.mm = i64::from(word(11) & 0xFF);
            }
            if self.cnt & 15 == 0 && fl > 0.0 && fl < 1e9 {
                self.sn = fl.round() as i64;
                self.cfg_t = self.t_push;
            }
        } else if self.cnt & 1 == 0 {
            self.date = i64::from(word(0));
            let nmea = |r: u32| {
                let deg = r / 1_000_000;
                f64::from(deg) + f64::from(r - deg * 1_000_000) / 1.0e4 / 60.0
            };
            let lat = nmea((word(1) << 16) | word(2));
            let lon = nmea((word(3) << 16) | word(4));
            let alt = f64::from((word(5) << 8) | (word(6) >> 8)) / 100.0;
            self.pos = Some((lat, lon, alt));
            self.v_d = f64::from(word(9)) / 100.0;
            self.v_h = f64::from(word(10)) / 194.384;
        } else {
            let vu = word(1) as u16 as i16;
            self.v_u = f64::from(vu) / 19.4384;
        }
        if self.which == 1
            && self.cnt & 1 == 0
            && self.sn > 0
            && self.ms >= 0
            && self.hh >= 0
            && let Some((lat, lon, alt)) = self.pos
        {
            let mut o = Fix::new("iMS-100");
            o.subtype = "iMS-100".into();
            o.crc_ok = true;
            o.corrected = corr;
            o.serial = self.sn.to_string();
            o.frame = self.cnt;
            o.pos = Some((lat, lon, alt));
            o.vel = Some((self.v_u, self.v_h, self.v_d));
            if self.date >= 0 {
                let (d, mo, yd) = (self.date / 1000, self.date / 10 % 100, self.date % 10);
                let (ny, _, _) = geo::civil_from_days((now_unix() / 86400.0).floor() as i64);
                let y = ny - ny % 10 + yd;
                if (1..=12).contains(&mo) && (1..=31).contains(&d) && self.hh < 24 && self.mm < 60 {
                    o.time = Some(geo::civil_to_unix(
                        y,
                        mo,
                        d,
                        self.hh,
                        self.mm,
                        self.ms as f64 / 1000.0,
                    ));
                }
            }
            out.push(o);
        }
    }
}

impl BitDecoder for Meisei {
    fn typ(&self) -> &'static str {
        "iMS-100"
    }
    fn symbol_rate(&self) -> f64 {
        2400.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.hdr = 0;
        self.run = false;
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        if self.sn > 0 && (t < self.cfg_t || t - self.cfg_t > 300.0) {
            self.cfg = [0.0; 64];
            self.sn = 0;
        }
        self.t_push = t;
        for &s in sym {
            self.step(s, out);
        }
    }
}

pub(super) fn ims_block(w0: u32, w1: u32) -> u64 {
    let par = |w: u32| u64::from(w.count_ones().is_multiple_of(2));
    let msg = (u64::from(w0) << 18) | (par(w0) << 17) | (u64::from(w1) << 1) | par(w1);
    (msg << 12) | u64::from(meisei_rem(msg << 12))
}

pub(super) fn ims_sub(s: &mut Vec<u8>, sync: u64, w: &[u32; 12]) {
    for i in (0..48).rev() {
        s.push(((sync >> i) & 1) as u8);
    }
    for b in 0..6 {
        let cw = ims_block(w[b * 2], w[b * 2 + 1]);
        for i in (0..46).rev() {
            let bit = (cw >> i) & 1;
            let first = s.last().map_or(1, |&x| x ^ 1);
            s.push(first);
            s.push(if bit == 1 { first } else { first ^ 1 });
        }
    }
}

pub(super) fn ims_from_float(f: f32) -> u32 {
    let v = (f * 4.0).to_bits();
    ((v & 0x7F80_0000) << 1) | ((v & 0x8000_0000) >> 8) | (v & 0x007F_FFFF)
}

/// Symbols of one iMS-100 frame pair (counter `cnt`): sub-frame A (counter, config, time) and B (date, position, velocity).
pub fn meisei_symbols(t: &Truth, cnt: u32, serial: u32) -> Vec<u8> {
    let mut s = Vec::new();
    let us = t.unix_time.max(0.0).floor() as i64;
    let (y, mo, d) = geo::civil_from_days(us.div_euclid(86400));
    let r = us.rem_euclid(86400);
    let (hh, mi, ss) = (r / 3600, r / 60 % 60, r % 60);
    let mut a = [0u32; 12];
    let mut b = [0u32; 12];
    a[0] = cnt & 0xFFFF;
    let cfg = ims_from_float(if cnt & 15 == 0 { serial as f32 } else { 0.0 });
    a[2] = cfg & 0xFFFF;
    a[3] = cfg >> 16;
    a[10] = (ss * 1000) as u32;
    a[11] = ((hh << 8) | mi) as u32;
    a[7] = 0xC1;
    b[7] = 0xC1;
    let nm = |d: f64| {
        let dd = d.trunc();
        (dd * 1e6 + (d - dd) * 60.0 * 1e4).round().max(0.0) as u32
    };
    let (lat, lon) = (nm(t.lat), nm(t.lon));
    b[0] = (d * 1000 + mo * 10 + y % 10) as u32;
    b[1] = lat >> 16;
    b[2] = lat & 0xFFFF;
    b[3] = lon >> 16;
    b[4] = lon & 0xFFFF;
    let a24 = (t.alt_m * 100.0).round().max(0.0) as u32;
    b[5] = (a24 >> 8) & 0xFFFF;
    b[6] = (a24 & 0xFF) << 8;
    b[9] = (t.heading_deg * 100.0).round() as u32 & 0xFFFF;
    b[10] = (t.h_speed * 194.384).round() as u32 & 0xFFFF;
    ims_sub(&mut s, SYNC0, &a);
    ims_sub(&mut s, SYNC1, &b);
    s
}
