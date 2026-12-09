// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
// interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
// Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
// Validated on simulated signals only.

use super::*;

impl BitDecoder for Mrz {
    fn typ(&self) -> &'static str {
        "MRZ"
    }
    fn symbol_rate(&self) -> f64 {
        2400.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn midpoint(&self) -> bool {
        true
    }
    fn wants_soft(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        // the serial (config sub-frames C and D) is kept over pauses, for 5 minutes of stream time
        self.sync = 0;
        self.bits.clear();
        self.run = false;
        self.last = -1;
    }
    fn push(&mut self, sym: &[u8], soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        if self.cfg_c.is_some() && (t < self.cfg_t || t - self.cfg_t > 300.0) {
            self.cfg_c = None;
            self.cfg_d = None;
        }
        self.t_push = t;
        match soft {
            Some(v) if v.len() == sym.len() => {
                for (&s, &x) in sym.iter().zip(v) {
                    self.step(s, x, true, out);
                }
            }
            _ => {
                for &s in sym {
                    self.step(s, 0.0, false, out);
                }
            }
        }
    }
}

/// A 51 byte MRZ frame of sub-frame `sub`. With `empty_t` the T word is empty (0x8000) and the temperature is sent as a
/// calibrated ADC reading (the MRZ-N1 case the receiver must handle); sub-frames 0..5 then carry MRZ_TEST_CAL.
pub fn mrz_frame(t: &Truth, sub: u8, lat_lon: bool, empty_t: bool) -> Vec<u8> {
    let mut f = vec![0u8; 51];
    f[0] = 0xAA;
    f[1] = 0xBF;
    f[2] = 0x35;
    f[3] = sub & 15;
    let s = t.unix_time.max(0.0) as i64;
    f[4] = (s / 3600 % 24) as u8;
    f[5] = (s / 60 % 60) as u8;
    f[6] = (s % 60) as u8;
    let tw = if empty_t {
        0x8000
    } else {
        (t.temp_c * 100.0).round() as i16 as u16
    };
    let rh = (t.humidity * 100.0).round() as i16 as u16;
    let cfg: u32 = match sub & 15 {
        0xC => 11223,
        0xD => 4455,
        k if k < 6 && empty_t => MRZ_TEST_CAL[k as usize].to_bits(),
        _ => 0,
    };
    // the ADC reading of the temperature (cal: rt = R0 exp(B / T), poly = 32767 rt / (1e5 + rt), adc = poly)
    let tk = t.temp_c + 273.15;
    let rt = f64::from(MRZ_TEST_CAL[0]) * (f64::from(MRZ_TEST_CAL[1]) / tk).exp();
    let adc = (32767.0 * rt / (1e5 + rt) * 100.0).round() as u64;
    let ofs = if lat_lon { 3 } else { 0 };
    if lat_lon {
        put_le(&mut f, 7, (t.lat * 1e6).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 11, (t.lon * 1e6).round() as i32 as u32 as u64, 4);
        put_le(
            &mut f,
            15,
            (t.alt_m * 100.0).round() as i32 as u32 as u64,
            4,
        );
        put_le(&mut f, 19, (t.h_speed * 100.0).round() as u16 as u64, 2);
        put_le(&mut f, 21, (t.heading_deg * 100.0).round() as u16 as u64, 2);
        f[23] = t.sats.clamp(0, 255) as u8;
        put_le(&mut f, 26, tw.into(), 2);
        put_le(&mut f, 28, rh.into(), 2);
        f[30] = 0xFF;
        f[31] = 0xFF;
    } else {
        let (x, y, z) = geo::lla_to_ecef(t.lat, t.lon, t.alt_m);
        put_le(&mut f, 8, (x * 100.0).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 12, (y * 100.0).round() as i32 as u32 as u64, 4);
        put_le(&mut f, 16, (z * 100.0).round() as i32 as u32 as u64, 4);
        let hd = t.heading_deg.to_radians();
        let (vx, vy, vz) = geo::enu_vel_to_ecef(
            t.lat,
            t.lon,
            t.h_speed * hd.sin(),
            t.h_speed * hd.cos(),
            t.v_speed,
        );
        for (k, v) in [vx, vy, vz].iter().enumerate() {
            put_le(
                &mut f,
                20 + 2 * k,
                super::super::dm::clamp16(v * 100.0).into(),
                2,
            );
        }
        f[26] = t.sats.clamp(0, 255) as u8;
        put_le(&mut f, 29, tw.into(), 2);
        put_le(&mut f, 31, rh.into(), 2);
    }
    if empty_t {
        put_le(&mut f, 35 - ofs, adc, 4);
    }
    put_le(&mut f, 44 - ofs, cfg.into(), 4);
    let crc_len = if lat_lon { 42 } else { 45 };
    let c = mrz_crc(&f[3..3 + crc_len]);
    put_le(&mut f, 3 + crc_len, c.into(), 2);
    f
}

/// Manchester symbols (1 -> 10) of a frame sent 6 times, each with a 3 byte AA preamble.
pub fn mrz_symbols(frame: &[u8]) -> Vec<u8> {
    let mut s = Vec::new();
    let mut put = |v: u8| {
        for i in (0..8).rev() {
            let b = (v >> i) & 1;
            s.push(b);
            s.push(b ^ 1);
        }
    };
    for _ in 0..6 {
        for _ in 0..3 {
            put(0xAA);
        }
        for &b in &frame[1..] {
            put(b);
        }
    }
    s
}

// ---------------------------------------------------------------- iMet-54

pub(super) fn ham_enc_nib(n: u8) -> u8 {
    let (m0, m1, m2, m3) = (n & 1, (n >> 1) & 1, (n >> 2) & 1, (n >> 3) & 1);
    let c = [
        m0 ^ m1 ^ m3,
        m0 ^ m2 ^ m3,
        m0,
        m1 ^ m2 ^ m3,
        m1,
        m2,
        m3,
        m0 ^ m1 ^ m2,
    ];
    c.iter().enumerate().fold(0, |v, (i, &b)| v | (b << i))
}

/// Low 16 bits of the two check accumulators (only those are compared).
pub(super) fn imet54_crc(f: &[u8]) -> (u32, u32) {
    let (mut c0, mut c1): (u32, u32) = (0x48EB, 0x1ACA);
    let (mut a0, mut a1) = (0u32, 0u32);
    let mut n: usize = 104;
    for _ in 0..108 {
        for b in 0..8 {
            if (n < 100 || (n > 101 && n < 106)) && (f[n] >> b) & 1 != 0 {
                a0 ^= c0;
                a1 ^= c1;
            }
            let (mut x0, mut x1) = (c0, c1);
            let top = c1 & 0x8000 != 0;
            if top {
                x0 ^= 0x0EDB;
                x1 ^= 0x8260;
            }
            x0 = ((x0 << 1) | u32::from(top)) & 0xFFFF;
            x1 = ((x1 << 1) | u32::from((c1 ^ c0) & 0x8000 != 0)) & 0xFFFF;
            c0 = x0;
            c1 = x1;
        }
        if n % 4 == 3 {
            n = n.saturating_sub(7);
        } else {
            n += 1;
        }
    }
    (a0 & 0xFFFF, a1 & 0xFFFF)
}

pub fn imet54_parse(f: &[u8]) -> Option<Fix> {
    if f.len() < 108 {
        return None;
    }
    let (a0, a1) = imet54_crc(f);
    let x0 = a0 ^ u32::from(u16be(f, 100)) ^ 0x5000;
    let x1 = a1 ^ u32::from(u16be(f, 106)) ^ 0x1DAD;
    if x1 != 0 || x0 & 0xF000 != 0 {
        return None;
    }
    let mut o = Fix::new("iMet-54");
    o.subtype = "iMet-54".into();
    o.crc_ok = true;
    o.serial = format!("iMet54-{}", u32be(f, 0));
    let tv = u32be(f, 4) as i32;
    let hms = tv / 1000;
    let (h, m, s) = (hms / 10000, hms / 100 % 100, hms % 100);
    if (0..24).contains(&h) && (0..60).contains(&m) && (0..61).contains(&s) {
        o.time = Some(utc_today(
            f64::from(h),
            f64::from(m),
            f64::from(s) + f64::from(tv % 1000) / 1000.0,
        ));
    }
    let g = |v: i32| {
        let dd = f64::from(v) / 1e6;
        let d = dd.trunc();
        d + (dd - d) * 100.0 / 60.0
    };
    let (lat, lon) = (g(u32be(f, 8) as i32), g(u32be(f, 12) as i32));
    let alt = f64::from(u32be(f, 16) as i32) / 10.0;
    if lat.abs() <= 90.0 && lon.abs() <= 180.0 && alt > -500.0 {
        o.pos = Some((lat, lon, alt));
    }
    let tw = u32be(f, 0x1C);
    let t = f64::from(f32::from_bits(tw));
    if tw != 0x4E6E6B28 && t > -120.0 && t < 80.0 {
        o.temp_c = Some(t);
    }
    Some(o)
}

pub(super) fn imet54_header() -> u64 {
    [0x00u8, 0xAA, 0x24, 0x24].iter().fold(0u64, |mut v, &x| {
        v <<= 1;
        for i in 0..8 {
            v = (v << 1) | u64::from((x >> i) & 1);
        }
        (v << 1) | 1
    })
}

impl Default for Imet54 {
    fn default() -> Self {
        Self::new()
    }
}

impl Imet54 {
    pub fn new() -> Imet54 {
        let mut cw = [0u8; 16];
        for (k, c) in cw.iter_mut().enumerate() {
            *c = ham_enc_nib(k as u8);
        }
        Imet54 {
            hdr: 0,
            pat: imet54_header(),
            run: false,
            inv: false,
            bits: Vec::with_capacity(2200),
            realign: false,
            cw,
        }
    }
    pub(super) fn step(&mut self, s: u8, v: f32, out: &mut Vec<Fix>) {
        if !self.run {
            self.hdr = (self.hdr << 1) | u64::from(s & 1);
            let m = (1u64 << 40) - 1;
            let hv = self.hdr & m;
            if (hv ^ self.pat).count_ones() <= 3 {
                self.inv = false;
            } else if (hv ^ self.pat ^ m).count_ones() <= 3 {
                self.inv = true;
            } else {
                return;
            }
            self.run = true;
            self.bits.clear();
            return;
        }
        self.bits.push(if self.inv { -v } else { v });
        if self.bits.len() == 219 * 10 + if self.realign { 8 } else { 0 } {
            self.frame(out);
        }
    }
    pub(super) fn frame(&mut self, out: &mut Vec<Fix>) {
        self.run = false;
        let bits = &self.bits;
        let fit = |p: usize| {
            if p + 9 < bits.len() {
                bits[p + 9] - bits[p]
            } else {
                -1e30
            }
        };
        let mut d = Vec::with_capacity(1760);
        let mut pos = 0usize;
        for byte in 0..219 {
            if pos + 10 > bits.len() {
                break;
            }
            if self.realign && byte > 0 {
                let f0 = fit(pos);
                let fm = if pos > 0 { fit(pos - 1) } else { -1e30 };
                let fp = fit(pos + 1);
                if fm > f0 + 1.5 && fm >= fp {
                    pos -= 1;
                } else if fp > f0 + 1.5 {
                    pos += 1;
                }
            }
            if pos + 10 > bits.len() {
                break;
            }
            d.extend_from_slice(&bits[pos + 1..pos + 9]);
            pos += 10;
        }
        if d.len() < 24 + 1728 {
            return;
        }
        let mut de = vec![0f32; 1728];
        for n in (0..1728).step_by(64) {
            for i in 0..8 {
                for j in 0..8 {
                    de[n + 8 * j + i] = d[24 + n + 8 * i + j];
                }
            }
        }
        let mut best = [0u8; 216];
        let mut second = [0u8; 216];
        let mut margin = [0f32; 216];
        let mut corr = 0;
        for i in 0..216 {
            let x = &de[i * 8..i * 8 + 8];
            let (mut m1, mut m2, mut k1, mut k2) =
                (f32::NEG_INFINITY, f32::NEG_INFINITY, 0usize, 0usize);
            let hard = (0..8).fold(0u8, |h, b| h | (u8::from(x[b] > 0.0) << b));
            for k in 0..16 {
                let c: f32 = (0..8)
                    .map(|b| {
                        if (self.cw[k] >> b) & 1 == 1 {
                            x[b]
                        } else {
                            -x[b]
                        }
                    })
                    .sum();
                if c > m1 {
                    m2 = m1;
                    k2 = k1;
                    m1 = c;
                    k1 = k;
                } else if c > m2 {
                    m2 = c;
                    k2 = k;
                }
            }
            best[i] = k1 as u8;
            second[i] = k2 as u8;
            margin[i] = if (m1 - m2).is_finite() { m1 - m2 } else { 0.0 };
            if self.cw[k1] != hard {
                corr += 1;
            }
        }
        let mut order: Vec<usize> = (0..216).collect();
        order.sort_by(|&a, &b| margin[a].total_cmp(&margin[b]));
        let idx = &order[..CHASE];
        let mut f = [0u8; 108];
        for flips in 0u32..(1 << CHASE) {
            f.fill(0);
            for i in 0..216 {
                let mut nib = best[i];
                for (k, &ix) in idx.iter().enumerate() {
                    if (flips >> k) & 1 == 1 && ix == i {
                        nib = second[i];
                    }
                }
                f[i / 2] = (f[i / 2] << 4) | nib;
            }
            if let Some(mut o) = imet54_parse(&f) {
                o.corrected = corr + flips.count_ones() as i32;
                out.push(o);
                return;
            }
        }
    }
}

impl BitDecoder for Imet54 {
    fn typ(&self) -> &'static str {
        "iMet-54"
    }
    fn symbol_rate(&self) -> f64 {
        4800.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn midpoint(&self) -> bool {
        true
    }
    fn wants_soft(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.hdr = 0;
        self.run = false;
        self.bits.clear();
    }
    fn push(&mut self, sym: &[u8], soft: Option<&[f32]>, _t: f64, out: &mut Vec<Fix>) {
        match soft {
            Some(v) if v.len() == sym.len() => {
                self.realign = true;
                for (&s, &x) in sym.iter().zip(v) {
                    self.step(s, x, out);
                }
            }
            _ => {
                self.realign = false;
                for &s in sym {
                    self.step(s, if s & 1 == 1 { 1.0 } else { -1.0 }, out);
                }
            }
        }
    }
}
