// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn parse_vcdu(v: &[u8]) -> Option<Vcdu<'_>> {
    if v.len() < VCDU_BYTES {
        return None;
    }
    let version = v[0] >> 6;
    let fhp = ((v[8] & 7) as usize) << 8 | v[9] as usize;
    if version != 1 || !(fhp == 0x7FF || fhp < MPDU_DATA) {
        return None;
    }
    Some(Vcdu {
        scid: ((v[0] & 0x3F) as u32) << 2 | (v[1] >> 6) as u32,
        vcid: (v[1] & 0x3F) as usize,
        counter: (v[2] as u32) << 16 | (v[3] as u32) << 8 | v[4] as u32,
        fhp,
        data: &v[10..10 + MPDU_DATA],
    })
}

pub fn build_vcdu(scid: u32, vcid: usize, counter: u32, fhp: usize, zone: &[u8]) -> Vec<u8> {
    let mut v = vec![0u8; VCDU_BYTES];
    v[0] = 1 << 6 | (scid >> 2 & 0x3F) as u8;
    v[1] = ((scid & 3) << 6) as u8 | (vcid & 0x3F) as u8;
    v[2] = (counter >> 16) as u8;
    v[3] = (counter >> 8) as u8;
    v[4] = counter as u8;
    v[8] = (fhp >> 8 & 7) as u8;
    v[9] = fhp as u8;
    let n = zone.len().min(MPDU_DATA);
    v[10..10 + n].copy_from_slice(&zone[..n]);
    v
}

impl Huff {
    pub(super) fn new(bits: &[u8; 16], v: &[u8]) -> Self {
        let mut h = Huff {
            maxcode: [-1; 17],
            mincode: [0; 17],
            valptr: [0; 17],
            vals: v.to_vec(),
            code: [0; 256],
            len: [0; 256],
        };
        let (mut c, mut k) = (0i32, 0usize);
        for l in 1..=16 {
            let n = bits[l - 1] as usize;
            h.valptr[l] = k as i32;
            h.mincode[l] = c;
            for _ in 0..n {
                h.code[v[k] as usize] = c as u16;
                h.len[v[k] as usize] = l as u8;
                k += 1;
                c += 1;
            }
            h.maxcode[l] = if n > 0 { c - 1 } else { -1 };
            c <<= 1;
        }
        h
    }
}

impl BitReader<'_> {
    pub(super) fn bit(&mut self) -> i32 {
        if self.pos >= self.p.len() * 8 {
            self.over = true;
            return 1;
        }
        let b = (self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
        self.pos += 1;
        b as i32
    }
    pub(super) fn bits(&mut self, k: i32) -> i32 {
        let mut v = 0;
        for _ in 0..k {
            v = v << 1 | self.bit();
        }
        v
    }
    pub(super) fn decode(&mut self, h: &Huff) -> i32 {
        let mut c = 0i32;
        for l in 1..=16 {
            c = c << 1 | self.bit();
            if self.over {
                return -1;
            }
            if h.maxcode[l] >= 0 && c <= h.maxcode[l] && c >= h.mincode[l] {
                return h.vals[(h.valptr[l] + c - h.mincode[l]) as usize] as i32;
            }
        }
        -1
    }
}

pub(super) fn extend(v: i32, s: i32) -> i32 {
    if s > 0 && v < (1 << (s - 1)) {
        v - (1 << s) + 1
    } else {
        v
    }
}

impl BitWriter {
    pub(super) fn put(&mut self, v: u32, k: u32) {
        for i in (0..k).rev() {
            self.acc = self.acc << 1 | (v >> i & 1);
            self.n += 1;
            if self.n == 8 {
                self.out.push(self.acc as u8);
                self.acc = 0;
                self.n = 0;
            }
        }
    }
    pub(super) fn finish(&mut self) {
        while self.n != 0 {
            self.put(1, 1);
        }
    }
}

pub(super) fn category(v: i32) -> u32 {
    32 - v.unsigned_abs().leading_zeros()
}

pub(super) fn mag_bits(v: i32, c: u32) -> u32 {
    if v >= 0 {
        v as u32
    } else {
        (v + (1 << c) - 1) as u32
    }
}

pub(super) fn idct(f: &[f32; 64]) -> [[u8; 8]; 8] {
    let c = &*COS;
    let mut tmp = [0f32; 64];
    for v in 0..8 {
        for x in 0..8 {
            let mut s = 0.0;
            for u in 0..8 {
                s += c[x * 8 + u] * f[v * 8 + u];
            }
            tmp[v * 8 + x] = s;
        }
    }
    let mut out = [[0u8; 8]; 8];
    for x in 0..8 {
        for y in 0..8 {
            let mut s = 0.0;
            for v in 0..8 {
                s += c[y * 8 + v] * tmp[v * 8 + x];
            }
            out[y][x] = (s + 128.0).round().clamp(0.0, 255.0) as u8;
        }
    }
    out
}

pub(super) fn fdct(b: &[[u8; 8]; 8]) -> [f32; 64] {
    let c = &*COS;
    let mut tmp = [0f32; 64];
    for y in 0..8 {
        for u in 0..8 {
            let mut s = 0.0;
            for x in 0..8 {
                s += c[x * 8 + u] * (b[y][x] as f32 - 128.0);
            }
            tmp[y * 8 + u] = s;
        }
    }
    let mut f = [0f32; 64];
    for v in 0..8 {
        for u in 0..8 {
            let mut s = 0.0;
            for y in 0..8 {
                s += c[y * 8 + v] * tmp[y * 8 + u];
            }
            f[v * 8 + u] = s;
        }
    }
    f
}

pub fn q_table(q: i32) -> [i32; 64] {
    let q = q.clamp(1, 100);
    let ratio = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut t = [0i32; 64];
    for i in 0..64 {
        t[i] = ((Q50[i] as i32 * ratio / 50 + 1) / 2).max(1);
    }
    t
}

/// None: not image data or broken.
pub fn decode_image_packet(u: &[u8]) -> Option<McuStrip> {
    if u.len() < 15 {
        return None;
    }
    let mut o = McuStrip {
        day: (u[0] as u32) << 8 | u[1] as u32,
        ms: u32::from_be_bytes([u[2], u[3], u[4], u[5]]),
        mcu: u[8] as usize,
        q: u[13] as i32,
        px: [[0; MCU_PER_PACKET * 8]; 8],
    };
    if o.q == 0 || o.q > 100 || !o.mcu.is_multiple_of(MCU_PER_PACKET) || o.mcu >= MCU_PER_LINE {
        return None;
    }
    let qt = q_table(o.q);
    let mut br = BitReader {
        p: &u[14..],
        pos: 0,
        over: false,
    };
    let mut dc = 0i32;
    for m in 0..MCU_PER_PACKET {
        let mut z = [0i32; 64];
        let cat = br.decode(&DC);
        if !(0..=11).contains(&cat) {
            return None;
        }
        dc += extend(br.bits(cat), cat);
        z[0] = dc;
        let mut k = 1usize;
        while k < 64 {
            let rs = br.decode(&AC);
            if rs < 0 {
                return None;
            }
            if rs == 0 {
                break;
            }
            if rs == 0xF0 {
                k += 16;
                continue;
            }
            let run = (rs >> 4) as usize;
            let size = rs & 15;
            k += run;
            if k > 63 || size == 0 {
                return None;
            }
            z[k] = extend(br.bits(size), size);
            k += 1;
        }
        if br.over {
            return None;
        }
        let mut f = [0f32; 64];
        for i in 0..64 {
            f[ZZ[i]] = (z[i] * qt[ZZ[i]]) as f32;
        }
        let blk = idct(&f);
        for y in 0..8 {
            o.px[y][m * 8..m * 8 + 8].copy_from_slice(&blk[y]);
        }
    }
    Some(o)
}

pub fn encode_image_packet(
    px: &[[u8; MCU_PER_PACKET * 8]; 8],
    mcu: usize,
    q: i32,
    day: u32,
    ms: u32,
) -> Vec<u8> {
    let mut u = vec![(day >> 8) as u8, day as u8];
    u.extend_from_slice(&ms.to_be_bytes());
    u.extend_from_slice(&[0, 0, mcu as u8, 0, 0, 0xFF, 0xF0, q as u8]);
    let qt = q_table(q);
    let mut w = BitWriter::default();
    let (d, a) = (&*DC, &*AC);
    let mut prev = 0i32;
    for m in 0..MCU_PER_PACKET {
        let mut blk = [[0u8; 8]; 8];
        for y in 0..8 {
            blk[y].copy_from_slice(&px[y][m * 8..m * 8 + 8]);
        }
        let f = fdct(&blk);
        let mut z = [0i32; 64];
        for i in 0..64 {
            z[i] = (f[ZZ[i]] / qt[ZZ[i]] as f32).round() as i32;
        }
        z[0] = z[0].clamp(-2047, 2047);
        let diff = z[0] - prev;
        prev = z[0];
        let c = category(diff);
        w.put(d.code[c as usize] as u32, d.len[c as usize] as u32);
        if c > 0 {
            w.put(mag_bits(diff, c), c);
        }
        let mut last = 63;
        while last > 0 && z[last] == 0 {
            last -= 1;
        }
        let mut run = 0u32;
        for &zk in z.iter().take(last + 1).skip(1) {
            let v = zk.clamp(-1023, 1023);
            if v == 0 {
                run += 1;
                continue;
            }
            while run >= 16 {
                w.put(a.code[0xF0] as u32, a.len[0xF0] as u32);
                run -= 16;
            }
            let s = category(v);
            let sym = (run << 4 | s) as usize;
            w.put(a.code[sym] as u32, a.len[sym] as u32);
            w.put(mag_bits(v, s), s);
            run = 0;
        }
        if last < 63 {
            w.put(a.code[0] as u32, a.len[0] as u32);
        }
    }
    w.finish();
    u.extend_from_slice(&w.out);
    u
}

impl Default for StripRows {
    fn default() -> Self {
        StripRows {
            cur: -1,
            last_seq: -1,
            last_pos: [-1; NUM_CHANNELS],
            row_start_ms: -1,
            row_ms: 0.0,
        }
    }
}

impl StripRows {
    pub fn place(&mut self, c: usize, seq: i32, k: i32, ms: u32) -> usize {
        let c = c.min(NUM_CHANNELS - 1);
        if self.cur < 0 {
            self.cur = 0;
            self.last_seq = seq;
            self.row_start_ms = ms as i64;
            self.last_pos[c] = k;
            return 0;
        }
        const DAY: i64 = 86_400_000;
        let mut rd = (ms as i64 - self.row_start_ms + DAY).rem_euclid(DAY);
        if rd > DAY / 2 {
            rd -= DAY;
        }
        let d = (seq - self.last_seq) & 0x3FFF;
        let mut adv = 0i64;
        if self.row_ms > 0.0 && (0..30 * 60_000).contains(&rd) {
            adv = (rd as f64 / self.row_ms).round() as i64;
        } else if d > 43 && d < 8192 {
            adv = (d / 43) as i64;
        }
        if adv == 0 && self.row_ms <= 0.0 && rd > 0 && rd < 20000 {
            adv = 1;
        }
        if adv == 0 && self.last_pos[c] >= 0 && k <= self.last_pos[c] {
            adv = 1;
        }
        if adv == 1 && d <= 43 && rd > 0 && rd < 20000 {
            self.row_ms = if self.row_ms > 0.0 {
                0.8 * self.row_ms + 0.2 * rd as f64
            } else {
                rd as f64
            };
        }
        if adv != 0 {
            self.cur = (self.cur + adv.max(0)).min(1 << 20);
            self.row_start_ms = ms as i64;
            self.last_pos = [-1; NUM_CHANNELS];
        }
        self.last_pos[c] = k;
        self.last_seq = seq;
        self.cur.max(0) as usize
    }
}

/// The test picture's pixel of a channel (0 .. 5) at (x, y).
pub fn test_pixel(c: usize, x: usize, y: usize) -> u8 {
    let fx = x as f64 / 1568.0;
    let fy = (y % 400) as f64 / 400.0;
    let mut v = match c % 3 {
        0 => 40.0 + 170.0 * fx + 30.0 * (fy * std::f64::consts::TAU).sin(),
        1 => 60.0 + 150.0 * fy + 25.0 * (fx * 12.566).cos(),
        _ => {
            let dx = x as f64 - 784.0;
            let dy = (y % 400) as f64 - 200.0;
            128.0 + 90.0 * ((dx * dx + dy * dy).sqrt() / 40.0).cos()
        }
    };
    if c >= 3 {
        v = 255.0 - v;
    }
    if x % 196 < 2 || y % 64 < 2 {
        v = 230.0;
    }
    v.round().clamp(0.0, 255.0) as u8
}
