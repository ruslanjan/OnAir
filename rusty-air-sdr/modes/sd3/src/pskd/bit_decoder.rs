// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn g3ruh_descramble(b: &[u8]) -> Bits {
    let mut r = 0u32;
    b.iter()
        .map(|&v| {
            let o = v ^ ((r >> 11) & 1) as u8 ^ ((r >> 16) & 1) as u8;
            r = ((r << 1) | v as u32) & 0x1FFFF;
            o
        })
        .collect()
}

pub fn diff_encode(b: &[u8], d: Diff) -> Bits {
    if d != Diff::NrzM && d != Diff::NrzS {
        return b.to_vec();
    }
    let mut l = 0u8;
    b.iter()
        .map(|&v| {
            let change = if d == Diff::NrzM { v != 0 } else { v == 0 };
            if change {
                l ^= 1;
            }
            l
        })
        .collect()
}

/// Positions just after each match (non-overlapping).
pub fn find_sync(b: &[u8], sync: &[u8], max_err: usize) -> Vec<usize> {
    let l = sync.len();
    let mut at = Vec::new();
    if l == 0 || b.len() < l {
        return at;
    }
    let mut i = 0;
    while i + l <= b.len() {
        let mut e = 0;
        for k in 0..l {
            e += (b[i + k] != sync[k]) as usize;
            if e > max_err {
                break;
            }
        }
        if e <= max_err {
            at.push(i + l);
            i += l;
        } else {
            i += 1;
        }
    }
    at
}

/// "0101..." or hex "1ACFFC1D" / "0x1ACFFC1D"; empty when not valid.
pub fn parse_bits_or_hex(s0: &str) -> Bits {
    let s: String = s0
        .chars()
        .filter(|c| !matches!(c, ' ' | '\t' | '_' | ','))
        .collect();
    let s = if s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X")) {
        s[2..].to_string()
    } else if !s.is_empty() && s.chars().all(|c| c == '0' || c == '1') {
        return s.chars().map(|c| (c == '1') as u8).collect();
    } else {
        s
    };
    let mut b = Bits::new();
    for c in s.chars() {
        let Some(v) = c.to_digit(16) else {
            return Bits::new();
        };
        for k in (0..4).rev() {
            b.push(((v >> k) & 1) as u8);
        }
    }
    b
}

pub fn pack_bits(b: &[u8]) -> Vec<u8> {
    let mut o = vec![0u8; b.len().div_ceil(8)];
    for (i, &v) in b.iter().enumerate() {
        if v != 0 {
            o[i / 8] |= 0x80 >> (i % 8);
        }
    }
    o
}

pub(super) fn rotate_by(z: Cf, r: usize, m: usize) -> Cf {
    if r == 0 {
        return z;
    }
    let a = 2.0 * PI * r as f64 / m as f64;
    z * Cf::new(a.cos() as f32, a.sin() as f32)
}

impl BitDecoder {
    pub fn new(o: Order, b: BitOptions) -> Self {
        let mut d = BitDecoder {
            o,
            b,
            ..Default::default()
        };
        if d.b.scr == Scrambler::Ccsds {
            d.ccsds_seq = ccsds_sequence(1 << 16);
        }
        d.reset();
        d
    }

    pub fn reset(&mut self) {
        self.rot = self.b.rotation;
        self.conj = self.b.conj;
        self.rail = self.o == Order::Oqpsk && self.b.rail_shift;
        self.have_rail = false;
        self.last_im = 0.0;
        self.resolved = self.b.sync.is_empty() || !self.b.auto_ambiguity;
        self.hunt.clear();
        self.prev_idx = 0;
        self.prev_bit = 0;
        self.have_prev = false;
        self.g3 = 0;
        self.tail.clear();
        self.pend.clear();
        self.ccsds_pos = 0;
        self.ccsds_on = false;
        self.syncs = 0;
        self.since_hit = 0;
        self.period = 0.0;
        self.hunt_rounds = 0;
    }

    pub fn rotation(&self) -> usize {
        self.rot
    }
    pub fn conj(&self) -> bool {
        self.conj
    }
    pub fn resolved(&self) -> bool {
        self.resolved
    }
    pub fn sync_count(&self) -> u64 {
        self.syncs
    }

    pub(super) fn max_err(&self) -> usize {
        self.b.sync_max_err.unwrap_or(self.b.sync.len() / 12)
    }

    pub(super) fn emit(&mut self, mut z: Cf, out: &mut Bits) {
        let m = self.o.points();
        let nb = self.o.bits();
        if self.conj {
            z = z.conj();
        }
        z = rotate_by(z, self.rot, m);
        let (_, idx) = decide(z, self.o);
        let mut raw = [0u8; 3];
        if self.b.diff == Diff::Dpsk {
            let d = if self.have_prev {
                (idx + m - self.prev_idx) % m
            } else {
                0
            };
            symbol_bits(d, self.o, &mut raw);
        } else {
            symbol_bits(idx, self.o, &mut raw);
        }
        self.prev_idx = idx;
        self.have_prev = true;
        let l = self.b.sync.len();
        let max_err = self.max_err();
        let inv = self.b.invert as u8;
        for &r in raw.iter().take(nb) {
            let mut v = r;
            if self.b.diff == Diff::NrzM || self.b.diff == Diff::NrzS {
                let ch = (v != self.prev_bit) as u8;
                self.prev_bit = v;
                v = if self.b.diff == Diff::NrzM {
                    ch
                } else {
                    ch ^ 1
                };
            }
            if self.b.scr == Scrambler::G3ruh {
                let o = v ^ ((self.g3 >> 11) & 1) as u8 ^ ((self.g3 >> 16) & 1) as u8;
                self.g3 = ((self.g3 << 1) | v as u32) & 0x1FFFF;
                v = o;
            }
            if l > 0 {
                self.tail.push_back(v);
                if self.tail.len() > l {
                    self.tail.pop_front();
                }
            }
            self.since_hit += 1;
            let mut hit = false;
            if l > 0 && self.tail.len() == l {
                let e = self
                    .tail
                    .iter()
                    .zip(&self.b.sync)
                    .filter(|(a, b)| a != b)
                    .count();
                hit = e <= max_err && self.since_hit >= l as u64;
            }
            if self.b.scr == Scrambler::Ccsds && l > 0 {
                self.pend.push(v);
                if hit {
                    out.extend(self.pend.drain(..).map(|p| p ^ inv));
                    self.ccsds_on = true;
                    self.ccsds_pos = 0;
                } else if self.pend.len() > l {
                    let mut p = self.pend.remove(0);
                    if self.ccsds_on
                        && (self.b.ccsds_frame_bits == 0
                            || self.ccsds_pos < self.b.ccsds_frame_bits)
                    {
                        p ^= self.ccsds_seq[self.ccsds_pos % self.ccsds_seq.len()];
                    }
                    if self.ccsds_on {
                        self.ccsds_pos += 1;
                    }
                    out.push(p ^ inv);
                }
            } else {
                out.push(v ^ inv);
            }
            if hit {
                if self.syncs > 0 && self.since_hit < 1 << 20 {
                    self.period = if self.period == 0.0 {
                        self.since_hit as f64
                    } else {
                        0.8 * self.period + 0.2 * self.since_hit as f64
                    };
                }
                self.syncs += 1;
                self.since_hit = 0;
            }
        }
    }

    pub fn flush(&mut self, out: &mut Bits) {
        let inv = self.b.invert as u8;
        out.extend(self.pend.drain(..).map(|p| p ^ inv));
    }

    pub(super) fn pre(&mut self, z: Cf) -> Option<Cf> {
        if !self.rail {
            return Some(z);
        }
        if !self.have_rail {
            self.last_im = z.im;
            self.have_rail = true;
            return None;
        }
        let o = Cf::new(self.last_im, z.re);
        self.last_im = z.im;
        Some(o)
    }

    pub(super) fn hunt_best(&self) -> (usize, usize, bool, bool) {
        let m = self.o.points();
        let (mut best_hits, mut br, mut bc, mut brail) = (0, self.rot, self.conj, self.rail);
        for rail in 0..if self.o == Order::Oqpsk { 2 } else { 1 } {
            for c in 0..2 {
                for r in 0..m {
                    let mut t = self.b.clone();
                    t.auto_ambiguity = false;
                    t.rotation = r;
                    t.conj = c == 1;
                    t.invert = false;
                    t.rail_shift = rail == 1;
                    if t.scr == Scrambler::Ccsds {
                        t.scr = Scrambler::None;
                    }
                    let mut d = BitDecoder::new(self.o, t);
                    let mut bb = Bits::new();
                    d.push(&self.hunt, &mut bb);
                    let hits = find_sync(&bb, &self.b.sync, self.max_err()).len();
                    if hits > best_hits {
                        best_hits = hits;
                        br = r;
                        bc = c == 1;
                        brail = rail == 1;
                    }
                }
            }
        }
        (best_hits, br, bc, brail)
    }

    pub(super) fn take(&mut self, hits: usize, r: usize, c: bool, rail: bool) {
        let _ = hits;
        self.rot = r;
        self.conj = c;
        self.resolved = true;
        if rail != self.rail {
            self.rail = rail;
            self.have_rail = false;
        }
    }

    /// Appends the bits.
    pub fn push(&mut self, sym: &[Cf], out: &mut Bits) {
        let hunt_n = ((self.b.sync.len() + 1) * 48 / self.o.bits().max(1)).max(1024);
        for &s in sym {
            if self.resolved {
                if let Some(z) = self.pre(s) {
                    self.emit(z, out);
                }
                let l = self.b.sync.len() as u64;
                let lost_after = if self.period > 0.0 {
                    ((3.5 * self.period) as u64).max(4 * l)
                } else {
                    (64 * l).max(2048)
                };
                if l > 0 && self.b.auto_ambiguity && self.since_hit > lost_after && self.syncs > 0 {
                    self.resolved = false;
                    self.hunt.clear();
                    self.hunt_rounds = 0;
                }
                continue;
            }
            self.hunt.push(s);
            if self.hunt.len() < hunt_n {
                continue;
            }
            let (hits, r, c, rail) = self.hunt_best();
            if hits >= 2 || (hits == 1 && self.hunt_rounds >= 3) {
                self.hunt_rounds = 0;
                self.take(hits, r, c, rail);
                self.since_hit = 0;
                let held = std::mem::take(&mut self.hunt);
                for h in held {
                    if let Some(z) = self.pre(h) {
                        self.emit(z, out);
                    }
                }
            } else {
                self.hunt_rounds += 1;
                let h = self.hunt.len() / 2;
                let older: Vec<Cf> = self.hunt.drain(..h).collect();
                for z0 in older {
                    if let Some(z) = self.pre(z0) {
                        self.emit(z, out);
                    }
                }
            }
        }
    }

    /// End of a block: decide on the symbols still held by the hunt.
    pub fn drain(&mut self, out: &mut Bits) {
        if self.resolved || self.hunt.is_empty() {
            return;
        }
        let (hits, r, c, rail) = self.hunt_best();
        if hits > 0 {
            self.take(hits, r, c, rail);
        }
        let held = std::mem::take(&mut self.hunt);
        for h in held {
            if let Some(z) = self.pre(h) {
                self.emit(z, out);
            }
        }
    }
}

impl Default for GenSpec {
    fn default() -> Self {
        GenSpec {
            order: Order::Bpsk,
            fs: 48000.0,
            baud: 1200.0,
            offset_hz: 0.0,
            doppler_hz_per_sec: 0.0,
            clock_ppm: 0.0,
            esn0_db: 30.0,
            alpha: 0.35,
            diff: Diff::None,
            scr: Scrambler::None,
            sync: Bits::new(),
            payload_bits: 256,
            frames: 20,
            phase0: 0.7,
            seed: 1,
        }
    }
}

pub(super) fn point(idx: usize, o: Order) -> Cf {
    let a = match o {
        Order::Bpsk => return Cf::new(if idx == 1 { -1.0 } else { 1.0 }, 0.0),
        Order::Qpsk | Order::Oqpsk => PI / 4.0 + PI / 2.0 * idx as f64,
        Order::Psk8 => PI / 4.0 * idx as f64,
        Order::Auto => 0.0,
    };
    Cf::new(a.cos() as f32, a.sin() as f32)
}

/// A test signal and its payloads.
pub fn generate(g0: &GenSpec) -> (Vec<Cf>, Vec<Bits>) {
    let mut g = g0.clone();
    if g.order == Order::Auto {
        g.order = Order::Bpsk;
    }
    let mut rng = rusty_air_sdr_mode_wxsat::util::Rng::new(g.seed);
    let mut bit = || (rng.gauss() > 0.0) as u8;
    let mut stream = Bits::new();
    let mut payloads = Vec::new();
    for _ in 0..g.frames {
        let mut pl: Bits = (0..g.payload_bits).map(|_| bit()).collect();
        payloads.push(pl.clone());
        stream.extend_from_slice(&g.sync);
        if g.scr == Scrambler::Ccsds {
            for (p, s) in pl.iter_mut().zip(ccsds_sequence(g.payload_bits)) {
                *p ^= s;
            }
        }
        stream.extend_from_slice(&pl);
    }
    let mut line = stream;
    if g.scr == Scrambler::G3ruh {
        line = g3ruh_scramble(&line);
    }
    line = diff_encode(&line, g.diff);
    let nb = g.order.bits();
    let m = g.order.points();
    let rand_sym =
        |bit: &mut dyn FnMut() -> u8| (0..nb).fold(0usize, |a, _| a * 2 + bit() as usize) % m;
    let mut idx: Vec<usize> = (0..64).map(|_| rand_sym(&mut bit)).collect();
    let mut prev = *idx.last().unwrap();
    let mut i = 0;
    while i + nb <= line.len() {
        let mut k = bits_symbol(&line[i..], g.order);
        if g.diff == Diff::Dpsk {
            k = (prev + k) % m;
        }
        idx.push(k);
        prev = k;
        i += nb;
    }
    for _ in 0..32 {
        idx.push(rand_sym(&mut bit));
    }
    let sym: Vec<Cf> = idx.iter().map(|&k| point(k, g.order)).collect();
    let t = g.fs / g.baud * (1.0 + g.clock_ppm * 1e-6);
    let span = if g.alpha > 0.0 { 8.0 } else { 1.0 };
    let oq = g.order == Order::Oqpsk;
    let n_out = (sym.len() as f64 * t + 2.0 * span * t).ceil() as usize;
    let mut y = vec![Cf::default(); n_out];
    let pulse = |t: f64, a: f64| {
        if a <= 0.0 {
            if (-0.5..0.5).contains(&t) { 1.0 } else { 0.0 }
        } else {
            rrc(t, a)
        }
    };
    for (k, s) in sym.iter().enumerate() {
        let t0 = (k as f64 + span) * t;
        for part in 0..if oq { 2 } else { 1 } {
            let tc = t0 + if part == 1 { t / 2.0 } else { 0.0 };
            let (vi, vq) = if oq {
                if part == 0 { (s.re, 0.0) } else { (0.0, s.im) }
            } else {
                (s.re, s.im)
            };
            let a = (tc - span * t).floor() as i64;
            let b = (tc + span * t).ceil() as i64;
            for n in a.max(0)..=b.min(n_out as i64 - 1) {
                let h = pulse((n as f64 - tc) / t, g.alpha) as f32;
                y[n as usize] += Cf::new(vi * h, vq * h);
            }
        }
    }
    let sp = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len().max(1) as f64;
    let mut ph = g.phase0;
    for (n, v) in y.iter_mut().enumerate() {
        let f = g.offset_hz + g.doppler_hz_per_sec * n as f64 / g.fs;
        *v *= Cf::new(ph.cos() as f32, ph.sin() as f32);
        ph = wrap_pi(ph + 2.0 * PI * f / g.fs);
    }
    if g.esn0_db < 200.0 {
        let sigma = (sp * (g.fs / g.baud) / 10f64.powf(g.esn0_db / 10.0) / 2.0).sqrt() as f32;
        let mut r = rusty_air_sdr_mode_wxsat::util::Rng::new(g.seed ^ 0x5EED);
        for v in y.iter_mut() {
            *v += r.cgauss(sigma);
        }
    }
    (y, payloads)
}
