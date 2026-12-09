// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder: bits, word scores, the preamble and start-code hunt.

use super::*;

impl GscDec {
    pub(super) fn now(&self) -> f64 {
        self.n as f64 / self.rate
    }
    pub(super) fn y_at(&self, t: f64) -> f32 {
        let i0 = t.floor() as i64;
        let f = (t - i0 as f64) as f32;
        let m = YRING as i64 - 1;
        let y0 = self.y[(i0 & m) as usize];
        let y1 = self.y[((i0 + 1) & m) as usize];
        y0 + (y1 - y0) * f
    }
    pub(super) fn sample(&mut self, z: C32, out: &mut Sink) {
        let p = z * self.prev.conj();
        self.prev = z;
        let f = p.im.atan2(p.re) * (self.rate / (2.0 * PI)) as f32;
        self.acc += (f - self.fq[self.fq_pos]) as f64;
        self.fq[self.fq_pos] = f;
        self.fq_pos += 1;
        if self.fq_pos == self.box_n {
            self.fq_pos = 0;
        }
        self.y[(self.n & (YRING as i64 - 1)) as usize] = (self.acc / self.box_n as f64) as f32;
        if self.n & 4095 == 0 {
            self.acc = self.fq.iter().map(|&v| v as f64).sum();
        }
        self.n += 1;
        if (self.n - 1) as f64 >= self.next_t + 1.0 {
            let raw = self.y_at(self.next_t);
            let mid = self.y_at(self.next_t - 0.5 * self.sps);
            self.bit(raw, mid, out);
        }
    }
    pub(super) fn bit(&mut self, raw: f32, mid: f32, out: &mut Sink) {
        self.have = true;
        let dc = 0.5 * (self.hi + self.lo);
        let amp = (0.5 * (self.hi - self.lo)).max(400.0);
        let a = if self.locked { 0.01 } else { 0.04 };
        if raw as f64 > dc {
            self.hi += a * (raw as f64 - self.hi);
        } else {
            self.lo += a * (raw as f64 - self.lo);
        }
        let s = (((raw as f64 - dc) / amp) as f32).clamp(-2.0, 2.0);
        let m = (((mid as f64 - dc) / amp) as f32).clamp(-2.0, 2.0);
        let edge = (s > 0.0) != (self.s_prev > 0.0) && (s - self.s_prev).abs() > 0.8;
        let e = if edge {
            ((s - self.s_prev) * m).clamp(-2.0, 2.0) as f64
        } else {
            0.0
        };
        self.s_prev = s;
        self.omega =
            (self.omega * if self.locked { 1.0 } else { 0.9995 } - 4e-5 * e).clamp(-0.004, 0.004);
        self.next_t += self.sps * (1.0 + self.omega) - 0.04 * e * self.sps;
        self.bi += 1;
        self.bits[(self.bi & (BITRING as i64 - 1)) as usize] = s;
        self.step(out);
    }
    pub(super) fn b(&self, k: i64) -> f32 {
        self.bits[(k & (BITRING as i64 - 1)) as usize]
    }
    pub(super) fn slow(&self, start: i64, pol: i32) -> Slow {
        let mut w = Slow::default();
        for k in 0..23 {
            let v = pol as f32 * (self.b(start + 2 * k) + self.b(start + 2 * k + 1));
            w.soft[k as usize] = v;
            if v > 0.0 {
                w.hard |= 1 << k;
            }
        }
        w
    }
    pub(super) fn comma_transitions(&self, start: i64) -> u32 {
        (0..COMMA_BITS as i64 - 1)
            .filter(|&k| (self.b(start + k) > 0.0) != (self.b(start + k + 1) > 0.0))
            .count() as u32
    }
    /// (index, inverted, distance)
    pub(super) fn best_w1(&self, hard: u32) -> (usize, bool, u32) {
        let mut c = (0usize, false, 99u32);
        for i in 0..50 {
            let d = pc(hard ^ self.w1_tx[i]);
            if d < c.2 {
                c = (i, false, d);
            }
            if 23 - d < c.2 {
                c = (i, true, 23 - d);
            }
        }
        c
    }
    pub(super) fn known_word(&self, tx: u32) -> bool {
        let near = |w: u32| {
            let d = pc(tx ^ w);
            d <= 4 || d >= 19
        };
        self.w1_tx.iter().any(|&w| near(w))
            || self.pre_tx.iter().any(|&w| near(w))
            || near(self.sc_tx)
    }
    pub(super) fn soft23(&self, w: &Slow) -> (u32, u32) {
        let mut rel = [0u8; 23];
        let mut rx = 0u32;
        for k in 0..23 {
            let pos = if k < 12 { 11 + k } else { k - 12 };
            if (w.hard >> k) & 1 != 0 {
                rx |= 1 << pos;
            }
            rel[pos] = (w.soft[k].abs() * 64.0 + 1.0).min(255.0) as u8;
        }
        golay_soft(rx, &rel)
    }
    pub(super) fn address(
        &self,
        st: i64,
        pol: i32,
        max_w1: u32,
        max_w2: u32,
        strict: bool,
    ) -> Addr {
        let mut r = Addr::default();
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let (ci, cinv, cd) = self.best_w1(s1.hard);
        if cd > max_w1 {
            return r;
        }
        let (mut data, flips2) = self.soft23(&s2);
        if flips2 > max_w2 {
            return r;
        }
        let mut inv2 = false;
        if data >= 2048 {
            data ^= 0xFFF;
            inv2 = true;
        }
        if data == 0 {
            return r;
        }
        let cw2 = golay_word(data) ^ if inv2 { ALL_ONES23 } else { 0 };
        if strict {
            let first2 = golay_tx_bit(cw2, 0);
            let sep = (pol as f32 * self.b(st + COMMA_BITS as i64 + 46) > 0.0) as u8;
            let first1 = golay_tx_bit(golay_word(WORD1[ci]) ^ if cinv { ALL_ONES23 } else { 0 }, 0);
            let comma0 = (pol as f32 * self.b(st) > 0.0) as u8;
            if sep == first2 || comma0 != first1 {
                return r;
            }
        }
        r.ok = true;
        r.w1 = ci;
        r.w2 = data;
        r.function = function_of(cinv, inv2);
        r.flips = cd + flips2;
        r
    }
    pub(super) fn sc_match(&self, st: i64, pol: i32, max_total: u32) -> Option<i32> {
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let dn = pc(s1.hard ^ self.sc_tx) + pc(s2.hard ^ self.sc_tx ^ ALL_ONES23);
        let di = pc(s1.hard ^ self.sc_tx ^ ALL_ONES23) + pc(s2.hard ^ self.sc_tx);
        if dn <= max_total && dn <= di {
            Some(pol)
        } else if di <= max_total {
            Some(-pol)
        } else {
            None
        }
    }
    pub(super) fn activation(&self, st: i64, pol: i32, max_total: u32) -> Option<u32> {
        let s1 = self.slow(st + COMMA_BITS as i64, pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, pol);
        let mut c = Slow::default();
        for k in 0..23 {
            let v = s1.soft[k] - s2.soft[k];
            c.soft[k] = v;
            if v > 0.0 {
                c.hard |= 1 << k;
            }
        }
        let (d, _) = self.soft23(&c);
        let tx = tx_mask(golay_word(d));
        if pc(s1.hard ^ tx) + pc(s2.hard ^ tx ^ ALL_ONES23) > max_total || self.known_word(tx) {
            return None;
        }
        Some(d)
    }
    pub(super) fn data_block(&self, st: i64, pol: i32) -> Option<[u32; 8]> {
        let mut info = [0u32; 8];
        for w in 0..8 {
            let mut r = [0f32; 15];
            for p in 0..15 {
                r[p] = pol as f32 * self.b(st + 1 + p as i64 * 8 + w as i64);
            }
            let (mut best, mut bi) = (f32::NEG_INFINITY, 0usize);
            for c in 0..128 {
                let mut s = 0.0;
                for p in 0..15 {
                    s += if (self.bch[c] >> (14 - p)) & 1 != 0 {
                        r[p]
                    } else {
                        -r[p]
                    };
                }
                if s > best {
                    best = s;
                    bi = c;
                }
            }
            let f = (0..15)
                .filter(|&p| (((self.bch[bi] >> (14 - p)) & 1) != 0) != (r[p] > 0.0))
                .count();
            if f > 2 {
                return None;
            }
            info[w] = bch_info(self.bch[bi]);
        }
        let s: u32 = info[..7].iter().sum();
        ((s & 0x7F) == info[7]).then_some(info)
    }
    pub(super) fn block_quality(&mut self, st: i64, out: &mut Sink) {
        let n = BLOCK_BITS as f64;
        let m = (0..BLOCK_BITS as i64)
            .map(|k| self.b(st + k).abs() as f64)
            .sum::<f64>()
            / n;
        let v = (0..BLOCK_BITS as i64)
            .map(|k| {
                let d = self.b(st + k).abs() as f64 - m;
                d * d
            })
            .sum::<f64>()
            / n;
        self.snr = (10.0 * (m * m / v.max(1e-4)).max(1e-3).log10()) as f32;
        out.good(self.snr, 0.5 * (self.hi + self.lo));
    }

    pub(super) fn step(&mut self, out: &mut Sink) {
        if self.bi < BLOCK_BITS as i64 + 200 {
            return;
        }
        if !self.locked {
            self.preamble_hunt(out);
            if self.voice_open && self.now() - self.voice_t > VOICE_TIMEOUT {
                self.voice_open = false;
            }
            self.hunt(out);
        } else {
            if self.voice_open && self.voice_end_search(out) {
                return;
            }
            if self.bi == self.block_end {
                self.locked_block(out);
            }
        }
    }
    pub(super) fn preamble_hunt(&mut self, out: &mut Sink) {
        for pol in [1, -1] {
            let w = self.slow(self.bi - 45, pol);
            for i in 0..10 {
                if pc(w.hard ^ self.pre_tx[i]) > 2 {
                    continue;
                }
                let w0 = self.slow(self.bi - 45 - 46, pol);
                if pc(w0.hard ^ self.pre_tx[i]) > 3 {
                    continue;
                }
                self.pre_idx = i as i32;
                self.pre_raw_inv = pol < 0;
                self.pre_t = self.now();
                if self.now() - self.last_pre_event > 1.0 {
                    self.last_pre_event = self.now();
                    out.energy();
                    self.n_pre += 1;
                }
                return;
            }
        }
    }
    pub(super) fn sc_score(&self, st: i64) -> (u32, i32) {
        let s1 = self.slow(st + COMMA_BITS as i64, 1);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, 1);
        let dn = pc(s1.hard ^ self.sc_tx) + pc(s2.hard ^ self.sc_tx ^ ALL_ONES23);
        let di = pc(s1.hard ^ self.sc_tx ^ ALL_ONES23) + pc(s2.hard ^ self.sc_tx);
        (dn.min(di), if dn <= di { 1 } else { -1 })
    }
    pub(super) fn addr_score(&self, st: i64) -> u32 {
        let s1 = self.slow(st + COMMA_BITS as i64, self.pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, self.pol);
        self.best_w1(s1.hard).2 + self.soft23(&s2).1
    }
    pub(super) fn ac_score(&self, st: i64, word: u32) -> u32 {
        let s1 = self.slow(st + COMMA_BITS as i64, self.pol);
        let s2 = self.slow(st + COMMA_BITS as i64 + 47, self.pol);
        let tx = tx_mask(golay_word(word));
        pc(s1.hard ^ tx) + pc(s2.hard ^ tx ^ ALL_ONES23)
    }
    pub(super) fn ac_peak(&self, st: i64, max: u32) -> bool {
        let w = self.voice_word;
        let sv = self.ac_score(st, w);
        sv <= max && sv <= self.ac_score(st - 1, w) && sv <= self.ac_score(st + 1, w)
    }
    pub(super) fn voice_end_search(&mut self, out: &mut Sink) -> bool {
        let st = self.bi - BLOCK_BITS as i64;
        if st + BLOCK_BITS as i64 - 1 == self.block_end - BLOCK_BITS as i64 {
            return false;
        }
        if self.comma_transitions(st) < 20 || !self.ac_peak(st, 6) {
            return false;
        }
        self.lock(st, out);
        self.n_ac += 1;
        self.on_activation(self.voice_word, out);
        true
    }
    pub(super) fn hunt(&mut self, out: &mut Sink) {
        let st = self.bi - BLOCK_BITS as i64;
        let ct = self.comma_transitions(st);
        if ct < 14 {
            return;
        }
        let (sc, raw_pol) = self.sc_score(st);
        if sc <= 6 && sc <= self.sc_score(st - 1).0 && sc <= self.sc_score(st + 1).0 {
            self.pol = raw_pol;
            self.lock(st, out);
            self.n_sc += 1;
            self.on_start(out);
            return;
        }
        if ct >= 24 {
            let a = self.address(st, self.pol, 2, 2, true);
            if a.ok {
                let sa = self.addr_score(st);
                if sa <= self.addr_score(st - 1) && sa <= self.addr_score(st + 1) {
                    self.lock(st, out);
                    self.n_addr += 1;
                    self.group = -1;
                    self.batch = false;
                    self.on_address(a, out);
                    return;
                }
            }
        }
        if self.voice_open && ct >= 20 && self.ac_peak(st, 6) {
            self.lock(st, out);
            self.n_ac += 1;
            self.on_activation(self.voice_word, out);
        }
    }
    pub(super) fn lock(&mut self, st: i64, out: &mut Sink) {
        self.locked = true;
        self.block_end = st + (BLOCK_BITS as i64 - 1) + BLOCK_BITS as i64;
        self.misses = 0;
        self.block_quality(st, out);
    }
}
