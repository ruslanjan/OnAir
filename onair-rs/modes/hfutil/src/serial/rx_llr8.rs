// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SerialRx {
    pub(super) fn llr8(y: C, s2: f64, map: &[i32; 8]) -> [f32; 3] {
        let mut mx0 = [-1e30f64; 3];
        let mut mx1 = [-1e30f64; 3];
        for (b, &sym) in map.iter().enumerate() {
            let t = tribit(sym);
            let m1 = (y.re * t.re + y.im * t.im) as f64 / s2;
            for i in 0..3 {
                if (b >> (2 - i)) & 1 != 0 {
                    mx1[i] = mx1[i].max(m1);
                } else {
                    mx0[i] = mx0[i].max(m1);
                }
            }
        }
        [
            (mx0[0] - mx1[0]) as f32,
            (mx0[1] - mx1[1]) as f32,
            (mx0[2] - mx1[2]) as f32,
        ]
    }

    pub(super) fn soft_for(phy_bits: usize, y: C, s2: f64, map8: &[i32; 8], ll: &mut Vec<f32>) {
        match phy_bits {
            1 => ll.push((y.re as f64 / s2) as f32),
            2 => {
                // symbols 0, 2, 6, 4 for dibit 00, 01, 10, 11
                let (re, im) = ((y.re as f64 / s2) as f32, (y.im as f64 / s2) as f32);
                let m = [re, im, -re, -im];
                ll.push(m[0].max(m[1]) - m[3].max(m[2]));
                ll.push(m[0].max(m[3]) - m[1].max(m[2]));
            }
            _ => ll.extend_from_slice(&Self::llr8(y, s2, map8)),
        }
    }

    pub(super) fn data110(&mut self) {
        if self.m.bps == 75 {
            self.data75();
            return;
        }
        const G8: [i32; 8] = [0, 1, 3, 2, 7, 6, 4, 5];
        let m = self.m;
        let cyc = m.u + m.k;
        let block_syms = if self.long_intl { 11520 } else { 1440 };
        let cyc_per_block = block_syms / cyc;
        while self.pos + NF / 2 + 2 + 2 * cyc < self.x.len() {
            for _ in 0..m.u {
                let s = self.scr.next();
                let y = self.eq_step(self.pos, None, false) * tribit(s).conj();
                // decision-directed: the nearest allowed constellation point goes to the feedback
                let step_const = match m.bits_per_sym {
                    1 => 4,
                    2 => 2,
                    _ => 1,
                };
                let (mut nearest, mut bm) = (0, -1e30f32);
                for t in (0..8).step_by(step_const) {
                    let v = (y * tribit(t).conj()).re;
                    if v > bm {
                        bm = v;
                        nearest = t;
                    }
                }
                let rot = C::new(self.ph_eq.cos() as f32, self.ph_eq.sin() as f32);
                self.hist[0] = tribit(nearest + s) * rot;
                let s2 = self.eq_sigma2.max(0.005);
                let mut ll = Vec::with_capacity(3);
                Self::soft_for(m.bits_per_sym, y, s2, &G8, &mut ll);
                self.soft_ch.extend_from_slice(&ll);
                self.pos += 2;
            }
            let k_in_block = self.cyc_idx % cyc_per_block;
            let from_end = cyc_per_block - 1 - k_in_block;
            let pat = if from_end == 1 {
                self.d1
            } else if from_end == 0 {
                self.d2
            } else {
                -1
            };
            let mut err = 0f64;
            for k in 0..m.k {
                let s = self.scr.next();
                let v = if pat >= 0 && k < 16 {
                    pre_tribit(pat, k)
                } else {
                    0
                };
                let r = tribit(v + s);
                let y = self.eq_step(self.pos, Some(r), true);
                err += (y - r).norm_sqr() as f64;
                self.pos += 2;
            }
            self.cyc_idx += 1;
            if err / m.k.max(1) as f64 > 0.9 {
                self.bad_blocks += 1;
                if self.bad_blocks > 25 {
                    self.lost("signal lost (probes no longer fit)");
                    return;
                }
            } else {
                self.bad_blocks = 0;
            }
            if k_in_block == cyc_per_block - 1 || m.bps == 4800 {
                self.deinterleave_and_decode();
            }
            if self.eom_hit {
                self.eom_hit = false;
                self.event("end of message".into());
                self.finish110();
                return;
            }
        }
    }

    pub(super) fn data75(&mut self) {
        let excep_every = if self.long_intl { 360 } else { 45 };
        while self.pos + NF / 2 + 2 + 64 < self.x.len() {
            let mut y = [C::default(); 32];
            let mut s = [0i32; 32];
            for k in 0..32 {
                s[k] = self.scr.next();
                y[k] = self.eq_step(self.pos, None, false) * tribit(s[k]).conj();
                self.pos += 2;
            }
            self.set_count += 1;
            let ex = self.set_count.is_multiple_of(excep_every);
            let mut e = [0f64; 4];
            for (v, ev) in e.iter_mut().enumerate() {
                let t = sym75(v, ex);
                let mut a = C::default();
                for k in 0..32 {
                    a += y[k] * tribit(t[k]).conj();
                }
                *ev = a.norm_sqr() as f64;
            }
            let mut b0 = 0;
            for v in 1..4 {
                if e[v] > e[b0] {
                    b0 = v;
                }
            }
            let t = sym75(b0, ex);
            self.hist[0] = tribit(t[31] + s[31]);
            // channel symbols: value v carries Gray bits (00, 01, 11, 10)
            const BITS_OF: [usize; 4] = [0, 1, 3, 2];
            for bit in 0..2 {
                let (mut m0, mut m1) = (-1e30f64, -1e30f64);
                for v in 0..4 {
                    let two = BITS_OF[v];
                    let bv = if bit == 0 { (two >> 1) & 1 } else { two & 1 };
                    if bv != 0 {
                        m1 = m1.max(e[v]);
                    } else {
                        m0 = m0.max(e[v]);
                    }
                }
                // scaled to the noise, as the other rates (the C++ used a fixed 1e-3)
                let s2 = self.eq_sigma2.max(0.005) * 32.0;
                self.soft_ch.push(((m0 - m1) / (32.0 * s2)) as f32);
            }
            if self.set_count.is_multiple_of(excep_every) {
                self.deinterleave_and_decode();
            }
            if self.eom_hit {
                self.eom_hit = false;
                self.event("end of message".into());
                self.finish110();
                return;
            }
        }
    }

    pub(super) fn finish110(&mut self) {
        let mut o = Vec::new();
        self.vit.flush(&mut o);
        for b in o {
            self.output_bit(b);
        }
        self.end_message("end of message", 0);
        self.event("transmission ended".into());
        self.mode = 0;
        self.cursor = self.pos;
        self.st.state = 0;
    }

    pub(super) fn lost(&mut self, why: &str) {
        self.event(why.into());
        if self.std == SerialStd::Mil110 {
            let mut o = Vec::new();
            self.vit.flush(&mut o);
            for b in o {
                self.output_bit(b);
            }
        }
        // the held bits are real data here
        self.end_message(why, 32);
        self.mode = 0;
        self.cursor = self.pos;
        self.st.state = 0;
    }

    // ---- 4285 ----
    pub(super) fn corr4285(&self, p: usize) -> (f64, f64) {
        const NBLK: usize = 10;
        let mut bl = [C::default(); NBLK];
        let (mut acc, mut en) = (0f64, 0f64);
        for (blk, blv) in bl.iter_mut().enumerate() {
            let mut s = C::default();
            for k in 0..8 {
                let v = self.x[p + 2 * (blk * 8 + k)];
                s += v * self.known80[blk * 8 + k].conj();
                en += v.norm_sqr() as f64;
            }
            *blv = s;
            acc += s.norm() as f64;
        }
        let mut d = C::default();
        for i in 0..NBLK - 1 {
            d += bl[i + 1] * bl[i].conj();
        }
        (
            acc / (en * 8.0 + 1e-18).sqrt() / (NBLK as f64).sqrt(),
            d.arg() as f64 / 16.0,
        )
    }

    pub(super) fn hyp_start(&mut self) {
        self.hyps.clear();
        for (i, p) in P4285.iter().enumerate() {
            if self.force >= 0 && i as i32 != self.force {
                continue;
            }
            self.hyps.push(Hyp {
                p: *p,
                d: if p.coded {
                    Delay4285::new(p.j)
                } else {
                    Delay4285::default()
                },
                v: Viterbi::default(),
                partial: Vec::new(),
                reg: 0,
                som_seen: false,
                rep: Vec::new(),
                pend: VecDeque::new(),
                enc: 0,
                agree: 0.0,
                cmp: 0.0,
            });
        }
        if self.force >= 0 && !self.hyps.is_empty() {
            self.locked = 0;
            self.st.mode = self.hyps[0].p.name.into();
            self.st.state = 2;
            self.start_message();
        }
    }

    pub(super) fn push_hyp(&mut self, hi: usize, ll: &[f32]) {
        let is_locked = self.locked == hi as i32;
        let mut emit: Vec<u8> = Vec::new();
        let mut evs: Vec<String> = Vec::new();
        let mut lock_now = false;
        let mut eom = false;
        let mut som_blocks = 0;
        {
            let locked_any = self.locked >= 0;
            let h = &mut self.hyps[hi];
            if !h.p.coded {
                for &v in ll {
                    let b = (v < 0.0) as u8;
                    h.reg = (h.reg << 1) | b as u32;
                    if is_locked {
                        emit.push(b);
                    }
                }
            } else {
                let per_cycle = if h.p.phy_bits == 3 { 24 } else { 32 };
                for &v in ll {
                    h.partial.push(v);
                    if h.partial.len() < per_cycle {
                        continue;
                    }
                    let mut inp = [0f32; 32];
                    let mut idx = 0;
                    for (r, iv) in inp.iter_mut().enumerate() {
                        if h.p.phy_bits == 3 && r % 4 == 3 {
                            *iv = 0.0;
                        } else {
                            *iv = h.partial[idx];
                            idx += 1;
                        }
                    }
                    h.partial.clear();
                    let mut out = [0f32; 32];
                    h.d.cycle(&inp, &mut out);
                    // row order to coded bit order: bit n read from row 9n mod 32
                    for n in 0..32 {
                        h.rep.push(out[(n * 9) % 32]);
                    }
                    let rep = h.p.rep;
                    let mut used = 0;
                    while h.rep.len() - used >= 2 * rep {
                        let (mut a, mut b) = (0f32, 0f32);
                        for r in 0..rep {
                            a += h.rep[used + 2 * r];
                            b += h.rep[used + 2 * r + 1];
                        }
                        used += 2 * rep;
                        h.v.push(a, b);
                        if h.pend.len() < 100_000 {
                            h.pend.push_back((a, b));
                        }
                    }
                    h.rep.drain(..used);
                    let mut o = Vec::new();
                    h.v.take(&mut o);
                    for b2 in o {
                        if let Some(pr) = h.pend.pop_front() {
                            h.enc = (h.enc >> 1) | ((b2 as u32) << 6);
                            let t1 = par(h.enc & 0b1011011);
                            let t2 = par(h.enc & 0b1111001);
                            if pr.0 != 0.0 {
                                h.cmp += 1.0;
                                if (t1 == 0) == (pr.0 > 0.0) {
                                    h.agree += 1.0;
                                }
                            }
                            if pr.1 != 0.0 {
                                h.cmp += 1.0;
                                if (t2 == 0) == (pr.1 > 0.0) {
                                    h.agree += 1.0;
                                }
                            }
                            if h.cmp > 20000.0 {
                                h.cmp *= 0.5;
                                h.agree *= 0.5;
                            }
                        }
                        h.reg = (h.reg << 1) | b2 as u32;
                        if h.reg == SOM {
                            if !h.som_seen && !locked_any && !lock_now {
                                lock_now = true;
                                evs.push(format!("4285: {} (start of message found)", h.p.name));
                            }
                            h.som_seen = true;
                            som_blocks += 1;
                            continue;
                        }
                        if (is_locked || lock_now) && !eom {
                            if h.reg == EOM {
                                evs.push("4285: end of message".into());
                                h.som_seen = false;
                                eom = true;
                                break;
                            }
                            emit.push(b2);
                        }
                    }
                }
            }
        }
        if som_blocks > 0 {
            self.som_ever = true;
            self.st.blocks += som_blocks;
        }
        if lock_now {
            self.locked = hi as i32;
            self.st.mode = self.hyps[hi].p.name.into();
            self.st.state = 2;
            self.start_message();
            // the bits after the start-of-message word (none came before it in this cycle)
        }
        for e in evs {
            self.event(e);
        }
        for b in emit {
            self.emit_bit(b);
        }
        if eom {
            // the held bits: one data bit, then 31 bits of the end-of-message word
            let k = self.bt.hold.len().saturating_sub(31);
            self.end_message("end of message", k);
            self.som_ever = true;
            self.locked = -1;
        }
    }

    pub(super) fn track4285(&mut self) {
        while self.pos + NF / 2 + 2 + 2 * 256 < self.x.len() {
            // refine the frame start with the sync (+/- 1 sample)
            let (mut best, mut bo) = (-1f64, 0i64);
            for o in -1i64..=1 {
                let p = (self.pos as i64 + o).max(0) as usize;
                let (c, _) = self.corr4285(p);
                if c > best {
                    best = c;
                    bo = o;
                }
            }
            if best < 0.35 {
                self.frame_missed += 1;
                if self.frame_missed > 8 {
                    self.lost("4285: sync lost");
                    self.locked = -1;
                    return;
                }
            } else {
                self.frame_missed = 0;
            }
            self.pos = (self.pos as i64 + bo).max(NF as i64) as usize;
            self.hist = [C::default(); NB];
            let known = self.known80.clone();
            for r in known {
                self.eq_step(self.pos, Some(r), true);
                self.pos += 2;
            }
            let mut y = [C::default(); 176];
            for (k, yk) in y.iter_mut().enumerate() {
                let r = tribit(self.scr4[k]);
                *yk = if is_data4285(k) {
                    self.eq_step(self.pos, None, false) * r.conj()
                } else {
                    self.eq_step(self.pos, Some(r), true) * r.conj()
                };
                self.pos += 2;
            }
            self.st.frames += 1;
            self.process_frame(&y);
        }
    }

    /// A transmission already running when we tune in has no start-of-message pattern: when one rate and interleaver
    /// gives a code that fits clearly better than every other, follow it.
    pub(super) fn lock_without_som(&mut self) {
        if self.locked >= 0 || self.som_ever || self.force >= 0 || self.hyps.len() < 2 {
            return;
        }
        let (mut bi, mut best, mut second) = (-1i32, 0f64, 0f64);
        for (i, h) in self.hyps.iter().enumerate() {
            if !h.p.coded {
                continue;
            }
            if h.cmp < 3000.0 {
                return;
            }
            let g = h.agree / h.cmp;
            if g > best {
                second = best;
                best = g;
                bi = i as i32;
            } else if g > second {
                second = g;
            }
        }
        let (eb, es) = (1.0 - best, 1.0 - second);
        if bi < 0 || eb > 0.15 || es < 2.5 * eb + 0.03 {
            return;
        }
        self.locked = bi;
        self.st.mode = self.hyps[bi as usize].p.name.into();
        self.st.state = 2;
        self.start_message();
        let m = format!(
            "4285: {} (running transmission, no start of message seen)",
            self.st.mode
        );
        self.event(m);
    }
}
