// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SerialRx {
    pub fn new(std: SerialStd) -> Self {
        let sy = sync4285();
        let known80 = sy.iter().map(|&s| tribit(s * 4)).collect();
        let mut known288 = Vec::new();
        let mut idx = 0;
        for &q in &FIXED {
            for k in 0..32 {
                known288.push(tribit(pre_tribit(q, k) + SYNC_SCR[idx % 32]));
                idx += 1;
            }
        }
        let h = rrc();
        SerialRx {
            std,
            force: -1,
            xfir: vec![C::default(); h.len()],
            h,
            xpos: 0,
            dcount: 0,
            ph: 0.0,
            x: Vec::new(),
            since_pump: 0,
            cursor: 0,
            st: SerialStatus::default(),
            total_in: 0,
            w: [C::default(); NF],
            b: [C::default(); NB],
            hist: [C::default(); NB],
            eq_sigma2: 0.1,
            ph_eq: 0.0,
            nu: 0.0,
            mode: 0,
            pos: 0,
            cfo_rad: 0.0,
            cfo_phase: 0.0,
            m: MIL[3],
            long_intl: false,
            scr: Scr110::new(),
            cyc_idx: 0,
            vit: Viterbi::default(),
            d1: 0,
            d2: 0,
            soft_ch: Vec::new(),
            eom_reg: 0,
            bad_blocks: 0,
            set_count: 0,
            eom_hit: false,
            known288,
            scr4: scr4285(),
            known80,
            hyps: Vec::new(),
            locked: -1,
            som_ever: false,
            frame_missed: 0,
            p5066: Parser5066::default(),
            bt: BitText::default(),
            out: SerialOut::default(),
        }
    }

    pub fn reset(&mut self) {
        let (s, f) = (self.std, self.force);
        *self = SerialRx::new(s);
        self.force = f;
    }

    /// STANAG 4285 has no rate signalling: -1 tries every rate and interleaver and follows the one whose code fits;
    /// 0 .. 14: one of the profiles (`profile_names_4285` without "auto").
    pub fn force_profile(&mut self, p: i32) {
        self.force = if (0..15).contains(&p) { p } else { -1 };
        self.reset();
    }
    pub fn forced(&self) -> i32 {
        self.force
    }

    pub fn status(&self) -> &SerialStatus {
        &self.st
    }

    pub fn take(&mut self) -> SerialOut {
        std::mem::take(&mut self.out)
    }

    pub(super) fn event(&mut self, s: String) {
        if self.out.events.len() < 200 {
            self.out.events.push(s);
        }
    }

    // ---- output of bits ----
    pub(super) fn start_message(&mut self) {
        self.bt = BitText::default();
        self.p5066 = Parser5066::default();
    }

    pub(super) fn emit_bit(&mut self, bit: u8) {
        self.st.bits_out += 1;
        if self.bt.stopped {
            return;
        }
        self.bt.hold.push_back(bit);
        if self.bt.hold.len() > 32 {
            let b = self.bt.hold.pop_front().unwrap_or(0);
            self.byte_bit(b);
        }
    }

    pub(super) fn byte_bit(&mut self, b: u8) {
        let mut pdus = Vec::new();
        self.p5066.push_bit(b, &mut pdus);
        for d in pdus {
            if self.out.pdus.len() < 100 {
                self.out.pdus.push(d);
            }
        }
        self.bt.cur |= b << self.bt.nbits;
        self.bt.nbits += 1;
        if self.bt.nbits == 8 {
            let c = self.bt.cur;
            self.bt.cur = 0;
            self.bt.nbits = 0;
            let t = if (0x20..0x7F).contains(&c) || c == b'\n' || c == b'\r' {
                (c as char).to_string()
            } else {
                format!("[{c:02X}]")
            };
            if self.out.text.len() < 20000 {
                self.out.text.push_str(&t);
            }
            if self.bt.msg.len() < 4000 {
                self.bt.msg.push_str(&t);
            }
        }
    }

    /// End of message. `keep`: how many of the held bits are data (the rest is the end-of-message word); the
    /// message goes out as one item and the bits stop until the next start.
    pub(super) fn end_message(&mut self, why: &str, keep: usize) {
        if self.bt.stopped {
            return;
        }
        let held: Vec<u8> = self.bt.hold.drain(..).collect();
        for b in held.into_iter().take(keep) {
            self.byte_bit(b);
        }
        self.bt.stopped = true;
        let m = std::mem::take(&mut self.bt.msg);
        if !m.is_empty() && self.out.messages.len() < 50 {
            self.out.messages.push((why.to_string(), m));
        }
    }

    // ---- equaliser ----
    pub(super) fn eq_reset(&mut self) {
        self.w = [C::default(); NF];
        self.w[NF / 2] = C::new(1.0, 0.0);
        self.b = [C::default(); NB];
        self.hist = [C::default(); NB];
        self.ph_eq = 0.0;
        self.nu = 0.0;
    }

    pub(super) fn eq_out(&self, p: usize, win: &mut [C; NF]) -> C {
        let mut out = C::default();
        let tp = self.cfo_phase + self.cfo_rad * (p as f64 - (NF / 2) as f64);
        let step = C::new(self.cfo_rad.cos() as f32, self.cfo_rad.sin() as f32).conj();
        let mut rot = C::new(tp.cos() as f32, tp.sin() as f32);
        for i in 0..NF {
            let idx = p + NF / 2 - i;
            win[i] = self.x[idx] * rot;
            rot *= step;
            out += self.w[i] * win[i];
        }
        out
    }

    /// One symbol through the equaliser at x[p]; trains on `known` when given and `update`.
    pub(super) fn eq_step(&mut self, p: usize, known: Option<C>, update: bool) -> C {
        let mut win = [C::default(); NF];
        let mut y = self.eq_out(p, &mut win);
        for i in 0..NB {
            y -= self.b[i] * self.hist[i];
        }
        let rot = C::new(self.ph_eq.cos() as f32, -self.ph_eq.sin() as f32);
        let yr = y * rot;
        let dec = known.unwrap_or(yr);
        if update && known.is_some() {
            let e = (dec - yr) * rot.conj();
            let mut pw = 1e-6f64;
            for v in &win {
                pw += v.norm_sqr() as f64;
            }
            for v in &self.hist {
                pw += v.norm_sqr() as f64;
            }
            let mu = (0.25 / pw) as f32;
            for i in 0..NF {
                self.w[i] += e * win[i].conj() * mu;
            }
            for i in 0..NB {
                self.b[i] -= e * self.hist[i].conj() * mu;
            }
            let pe = (yr * dec.conj()).arg() as f64;
            self.nu = (self.nu + 0.0008 * pe).clamp(-0.02, 0.02);
            self.ph_eq += self.nu + 0.05 * pe;
            self.eq_sigma2 = 0.995 * self.eq_sigma2 + 0.005 * (dec - yr).norm_sqr() as f64;
        } else {
            self.ph_eq += self.nu;
        }
        self.ph_eq %= 2.0 * PI;
        // a non-finite equaliser (absurd input) starts over
        if !self
            .w
            .iter()
            .chain(self.b.iter())
            .all(|v| v.re.is_finite() && v.im.is_finite())
            || !self.eq_sigma2.is_finite()
        {
            self.eq_reset();
            self.eq_sigma2 = 0.1;
        }
        for i in (1..NB).rev() {
            self.hist[i] = self.hist[i - 1];
        }
        self.hist[0] = dec * rot.conj();
        yr
    }

    pub(super) fn fits(&self, p: usize) -> bool {
        p > NF / 2 && p + NF / 2 + 2 < self.x.len()
    }

    // ---- 110: search ----
    pub(super) fn corr110(&self, p: usize) -> (f64, f64) {
        const NBLK: usize = 36;
        let mut bl = [C::default(); NBLK];
        let (mut acc, mut en) = (0f64, 0f64);
        for (blk, blv) in bl.iter_mut().enumerate() {
            let mut s = C::default();
            for k in 0..8 {
                let v = self.x[p + 2 * (blk * 8 + k)];
                s += v * self.known288[blk * 8 + k].conj();
                en += v.norm_sqr() as f64;
            }
            *blv = s;
            acc += s.norm() as f64;
        }
        let mut d = C::default();
        for i in 0..NBLK - 1 {
            d += bl[i + 1] * bl[i].conj();
        }
        (acc / (en * 288.0 + 1e-18).sqrt(), d.arg() as f64 / 16.0)
    }

    pub(super) fn search110(&mut self) -> bool {
        const SPAN: usize = 576;
        while self.cursor + SPAN + 80 < self.x.len() {
            let (m0, _) = self.corr110(self.cursor);
            if m0 > 0.55 {
                // the whole search window and the rest of the segment must be here (the same result for any block size)
                if self.cursor + 30 + SPAN + 80 >= self.x.len() {
                    return false;
                }
                let (mut best_p, mut best_m) = (self.cursor, m0);
                for i in 1..30 {
                    let (mi, _) = self.corr110(self.cursor + i);
                    if mi > best_m {
                        best_m = mi;
                        best_p = self.cursor + i;
                    }
                }
                if best_p + 960 + 80 > self.x.len() {
                    return false;
                }
                let (_, cfo) = self.corr110(best_p);
                match self.start_preamble(best_p, cfo) {
                    Pre::Ok => return true,
                    Pre::Wait => return false,
                    Pre::Fail => {
                        self.cursor = best_p + 960;
                        continue;
                    }
                }
            }
            self.cursor += 1;
        }
        false
    }

    pub(super) fn train_known(&mut self, p: usize, syms: &[C]) -> bool {
        for (k, &r) in syms.iter().enumerate() {
            let c = p + 2 * k;
            if !self.fits(c) {
                return false;
            }
            self.eq_step(c, Some(r), true);
        }
        true
    }

    pub(super) fn start_preamble(&mut self, p: usize, cfo: f64) -> Pre {
        self.cfo_rad = -cfo;
        self.cfo_phase = 0.0;
        self.eq_reset();
        let known = self.known288.clone();
        for _ in 0..4 {
            self.hist = [C::default(); NB];
            self.ph_eq = 0.0;
            self.nu = 0.0;
            if !self.train_known(p, &known) {
                return Pre::Fail;
            }
        }
        // the variable part: D1, D2, C1..C3
        let q0 = p + 2 * 288;
        let mut dec = [0i32; 6];
        for (sym, dv) in dec.iter_mut().enumerate() {
            let mut y = [C::default(); 32];
            for (k, yk) in y.iter_mut().enumerate() {
                let c = q0 + 2 * (32 * sym + k);
                if !self.fits(c) {
                    return Pre::Fail;
                }
                *yk = self.eq_step(c, None, false);
            }
            let (mut best, mut bi) = (-1e30f64, 0);
            for ch in 0..8 {
                let mut a = C::default();
                for (k, yk) in y.iter().enumerate() {
                    a += *yk
                        * tribit(pre_tribit(ch, k) + SYNC_SCR[(288 + 32 * sym + k) % 32]).conj();
                }
                if a.re as f64 > best {
                    best = a.re as f64;
                    bi = ch;
                }
            }
            *dv = bi;
        }
        let count = ((dec[2] & 3) * 16 + (dec[3] & 3) * 4 + (dec[4] & 3)) as usize;
        let Some((md, lng)) = find_mode(dec[0], dec[1]) else {
            return Pre::Fail;
        };
        if dec[2] < 4 || dec[3] < 4 || dec[4] < 4 {
            return Pre::Fail;
        }
        if count > 23 || (!lng && count > 2) {
            return Pre::Fail;
        }
        let after = p + 960 * (count + 1);
        if after + 2 * NF + 4 >= self.x.len() {
            // the rest of the preamble is not here yet: try again from the start later
            return Pre::Wait;
        }
        self.m = md;
        self.long_intl = lng;
        self.d1 = dec[0];
        self.d2 = dec[1];
        // refine the channel on what is left of the preamble (every symbol is now known)
        let mut pos = p + 2 * 288;
        for qq in 9..15 {
            let ch = match qq {
                9 => self.d1,
                10 => self.d2,
                14 => 0,
                _ => dec[qq - 9],
            };
            for k in 0..32 {
                let r = tribit(pre_tribit(ch, k) + SYNC_SCR[(qq * 32 + k) % 32]);
                self.eq_step(pos, Some(r), true);
                pos += 2;
            }
        }
        if count > 0 {
            let rest = preamble110(self.d1, self.d2, count);
            let known: Vec<C> = rest.iter().map(|&s| tribit(s)).collect();
            if !self.train_known(pos, &known) {
                return Pre::Fail;
            }
        }
        self.pos = after;
        self.begin_data();
        Pre::Ok
    }

    pub(super) fn begin_data(&mut self) {
        let msg = format!(
            "{} bit/s, {} interleaver",
            self.m.bps,
            if self.m.bps == 4800 {
                "no"
            } else if self.long_intl {
                "long (4.8 s)"
            } else {
                "short (0.6 s)"
            }
        );
        self.event(format!("110 sync: {msg}"));
        self.st.mode = msg;
        self.st.state = 2;
        self.st.frames += 1;
        self.scr = Scr110::new();
        self.cyc_idx = 0;
        self.soft_ch.clear();
        self.vit = Viterbi::default();
        self.eom_reg = 0;
        self.bad_blocks = 0;
        self.set_count = 0;
        self.eom_hit = false;
        self.start_message();
        self.mode = 2;
    }

    pub(super) fn deinterleave_and_decode(&mut self) {
        if self.m.bps == 4800 {
            let c = std::mem::take(&mut self.soft_ch);
            self.feed_viterbi(&c);
            return;
        }
        let (rows, cols) = intl_dims(self.m.bps, self.long_intl);
        let block = rows * cols;
        while self.soft_ch.len() >= block {
            let coded = deinterleave_110(&self.soft_ch[..block], rows, cols, self.m.bps);
            self.soft_ch.drain(..block);
            self.feed_viterbi(&coded);
            self.st.blocks += 1;
        }
    }

    pub(super) fn feed_viterbi(&mut self, coded: &[f32]) {
        if self.m.bps == 4800 {
            for &v in coded {
                self.output_bit((v < 0.0) as u8);
            }
            return;
        }
        let rep = self.m.rep;
        for c in coded.chunks_exact(2 * rep) {
            let (mut a, mut b) = (0f32, 0f32);
            for r in 0..rep {
                a += c[2 * r];
                b += c[2 * r + 1];
            }
            self.vit.push(a, b);
        }
        let mut o = Vec::new();
        self.vit.take(&mut o);
        for b in o {
            self.output_bit(b);
        }
    }

    pub(super) fn output_bit(&mut self, b: u8) {
        self.emit_bit(b);
        self.eom_reg = (self.eom_reg << 1) | b as u32;
        if self.eom_reg == EOM && !self.eom_hit {
            self.eom_hit = true;
            let k = self.bt.hold.len().saturating_sub(32);
            self.end_message("end of message", k);
        }
    }
}
