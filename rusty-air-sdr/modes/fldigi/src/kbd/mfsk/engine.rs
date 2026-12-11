// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MfskEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let variant = c.variant.min(10);
        let p = MFSK[variant];
        let pic_capable = pic_variant(variant) && p.fs == 8000;
        let mut e = MfskEngine {
            p,
            variant,
            st: EngineOut::default(),
            spacing: p.fs as f64 / p.symlen as f64,
            centre: c.centre_hz,
            hop: (p.symlen / HOPS).max(1),
            rs: (p.fs != 8000).then(|| RateConv::new(8000.0, p.fs as f64)),
            tmp: Vec::new(),
            bank: Bank::default(),
            j: 0,
            nalign: 0,
            align: 0,
            count: 0,
            symcounter: 0,
            hop_idx: 0,
            next_dec: 0,
            decisions: 0,
            r: Vec::new(),
            e: Vec::new(),
            ph: Vec::new(),
            ph_n: Vec::new(),
            inl: Interleaver::new(p.symbits, p.depth, false),
            dec1: Viterbi::new(7, POLY1, POLY2, 45),
            dec2: Viterbi::new(7, POLY1, POLY2, 45),
            pair: [0; 2],
            met1: 0.0,
            met2: 0.0,
            metric: 0.0,
            sig2: 0.0,
            amp2: 0.0,
            shreg: 1,
            hist: Vec::new(),
            was_locked: false,
            replay: false,
            tf: TextFilter::default(),
            pic_capable,
            pic_state: PIC_NONE,
            emit_half: 0,
            hdr: vec![b' '; 63],
            n_samp: 0,
            pic_start_at: 0,
            pic_acc: 0.0,
            pic_cnt: 0,
            pic_n: 0,
            pic_skip: 0,
            hil: Vec::new(),
            hbuf: Vec::new(),
            hpos: 0,
            bp_taps: Vec::new(),
            bp_buf: Vec::new(),
            bp_pos: 0,
            zr: 0.0,
            zi: 0.0,
            pzr: 0.0,
            pzi: 0.0,
        };
        if pic_capable {
            e.build_hilbert();
        }
        e.build();
        e
    }

    pub(super) fn bw(&self) -> f64 {
        (self.p.tones - 1) as f64 * self.spacing
    }

    pub(super) fn build(&mut self) {
        let p = self.p;
        let f0 = self.centre - self.bw() / 2.0;
        let mut f = Vec::new();
        for t in -(MARGIN as i64)..(p.tones + MARGIN) as i64 {
            for k in 0..PATHS {
                f.push(f0 + (t as f64 + k as f64 / PATHS as f64) * self.spacing);
            }
        }
        self.bank.init(p.symlen, p.fs as f64, &f);
        self.j = f.len();
        self.nalign = 2 * MARGIN * PATHS + PATHS;
        self.align = MARGIN * PATHS;
        self.r = vec![0.0; self.nalign];
        self.e = vec![0.0; self.j];
        self.ph = vec![0.0; HOPS];
        self.ph_n = vec![0; HOPS];
        self.count = 0;
        self.hop_idx = 0;
        self.next_dec = HOPS as u64;
        self.decisions = 0;
        self.inl = Interleaver::new(p.symbits, p.depth, false);
        self.dec1 = Viterbi::new(7, POLY1, POLY2, 45);
        self.dec2 = Viterbi::new(7, POLY1, POLY2, 45);
        self.pair = [0; 2];
        self.hist.clear();
        self.was_locked = false;
        self.symcounter = 0;
        self.met1 = 0.0;
        self.met2 = 0.0;
        self.metric = 0.0;
        self.shreg = 1;
        self.sig2 = 0.0;
        self.amp2 = 0.0;
        self.st.locked = false;
        self.st.snr_db = 0.0;
        self.st.offset_hz = 0.0;
        self.tf = TextFilter::default();
    }

    pub(super) fn sample(&mut self, v: f32) {
        self.n_samp += 1;
        if self.pic_capable {
            self.analytic(v);
        }
        if self.pic_state == PIC_RX {
            self.pic_sample();
            return;
        }
        self.bank.feed(v as f64);
        self.count += 1;
        if self.count >= self.hop {
            self.count = 0;
            self.hop_step();
        }
        if self.pic_state == PIC_WAIT && self.n_samp >= self.pic_start_at {
            self.pic_state = PIC_RX;
            self.pic_acc = 0.0;
            self.pic_cnt = 0;
            self.pic_n = 0;
            self.pic_skip = HILBERT / 2 + 1 + BP / 2;
        }
    }

    pub(super) fn peakness(&self, a: usize) -> f32 {
        let (mut mx, mut sum) = (0.0f64, 0.0f64);
        for i in 0..self.p.tones {
            let m = self.bank.mag(a + i * PATHS);
            mx = mx.max(m);
            sum += m;
        }
        if sum > 1e-12 { (mx / sum) as f32 } else { 0.0 }
    }

    pub(super) fn hop_step(&mut self) {
        self.hop_idx += 1;
        let phase = (self.hop_idx % HOPS as u64) as usize;
        self.ph_n[phase] = (self.ph_n[phase] + 1).min(10);
        let pk = self.peakness(self.align);
        self.ph[phase] += (1.0 / self.ph_n[phase] as f32) * (pk - self.ph[phase]);
        if self.hop_idx < self.next_dec {
            return;
        }
        self.decide();
        let mut best = 0;
        for i in 1..HOPS {
            if self.ph[i] > self.ph[best] {
                best = i;
            }
        }
        let cur = (self.next_dec % HOPS as u64) as i64;
        let mut d = best as i64 - cur;
        if d > HOPS as i64 / 2 {
            d -= HOPS as i64;
        }
        if d < -(HOPS as i64) / 2 {
            d += HOPS as i64;
        }
        let mut adj = 0i64;
        if d != 0 && self.ph[best] > self.ph[cur as usize] * 1.03 + 1e-4 {
            adj = d.signum();
        }
        self.next_dec = (self.next_dec as i64 + HOPS as i64 + adj) as u64;
    }

    pub(super) fn decide(&mut self) {
        self.decisions += 1;
        let nt = self.p.tones;
        let mut m = [0.0f64; 64];
        let (mut sum, mut mx) = (0.0, 0.0);
        for (i, mi) in m.iter_mut().enumerate().take(nt) {
            *mi = self.bank.mag(self.align + i * PATHS);
            sum += *mi;
            mx = f64::max(mx, *mi);
        }
        let wr = (1.0 / 16.0f32).max(1.0 / self.decisions as f32);
        for a in 0..self.nalign {
            let pk = self.peakness(a);
            self.r[a] += (pk - self.r[a]) * wr;
        }
        let we = (1.0 / 32.0f32).max(1.0 / self.decisions as f32);
        for jj in 0..self.j {
            self.e[jj] += (self.bank.energy(jj) as f32 - self.e[jj]) * we;
            if !self.e[jj].is_finite() {
                self.e[jj] = 0.0;
            }
        }
        if self.decisions & 7 == 0 {
            self.realign();
        }
        if sum < 1e-9 {
            return;
        }
        let avg = sum / nt as f64;
        let burst = m[..nt].iter().filter(|&&v| v > 2.0 * avg).count();
        let static_burst = burst == nt;
        let e2: f64 = m[..nt].iter().map(|v| v * v).sum();
        let noise = (e2 - mx * mx) / (nt - 1).max(1) as f64;
        self.sig2 = if self.sig2 > 0.0 {
            decay_avg(self.sig2, noise, 32.0)
        } else {
            noise
        };
        self.amp2 = decay_avg(self.amp2, (mx * mx - self.sig2).max(0.0), 32.0);
        let label: Vec<u32> = (0..nt as u32).map(binary_code).collect();
        let mut sym = [0u8; 8];
        let sb = self.p.symbits;
        fsk_soft_bits(
            &m[..nt],
            &label,
            sb,
            self.amp2.sqrt(),
            self.sig2.max(SNR_CAP * self.amp2),
            SOFT_GAIN,
            &mut sym,
        );
        if static_burst {
            sym[..sb].iter_mut().for_each(|v| *v = 128);
        }
        self.inl.symbols(&mut sym[..sb]);
        for (k, &s) in sym.iter().enumerate().take(sb) {
            self.decode_symbol(s, k);
        }
        let snr = mx / ((sum - mx) / (nt - 1) as f64).max(1e-9);
        self.st.snr_db = (20.0 * snr.max(1e-6).log10()) as f32;
        if !(self.sig2.is_finite() && self.amp2.is_finite()) {
            self.sig2 = 0.0;
            self.amp2 = 0.0;
        }
    }

    pub(super) fn realign(&mut self) {
        let mut bf = 0;
        let mut bs = -1.0f32;
        for f in 0..PATHS {
            let s: f32 = (0..=2 * MARGIN).map(|g| self.r[g * PATHS + f]).sum();
            if s > bs {
                bs = s;
                bf = f;
            }
        }
        let tones = self.p.tones as i64;
        let score = |a: usize| -> f64 {
            let inn: f64 = (0..self.p.tones)
                .map(|i| self.e[a + i * PATHS] as f64)
                .sum();
            let (mut out, mut no) = (0.0, 0);
            for k in [-2i64, -1, tones, tones + 1] {
                let jj = a as i64 + k * PATHS as i64;
                if jj >= 0 && (jj as usize) < self.j {
                    out += self.e[jj as usize] as f64;
                    no += 1;
                }
            }
            inn / tones as f64 - if no > 0 { out / no as f64 } else { 0.0 }
        };
        let mut bg = self.align / PATHS;
        let mut best = score(bg * PATHS + bf);
        if self.decisions >= SETTLE {
            for g in 0..=2 * MARGIN {
                let s = score(g * PATHS + bf);
                if s > best * 1.05 + 1e-12 {
                    best = s;
                    bg = g;
                }
            }
        }
        self.align = bg * PATHS + bf;
        self.st.offset_hz =
            ((self.align as f64 - (MARGIN * PATHS) as f64) / PATHS as f64) * self.spacing;
    }

    pub(super) fn decode_symbol(&mut self, s: u8, k: usize) {
        self.pair[0] = self.pair[1];
        self.pair[1] = s;
        self.symcounter ^= 1;
        let bit;
        if self.p.symbits == 5 || self.p.symbits == 3 {
            if self.symcounter != 0 {
                let (b, met) = self.dec1.decode(self.pair);
                self.met1 = decay_avg(self.met1, met as f64, 50.0);
                if self.met1 < self.met2 {
                    return;
                }
                self.metric = self.met1;
                bit = b;
            } else {
                let (b, met) = self.dec2.decode(self.pair);
                self.met2 = decay_avg(self.met2, met as f64, 50.0);
                if self.met2 < self.met1 {
                    return;
                }
                self.metric = self.met2;
                bit = b;
            }
        } else {
            if self.symcounter != 0 {
                return;
            }
            let (b, met) = self.dec2.decode(self.pair);
            self.met2 = decay_avg(self.met2, met as f64, 50.0);
            self.metric = self.met2;
            bit = b;
        }
        self.emit_half = (k >= self.p.symbits / 2) as usize;
        let shown = ((self.metric - 60.0) * 0.5).clamp(0.0, 100.0);
        self.st.locked = shown >= LOCK_LEVEL;
        if !self.st.locked {
            self.was_locked = false;
            self.shreg = 1;
            self.hist.push(bit as u8);
            if self.hist.len() > BACK {
                self.hist.remove(0);
            }
            return;
        }
        if !self.was_locked {
            self.was_locked = true;
            self.shreg = 1;
            self.replay = true;
            let h = std::mem::take(&mut self.hist);
            for hb in h {
                self.var_bit(hb as u32);
            }
            self.replay = false;
        }
        self.var_bit(bit);
    }

    pub(super) fn var_bit(&mut self, bit: u32) {
        self.shreg = (self.shreg << 1) | bit;
        if self.shreg & 7 == 1 {
            let c = varidec(self.shreg >> 1);
            if c > 0 {
                self.tf.put(&mut self.st.out, c as u32);
                if self.pic_capable && !self.replay && self.pic_state == PIC_NONE {
                    self.pic_header(c as u32);
                }
            }
            self.shreg = 1;
        }
        if self.shreg > 1 << 20 {
            self.shreg = 1;
        }
    }

    /// fldigi's check_picture_header(): "Pic:" <w> "x" <h> ["C"] [";" | "p" <2|4|8> ";"].
    pub(super) fn pic_parse(&mut self, c: u32) -> Option<(usize, usize, bool, usize)> {
        if (b' ' as u32..=b'z' as u32).contains(&c) {
            self.hdr.remove(0);
            self.hdr.push(c as u8);
        }
        let s = &self.hdr;
        let q = s.windows(4).position(|w| w == b"Pic:")?;
        let mut i = q + 4;
        let num = |i: &mut usize| {
            let mut v = 0usize;
            while *i < s.len() && s[*i].is_ascii_digit() && v < 100_000 {
                v = v * 10 + (s[*i] - b'0') as usize;
                *i += 1;
            }
            v
        };
        let w = num(&mut i);
        if s.get(i) != Some(&b'x') {
            return None;
        }
        i += 1;
        let h = num(&mut i);
        let mut col = false;
        if s.get(i) == Some(&b'C') {
            col = true;
            i += 1;
        }
        let mut spp = 8;
        if s.get(i) == Some(&b'p') {
            i += 1;
            match s.get(i) {
                None => return None,
                Some(b'4') => spp = 4,
                Some(b'2') => spp = 2,
                _ => {}
            }
            i += 1;
        }
        if s.get(i) != Some(&b';') {
            return None;
        }
        if w == 0 || h == 0 || w > 4095 || h > 4095 || w * h > 4_000_000 {
            return None;
        }
        Some((w, h, col, spp))
    }

    pub(super) fn pic_header(&mut self, c: u32) {
        let Some((w, h, col, spp)) = self.pic_parse(c) else {
            return;
        };
        self.hdr = vec![b' '; 63];
        self.pic_start_at = self.n_samp + PIC_DELAY[self.variant][self.emit_half];
        self.design_bp(self.centre + self.st.offset_hz);
        self.st.pic = Some(KbdPicture {
            width: w,
            height: h,
            colour: col,
            spp,
            samples_done: 0,
            samples_total: w * h * if col { 3 } else { 1 },
            done: false,
            rgb: vec![0; w * h * 3],
        });
        self.st.pic_dirty = true;
        self.pic_state = PIC_WAIT;
        self.st.busy = true;
    }

    pub(super) fn pic_sample(&mut self) {
        if self.pic_skip > 0 {
            self.pic_skip -= 1;
            return;
        }
        let dr = self.zr * self.pzr + self.zi * self.pzi;
        let di = self.zi * self.pzr - self.zr * self.pzi;
        self.pic_acc += di.atan2(dr) * self.p.fs as f64 / (2.0 * PI);
        self.pic_cnt += 1;
        let bw = self.bw();
        let f0 = self.centre - bw / 2.0 + self.st.offset_hz;
        let Some(pic) = self.st.pic.as_mut() else {
            self.pic_state = PIC_NONE;
            self.st.busy = false;
            return;
        };
        if self.pic_cnt < pic.spp {
            return;
        }
        let v = (256.0 * (self.pic_acc / pic.spp as f64 - f0) / bw).clamp(0.0, 255.0);
        let v = if v.is_finite() { v as u8 } else { 0 };
        self.pic_acc = 0.0;
        self.pic_cnt = 0;
        let w = pic.width;
        let n = self.pic_n;
        self.pic_n += 1;
        if pic.colour {
            let (row, pl, col) = (n / (3 * w), (n / w) % 3, n % w);
            if let Some(px) = pic.rgb.get_mut((row * w + col) * 3 + pl) {
                *px = v;
            }
        } else if let Some(d) = pic.rgb.get_mut(n * 3..n * 3 + 3) {
            d.copy_from_slice(&[v, v, v]);
        }
        pic.samples_done = self.pic_n;
        self.st.pic_dirty = true;
        if self.pic_n >= pic.samples_total {
            pic.done = true;
            self.st.pic_done = true;
            self.pic_state = PIC_NONE;
            self.st.busy = false;
            let keep = self.align;
            let off = self.st.offset_hz;
            self.build();
            self.align = keep;
            self.st.offset_hz = off;
        }
    }
}
