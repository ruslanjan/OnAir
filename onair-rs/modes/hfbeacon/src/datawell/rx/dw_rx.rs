// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DwRx {
    pub fn new(rate: f64) -> DwRx {
        let rate = if rate.is_finite() && rate >= 8000.0 {
            rate
        } else {
            48_000.0
        };
        let da = ((rate / 16_000.0).round() as usize).max(1);
        let d_a1 = ((da as f64).sqrt().ceil() as usize).max(1);
        let d_a2 = ((da as f64 / d_a1 as f64).round() as usize).max(1);
        let r_a = rate / (d_a1 * d_a2) as f64;
        let r_b = r_a / 4.0;
        let win = (0..FFT_N)
            .map(|i| (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / FFT_N as f64).cos()) as f32)
            .collect();
        let mut r = DwRx {
            rate,
            offset: 0.0,
            forced: None,
            r_a,
            r_b,
            mix_ph: Cd::new(1.0, 0.0),
            mix_rot: Cd::new(1.0, 0.0),
            mix_n: 0,
            d_a1,
            d_a2,
            c1: 0,
            c2: 0,
            acc1: Cd::default(),
            acc2: Cd::default(),
            n_in: 0,
            n_wide: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            fft: FftPlan::new(FFT_N),
            win,
            fw: vec![Complex32::default(); FFT_N],
            fw_pos: 0,
            fw_new: 0,
            psd: vec![0.0; FFT_N],
            psd_init: false,
            fbuf: vec![Complex32::default(); FFT_N],
            present: 0,
            absent: 0,
            found: false,
            fc: 0.0,
            bw90: 0.0,
            peak_db: 0.0,
            snr100: 0.0,
            cls: Format::Tone,
            cur_cls: None,
            n_ph: Cd::new(1.0, 0.0),
            fc_used: 0.0,
            f4: Fir::new(lowpass(63, 600.0 / r_a)),
            flp: Fir::new(lowpass(65, 400.0 / r_b)),
            dec4: 0,
            z_prev: Complex32::default(),
            cum: vec![0.0; 8192],
            n_b: 0,
            nl: 2,
            baud_nom: BAUD,
            t_sym: 0.0,
            t_nom: 0.0,
            sym_end: 0.0,
            sp: SHIFT_2FSK,
            lev: [0.0; 4],
            err: [0.25; HYP],
            kcur: HYP_C,
            q: 0.25,
            locked: false,
            lock_lost_at: -1,
            symbols: 0,
            hxv: HxvDecoder::new(),
            bits: Vec::new(),
            abs_base: 0,
            next_analysis: 2.0,
            period: 0,
            period_z: 0.0,
            sync: Sync::default(),
            origin_mod: -1,
            next_frame: -1,
            hit: CrcHit::default(),
            frames_ok: 0,
            frames_bad: 0,
            frames: VecDeque::new(),
            next_report: 0,
        };
        r.set_offset(0.0);
        r
    }

    pub fn set_offset(&mut self, hz: f64) {
        if !hz.is_finite() {
            return;
        }
        self.offset = hz;
        let w = -std::f64::consts::TAU * hz / self.rate;
        self.mix_rot = Cd::new(w.cos(), w.sin());
        self.mix_ph = Cd::new(1.0, 0.0);
    }

    pub fn sig_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }
    pub fn n_levels(&self) -> usize {
        self.nl
    }
    pub fn demod_running(&self) -> bool {
        self.cur_cls.is_some()
    }
    pub fn baud_nom(&self) -> f64 {
        self.baud_nom
    }
    pub fn t_nom(&self) -> f64 {
        self.t_nom
    }
    pub fn r_b(&self) -> f64 {
        self.r_b
    }
    /// The last bits ('0' / '1'), oldest first.
    pub fn bits_tail(&self, n: usize) -> String {
        self.bits[self.bits.len().saturating_sub(n)..]
            .iter()
            .map(|&b| if b != 0 { '1' } else { '0' })
            .collect()
    }

    pub fn reset(&mut self) {
        let (rate, off, forced) = (self.rate, self.offset, self.forced);
        *self = DwRx::new(rate);
        self.forced = forced;
        self.set_offset(off);
    }

    pub(super) fn clear_bits(&mut self) {
        self.bits.clear();
        self.abs_base = 0;
        self.period = 0;
        self.sync = Sync::default();
        self.origin_mod = -1;
        self.next_frame = -1;
        self.hit = CrcHit::default();
    }

    pub(super) fn start_demod(&mut self, c: Format) {
        self.cur_cls = Some(c);
        let four = c == Format::Fsk4;
        self.nl = if four { 4 } else { 2 };
        self.baud_nom = BAUD;
        self.sp = if four { SPACING_4FSK } else { SHIFT_2FSK };
        self.t_nom = self.r_b / self.baud_nom;
        self.t_sym = self.t_nom;
        self.fc_used = self.fc;
        for i in 0..self.nl {
            self.lev[i] = self.fc + (i as f64 - 0.5 * (self.nl - 1) as f64) * self.sp;
        }
        self.sym_end = self.n_b as f64 + self.t_sym;
        self.err = [0.25; HYP];
        self.kcur = HYP_C;
        self.q = 0.25;
        self.locked = false;
        self.symbols = 0;
        self.clear_bits();
        self.hxv.reset();
    }

    pub(super) fn wide(&mut self, z: Complex32) {
        self.n_wide += 1;
        self.fw[self.fw_pos] = z;
        self.fw_pos = (self.fw_pos + 1) % FFT_N;
        self.fw_new += 1;
        if self.fw_new >= HOP {
            self.fw_new = 0;
            self.spectrum();
        }
        if !self.found || self.cls == Format::Tone || self.cur_cls.is_none() {
            return;
        }
        // narrow chain: mix to the signal centre, decimate by 4
        let w = -std::f64::consts::TAU * self.fc_used / self.r_a;
        self.n_ph *= Cd::new(w.cos(), w.sin());
        if self.n_wide & 1023 == 0 {
            let a = self.n_ph.norm();
            self.n_ph = if a > 0.0 && a.is_finite() {
                self.n_ph / a
            } else {
                Cd::new(1.0, 0.0)
            };
        }
        let p = Complex32::new(self.n_ph.re as f32, self.n_ph.im as f32);
        self.f4.push(z * p);
        self.dec4 += 1;
        if self.dec4 < 4 {
            return;
        }
        self.dec4 = 0;
        let o = self.f4.out();
        self.narrow(o);
    }

    pub(super) fn spectrum(&mut self) {
        for i in 0..FFT_N {
            self.fbuf[i] = self.fw[(self.fw_pos + i) % FFT_N] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let a = if self.psd_init { 0.06 } else { 1.0 };
        for (p, v) in self.psd.iter_mut().zip(&self.fbuf) {
            let e = v.norm_sqr() / FFT_N as f32;
            *p += a * (if e.is_finite() { e } else { 0.0 } - *p);
        }
        self.psd_init = true;
    }

    pub(super) fn narrow(&mut self, z: Complex32) {
        self.flp.push(z);
        let zf = self.flp.out();
        let p = zf * self.z_prev.conj();
        self.z_prev = zf;
        let mut d =
            (p.im as f64).atan2(p.re as f64) * self.r_b / std::f64::consts::TAU + self.fc_used;
        if !d.is_finite() {
            d = self.fc_used;
        }
        let mask = self.cum.len() - 1;
        let prev = self.cum[self.n_b as usize & mask];
        self.cum[(self.n_b + 1) as usize & mask] = prev + d;
        self.n_b += 1;
        while (self.n_b as f64) >= self.sym_end + 0.5 * self.t_sym + 1.0 {
            self.symbol();
        }
    }

    pub(super) fn nearest(&self, m: f64) -> (usize, f64) {
        let mut bi = 0;
        let mut bd = f64::INFINITY;
        for i in 0..self.nl {
            let d = (m - self.lev[i]).abs();
            if d < bd {
                bd = d;
                bi = i;
            }
        }
        (bi, bd)
    }

    pub(super) fn symbol(&mut self) {
        let mask = self.cum.len() - 1;
        let step = self.t_sym / 16.0;
        let mut m = [0f64; HYP];
        for k in 0..HYP {
            let e = self.sym_end + (k as f64 - HYP_C as f64) * step;
            let b = e.round() as i64;
            let a = (e - self.t_sym).round() as i64;
            m[k] = if b > a && a >= 0 {
                (self.cum[b as usize & mask] - self.cum[a as usize & mask]) / (b - a) as f64
            } else {
                self.fc_used
            };
            let (_, dist) = self.nearest(m[k]);
            self.err[k] += 0.05 * (dist * dist / (self.sp * self.sp) - self.err[k]);
        }
        let mut kb = self.kcur;
        for k in 0..HYP {
            if self.err[k] < 0.85 * self.err[kb] {
                kb = k;
            }
        }
        self.kcur = kb;
        let (idx, dist) = self.nearest(m[kb]);
        let dn = dist * dist / (self.sp * self.sp);
        self.q += 0.03 * (dn.min(4.0) - self.q);
        if dist < 0.5 * self.sp {
            self.lev[idx] += 0.04 * (m[kb] - self.lev[idx]);
        }
        // the tones may not collapse or run away from the nominal spacing
        let nl = self.nl;
        let s0 = if nl == 4 { SPACING_4FSK } else { SHIFT_2FSK };
        let spm = (self.lev[nl - 1] - self.lev[0]) / (nl - 1) as f64;
        if !(0.6 * s0..=1.5 * s0).contains(&spm) {
            let c0 = 0.5 * (self.lev[0] + self.lev[nl - 1]);
            for i in 0..nl {
                self.lev[i] = c0 + (i as f64 - 0.5 * (nl - 1) as f64) * s0;
            }
        }
        self.sp = (self.lev[nl - 1] - self.lev[0]) / (nl - 1) as f64;
        self.symbols += 1;
        let ctr = 0.5 * (self.lev[0] + self.lev[nl - 1]);
        // clock loop
        let es = (kb as f64 - HYP_C as f64) * step;
        self.sym_end += self.t_sym + 0.02 * es;
        self.t_sym = (self.t_sym + 0.0003 * es).clamp(self.t_nom * 0.98, self.t_nom * 1.02);
        let sh = kb as i64 - HYP_C as i64;
        if sh.abs() >= 4 {
            // far from the middle: move the grid
            self.sym_end += sh as f64 * step;
            let e = self.err;
            for k in 0..HYP {
                self.err[k] = e[(k as i64 + sh).clamp(0, HYP as i64 - 1) as usize];
            }
            self.kcur = HYP_C;
        }
        // lock state
        let r = self.q.sqrt();
        if !self.locked && r < 0.28 && self.symbols > 48 {
            self.locked = true;
        } else if self.locked && r > 0.45 {
            self.locked = false;
        }
        if nl == 2 {
            self.hxv.push_bit(idx as u8); // the parity code of the vectors tells good bits from bad: every symbol goes in
        }
        if self.locked {
            self.lock_lost_at = -1;
            if nl == 2 {
                self.bits.push(idx as u8);
            } else {
                self.bits.push((idx >> 1) as u8);
                self.bits.push((idx & 1) as u8);
            }
            if self.bits.len() > BITS_KEEP {
                let cut = self.bits.len() - BITS_KEEP + 4096;
                self.bits.drain(..cut);
                self.abs_base += cut as i64;
            }
            self.fc_used += 0.002 * (ctr - self.fc_used);
        } else if self.lock_lost_at < 0 {
            self.lock_lost_at = self.n_b;
        } else if (self.n_b - self.lock_lost_at) as f64 > 3.0 * self.r_b && !self.bits.is_empty() {
            // lost for good: the old bits do not continue
            self.abs_base += self.bits.len() as i64;
            self.bits.clear();
            self.period = 0;
            self.sync = Sync::default();
            self.origin_mod = -1;
            self.next_frame = -1;
            self.hit = CrcHit::default();
        }
    }

    pub(super) fn detect(&mut self) {
        if !self.psd_init {
            self.found = false;
            return;
        }
        let n = FFT_N;
        let mut tmp = self.psd.clone();
        tmp.select_nth_unstable_by(n / 2, f32::total_cmp);
        let floor = (tmp[n / 2] as f64).max(1e-20);
        let bin = self.r_a / n as f64;
        let fq = |k: usize| if k < n / 2 { k as f64 } else { k as f64 - n as f64 } * bin;
        let sm: Vec<f32> = (0..n)
            .map(|k| (self.psd[(k + n - 1) % n] + self.psd[k] + self.psd[(k + 1) % n]) / 3.0)
            .collect();
        let mut kp = 0;
        let mut best = 0f32;
        for k in 0..n {
            if fq(k).abs() < 0.82 * 0.5 * self.r_a && sm[k] > best {
                best = sm[k];
                kp = k;
            }
        }
        let pk = 10.0 * (best as f64 / floor).max(1e-30).log10();
        self.peak_db = pk;
        // the cluster: down to twice the floor, bridging gaps of up to 4 bins (the tones of one signal)
        let thr = 2.0 * floor;
        let (mut lo, mut hi) = (0i64, 0i64);
        for dir in [-1i64, 1] {
            let mut k = kp as i64;
            let (mut gap, mut edge) = (0, 0i64);
            for s in 0..400 {
                k = (k + dir).rem_euclid(n as i64);
                if sm[k as usize] as f64 > thr {
                    edge = s + 1;
                    gap = 0;
                } else {
                    gap += 1;
                    if gap > 4 {
                        break;
                    }
                }
            }
            if dir < 0 {
                lo = -edge;
            } else {
                hi = edge;
            }
        }
        let mut tot = 0.0;
        let mut wf = 0.0;
        let mut w = Vec::new();
        for o in lo..=hi {
            let k = (kp as i64 + o).rem_euclid(n as i64) as usize;
            let e = (self.psd[k] as f64 - floor).max(0.0);
            w.push(e);
            tot += e;
            wf += e * (o as f64 * bin);
        }
        let (mut c5, mut c95, mut acc) = (0.0, 0.0, 0.0);
        for (i, e) in w.iter().enumerate() {
            let prev = acc;
            acc += e;
            let fpos = (lo + i as i64) as f64 * bin;
            if prev < 0.05 * tot && acc >= 0.05 * tot {
                c5 = fpos;
            }
            if prev < 0.95 * tot && acc >= 0.95 * tot {
                c95 = fpos;
            }
        }
        let ok = pk >= 8.0 && tot > 0.0;
        if ok {
            self.present = (self.present + 1).min(100);
            self.absent = 0;
        } else {
            self.absent = (self.absent + 1).min(100);
            self.present = 0;
        }
        if !self.found && self.present >= 3 {
            self.found = true;
        }
        if self.found && self.absent >= 12 {
            self.found = false;
        }
        if !ok {
            if !self.found {
                self.snr100 = 0.0;
            }
            return;
        }
        self.bw90 = (c95 - c5).max(bin);
        let cen = fq(kp) + wf / tot;
        self.snr100 = 10.0 * (tot / (floor * 100.0 / bin)).max(1e-6).log10();
        // measured: the sigidwiki 2FSK recording 161 Hz, 4FSK 248 Hz at 90 % of the power; the synthetic ones about 85 and 280
        let mut c = if self.bw90 < 35.0 {
            Format::Tone
        } else if self.bw90 < 205.0 {
            Format::Fsk2
        } else {
            Format::Fsk4
        };
        if let Some(f) = self.forced {
            c = f;
        }
        self.fc = cen;
        if !self.found {
            self.cls = c;
            return;
        }
        self.cls = c;
        if self.cls == Format::Tone {
            self.cur_cls = None;
            self.locked = false;
            return;
        }
        if self.cur_cls != Some(self.cls) {
            self.start_demod(self.cls);
        }
        if !self.locked && (self.fc_used - self.fc).abs() > 3.0 {
            self.fc_used += 0.3 * (self.fc - self.fc_used); // before the lock, follow the spectrum
        }
    }

    pub(super) fn cut_frames(
        win: &[u8],
        win_abs: i64,
        org: i64,
        l: usize,
        max: usize,
    ) -> Vec<Vec<u8>> {
        let li = l as i64;
        let first = win_abs + (org - win_abs).rem_euclid(li);
        let mut v = Vec::new();
        let mut s = first;
        while s + li <= win_abs + win.len() as i64 {
            let a = (s - win_abs) as usize;
            v.push(win[a..a + l].to_vec());
            s += li;
        }
        if v.len() > max {
            v.drain(..v.len() - max);
        }
        v
    }
}
