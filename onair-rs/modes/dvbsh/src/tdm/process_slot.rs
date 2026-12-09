// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TdmReceiver {
    /// Input rate and channel width; the symbol rate is searched over table 5.13 for that width unless set.
    pub fn new(fs: f64, bw: f64) -> Self {
        let fs = if fs.is_finite() && fs > 0.0 { fs } else { 1e6 };
        let mut r = TdmReceiver {
            fs,
            bw,
            fixed_rate: 0.0,
            gold_n: 0,
            max_ti_bytes: MAX_TI_BYTES,
            st: TdmStatus::default(),
            cands: Vec::new(),
            cand: 0,
            cand_symbols: 0.0,
            front: front_for(fs, fs / 4.0, 0.25),
            sy: Vec::new(),
            sy_base: 0,
            symbols_in: 0,
            samples_in: 0,
            lock_samples: 0,
            lock_symbols: 0,
            pref: Vec::new(),
            scr: Vec::new(),
            slot_lock: false,
            slot_start: 0,
            w: 0.0,
            bad_fields: 0,
            last_phase: 0.0,
            good_rate: 0.0,
            amp: 1.0,
            sigma2: 0.1,
            slot_idx: 0,
            have_prev_field: false,
            nco_ref: 0,
            nco_ph: 0.0,
            modulation: None,
            frame_lock: false,
            frame_slot: 0,
            slots_per_frame: 0,
            frame_cu: 0,
            missed_sof: 0,
            sf: TdmSignalling::default(),
            sf_ok: false,
            sf_llr: Vec::new(),
            sof_sym: Default::default(),
            frame_bit_pos: 0,
            llr_buf: Vec::new(),
            ti: TimeInterleaver::default(),
            l: Vec::new(),
            data_on: false,
            pat: 4,
            ncw: 0,
            cw_iu: 0,
            g_in: 0,
            iu_acc: Vec::new(),
            cw_llr: Vec::new(),
            cw_idx: None,
            cw_fill: 0,
            cw_valid: false,
            dec: CwDecoder::default(),
            sig_dec: TurboDecoder::default(),
            blocked: false,
            good_power: 0.0,
            tmp: Vec::new(),
        };
        let sof = sof_bits();
        for m in 0..3u8 {
            let k = tdm_bits_per_symbol(m);
            let c = tdm_constellation(m);
            let mut i = 0;
            while i + k <= SOF_BITS {
                let l = (0..k).fold(0usize, |l, j| (l << 1) | sof[i + j] as usize);
                r.sof_sym[m as usize].push(c[l]);
                i += k;
            }
        }
        r.configure();
        r
    }

    pub(super) fn configure(&mut self) {
        self.cands.clear();
        for roll in 0..3u8 {
            for g in (0..4u8).rev() {
                let s = tdm_symbol_rate(self.bw, g, roll);
                if s > 0.0
                    && s * 1.4 < self.fs
                    && !self
                        .cands
                        .iter()
                        .any(|c| (c.0 - s).abs() < 1.0 && c.1 == tdm_roll_off(roll))
                {
                    self.cands.push((s, tdm_roll_off(roll)));
                }
            }
        }
        self.cand = 0;
        self.scr = tdm_scrambling(self.gold_n);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let pilot = Complex32::new(s, s);
        self.pref = (0..SLOT_SYMBOLS)
            .map(|i| {
                if tdm_is_pilot(i) {
                    pilot * self.scr[i]
                } else {
                    Complex32::new(0.0, 0.0)
                }
            })
            .collect();
        self.st = TdmStatus::default();
        self.setup_front();
    }

    pub(super) fn setup_front(&mut self) {
        let (rate, ro) = if self.fixed_rate > 0.0 {
            (self.fixed_rate, 0.25)
        } else {
            self.cands
                .get(self.cand)
                .copied()
                .unwrap_or((self.fs / 4.0, 0.25))
        };
        self.front = front_for(self.fs, rate, ro);
        self.sy.clear();
        self.sy_base = 0;
        self.cand_symbols = 0.0;
        self.slot_lock = false;
        self.frame_lock = false;
        self.modulation = None;
        self.sf_ok = false;
        self.data_on = false;
        self.blocked = false;
        self.good_power = 0.0;
        self.st.level = 0;
        self.st.symbol_rate = rate;
        self.st.rate_candidate = (self.fixed_rate <= 0.0).then_some(self.cand);
        self.st.modulation = None;
    }

    pub fn set_symbol_rate(&mut self, r: f64) {
        self.fixed_rate = if r.is_finite() && r > 0.0 { r } else { 0.0 };
        self.setup_front();
    }
    pub fn set_gold_code(&mut self, n: u32) {
        self.gold_n = n;
        self.configure();
    }
    pub fn set_max_interleaver_bytes(&mut self, b: usize) {
        self.max_ti_bytes = b;
    }
    pub fn reset(&mut self) {
        let keep = self.st.stats;
        self.configure();
        self.st.stats = keep;
    }
    pub fn status(&self) -> TdmStatus {
        self.st
    }

    pub(super) fn sym_at(&self, n: i64) -> Complex32 {
        let i = n - self.sy_base;
        if i < 0 || i as usize >= self.sy.len() {
            return Complex32::new(0.0, 0.0);
        }
        let p = self.nco_ph + self.w * (n - self.nco_ref) as f64;
        self.sy[i as usize] * Complex32::new(p.cos() as f32, -p.sin() as f32)
    }

    // ---- slot search: the pilot fields of four slots, correlated in blocks of 20 symbols
    pub(super) fn search_slot(&mut self) -> bool {
        let need = SLOT_SYMBOLS * 5;
        if self.sy.len() < need {
            return false;
        }
        let e: f64 = self.sy[..SLOT_SYMBOLS * 4]
            .iter()
            .map(|v| v.norm_sqr() as f64)
            .sum();
        let ms = (e / (SLOT_SYMBOLS as f64 * 4.0)).sqrt() as f32;
        let block = |sy: &[Complex32], pref: &[Complex32], at: usize, o: usize| -> Complex32 {
            let mut z = Complex32::new(0.0, 0.0);
            for i in 0..20 {
                z += sy[at + o + i] * pref[o + i].conj();
            }
            z
        };
        let mut m = vec![0f32; SLOT_SYMBOLS];
        for t in 0..SLOT_SYMBOLS {
            let mut acc = 0.0f32;
            for s in 0..4 {
                for f in 0..2 {
                    for b in 0..4 {
                        let o = f * (PILOT_FIELD + SUB_SLOT) + b * 20;
                        acc += block(&self.sy, &self.pref, t + s * SLOT_SYMBOLS, o).norm();
                    }
                }
            }
            m[t] = acc / (ms * 640.0).max(1e-20);
        }
        let mut best = 0;
        for t in 1..SLOT_SYMBOLS {
            if m[t] > m[best] {
                best = t;
            }
        }
        let mut srt = m.clone();
        srt.sort_by(|a, b| a.total_cmp(b));
        let med = srt[SLOT_SYMBOLS / 2];
        if !(m[best] > 0.45 && m[best] > 2.5 * med) {
            let drop = SLOT_SYMBOLS * 3;
            self.sy.drain(..drop);
            self.sy_base += drop as i64;
            return false;
        }
        // frequency: phase steps between the 20-symbol blocks (coarse), then between the two fields of each slot
        let (mut c1, mut c2) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
        for s in 0..4 {
            let mut zf = [Complex32::new(0.0, 0.0); 2];
            for (f, z) in zf.iter_mut().enumerate() {
                let mut zb = [Complex32::new(0.0, 0.0); 4];
                for (b, v) in zb.iter_mut().enumerate() {
                    *v = block(
                        &self.sy,
                        &self.pref,
                        best + s * SLOT_SYMBOLS,
                        f * (PILOT_FIELD + SUB_SLOT) + b * 20,
                    );
                }
                for b in 0..3 {
                    c1 += zb[b + 1] * zb[b].conj();
                }
                *z = zb[0] + zb[1] + zb[2] + zb[3];
            }
            c2 += zf[1] * zf[0].conj();
        }
        let wc = (c1.im as f64).atan2(c1.re as f64) / 20.0;
        let span = (PILOT_FIELD + SUB_SLOT) as f64;
        let res = remainder((c2.im as f64).atan2(c2.re as f64) - wc * span, 2.0 * PI);
        self.w = wc + res / span;
        if !self.w.is_finite() {
            self.w = 0.0;
        }
        self.slot_lock = true;
        self.good_rate = 0.0;
        self.slot_start = self.sy_base + best as i64;
        self.lock_samples = self.samples_in;
        self.lock_symbols = self.symbols_in;
        self.have_prev_field = false;
        self.bad_fields = 0;
        self.slot_idx = 0;
        self.frame_lock = false;
        self.modulation = None;
        self.st.level = self.st.level.max(1);
        true
    }

    /// Phase, amplitude, variance of the pilot field at absolute index s (field f of its slot); true when it is there.
    pub(super) fn field_at(&self, s: i64, f: usize) -> (bool, f64, f64, f64) {
        let o = f * (PILOT_FIELD + SUB_SLOT);
        let mut z = (0.0f64, 0.0f64);
        let mut p = 0.0f64;
        for i in 0..PILOT_FIELD {
            let v = self.sym_at(s + i as i64) * self.pref[o + i].conj();
            z.0 += v.re as f64;
            z.1 += v.im as f64;
            p += v.norm_sqr() as f64;
        }
        let n = PILOT_FIELD as f64;
        let (zr, zi, p) = (z.0 / n, z.1 / n, p / n);
        let a2 = zr * zr + zi * zi;
        let var = (p - a2).max(1e-9);
        (a2 > 0.25 * p, zi.atan2(zr), a2.sqrt(), var)
    }

    pub(super) fn process_slot(&mut self, out: &mut Vec<TsEvent>) -> bool {
        let s = self.slot_start;
        let need = s + (SLOT_SYMBOLS + PILOT_FIELD + 4) as i64;
        if need > self.sy_base + self.sy.len() as i64 {
            return false;
        }
        if self.slot_idx == 0 && !self.have_prev_field {
            self.nco_ref = s;
            self.nco_ph = 0.0;
            self.have_prev_field = true;
        }
        let (ok1, mut p1, a1, v1) = self.field_at(s, 0);
        if ok1 || self.bad_fields > 0 {
            let (mut best_a, mut a0, mut best_d) = (-1.0, 0.0, 0i64);
            let span: i64 = if self.bad_fields > 0 { 32 } else { 2 };
            for d in -span..=span {
                if s + d - self.sy_base < 0 {
                    continue;
                }
                let (there, _, a, _) = self.field_at(s + d, 0);
                if d == 0 {
                    a0 = a;
                }
                if there && a > best_a {
                    best_a = a;
                    best_d = d;
                }
            }
            if best_d != 0 && best_a > 1.5 * a0 {
                self.slot_start += best_d;
                return true;
            }
        }
        let (ok2, mut p2, a2, v2) = self.field_at(s + (PILOT_FIELD + SUB_SLOT) as i64, 1);
        let (ok3, mut p3, _, _) = self.field_at(s + SLOT_SYMBOLS as i64, 0);
        let good = ok1 && ok2 && ok3;
        if !ok1 && !ok2 {
            self.bad_fields += 1;
            let lim = (2.0 * self.front.symbol_rate_now() / SLOT_SYMBOLS as f64).max(50.0);
            if self.bad_fields as f64 > lim {
                self.slot_lock = false;
                self.frame_lock = false;
                self.data_on = false;
                self.st.level = 0;
                return true;
            }
        } else {
            self.bad_fields = 0;
        }
        if !ok1 {
            p1 = self.last_phase;
        }
        if !ok2 {
            p2 = if ok1 { p1 } else { self.last_phase };
        }
        if !ok3 {
            p3 = if ok2 { p2 } else { p1 };
        }
        self.last_phase = if ok3 {
            p3
        } else if ok2 {
            p2
        } else {
            p1
        };
        let u2 = p1 + remainder(p2 - p1, 2.0 * PI);
        let u3 = u2 + remainder(p3 - p2, 2.0 * PI);
        let cen1 = s as f64 + 39.5;
        let cen2 = (s + (PILOT_FIELD + SUB_SLOT) as i64) as f64 + 39.5;
        let cen3 = (s + SLOT_SYMBOLS as i64) as f64 + 39.5;
        if good {
            let r = self.front.symbol_rate_now();
            self.good_rate = if self.good_rate > 0.0 {
                0.95 * self.good_rate + 0.05 * r
            } else {
                r
            };
            self.amp = 0.9 * self.amp + 0.1 * ((a1 + a2) / 2.0).max(1e-3);
            self.sigma2 =
                0.9 * self.sigma2 + 0.1 * ((v1 + v2) / 2.0 / (self.amp * self.amp).max(1e-6)) / 2.0;
            if !self.sigma2.is_finite() || !self.amp.is_finite() {
                self.sigma2 = 0.1;
                self.amp = 1.0;
            }
        }
        let mut d = Vec::with_capacity(SLOT_DATA);
        for i in 0..SLOT_SYMBOLS {
            if tdm_is_pilot(i) {
                continue;
            }
            let pos = (s + i as i64) as f64;
            let ph = if i < PILOT_FIELD + SUB_SLOT {
                p1 + (u2 - p1) * (pos - cen1) / (cen2 - cen1)
            } else {
                u2 + (u3 - u2) * (pos - cen2) / (cen3 - cen2)
            };
            let rot = Complex32::new(ph.cos() as f32, -ph.sin() as f32);
            d.push(self.sym_at(s + i as i64) * self.scr[i].conj() * rot / self.amp as f32);
        }
        // frequency loop: the phase drifts by (u3 - p1) over one slot
        let drift = if good { (u3 - p1) / (cen3 - cen1) } else { 0.0 };
        let drift = if drift.is_finite() { drift } else { 0.0 };
        self.w += 0.5 * drift;
        self.nco_ph += (self.w - 0.5 * drift) * (s + SLOT_SYMBOLS as i64 - self.nco_ref) as f64;
        self.nco_ph = remainder(self.nco_ph, 2.0 * PI);
        self.nco_ref = s + SLOT_SYMBOLS as i64;
        self.slot_start = s + SLOT_SYMBOLS as i64;
        self.slot_done(&d, !ok1 && !ok2, out);
        self.slot_idx += 1;
        let keep = self.slot_start - 40;
        if keep > self.sy_base {
            let n = ((keep - self.sy_base) as usize).min(self.sy.len());
            self.sy.drain(..n);
            self.sy_base += n as i64;
        }
        true
    }

    pub(super) fn sof_score(&self, d: &[Complex32], m: usize) -> f32 {
        let s = &self.sof_sym[m];
        let (mut zr, mut zi, mut ey, mut es) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
        for (y, r) in d.iter().zip(s.iter()) {
            let z = y * r.conj();
            zr += z.re as f64;
            zi += z.im as f64;
            ey += y.norm_sqr() as f64;
            es += r.norm_sqr() as f64;
        }
        ((zr * zr + zi * zi).sqrt() / (ey * es).max(1e-12).sqrt()) as f32
    }
}
