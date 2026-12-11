// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One channel: the DSP chain and the sync search.

use super::*;

impl DcrChan {
    pub(super) fn new(tag: &str, fs: f64, off: f64, t0: f64) -> Option<Self> {
        let d = ((fs / 48000.0).floor() as usize).max(1);
        let mut dec = Decimator::default();
        if !dec.configure(fs, d, 8000.0) {
            return None;
        }
        let fd = dec.out_rate();
        // the narrow channel filter: Blackman sinc, -6 dB at 5 kHz
        let nt = (((1.1 * fd / 1000.0).round() as usize) | 1).max(31);
        let fcn = 5000.0 / fd;
        let mut nh = vec![0f32; nt];
        let mut sum = 0.0;
        for (i, v) in nh.iter_mut().enumerate() {
            let m = i as f64 - (nt - 1) as f64 / 2.0;
            let sc = if m == 0.0 {
                2.0 * fcn
            } else {
                (2.0 * PI * fcn * m).sin() / (PI * m)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (nt - 1) as f64).cos();
            *v = (sc * w) as f32;
            sum += *v as f64;
        }
        nh.iter_mut().for_each(|v| *v /= sum as f32);
        let mut c = DcrChan {
            tag: tag.into(),
            fs,
            off,
            ph: 0.0,
            fd,
            step: fd / KFS,
            t0,
            nd: 0,
            dec,
            nhist: vec![C32::new(0.0, 0.0); 2 * nt],
            nh,
            n_pos: 0,
            afc_hz: 0.0,
            rot: (1.0, 0.0),
            rot_step: (1.0, 0.0),
            rot_n: 0,
            prev_z: C32::new(0.0, 0.0),
            have_f: false,
            f_prev: 0.0,
            in_idx: 0,
            pos: 1.0,
            lvl: 0.0,
            chain: Chain::new(),
            st: Stats::default(),
            last_good: -1e9,
            err_bits: 0.0,
            all_bits: 0.0,
            rich: 0,
            have_rich: false,
            asm_bits: [0; 72],
            asm_type: 0,
            asm_got: 0,
            asm_rem: 0,
            asm_on: false,
            call: Call::default(),
            last_uc: -1,
            last_csm: String::new(),
            pending_csm: String::new(),
            shown_csm: String::new(),
            last_mfr_key: String::new(),
            last_data: String::new(),
            conf_key: String::new(),
            conf_sec: -1e9,
            shown_csm_sec: -1e9,
            last_idle_sec: -1e9,
            last_mfr_sec: -1e9,
            last_data_sec: -1e9,
        };
        c.reset_dsp();
        Some(c)
    }

    pub(super) fn now(&self) -> f64 {
        self.t0 + self.nd as f64 / self.fd
    }

    pub(super) fn reset_dsp(&mut self) {
        self.dec.reset();
        self.nhist.fill(C32::new(0.0, 0.0));
        self.n_pos = 0;
        self.afc_hz = 0.0;
        self.rot = (1.0, 0.0);
        self.rot_step = (1.0, 0.0);
        self.rot_n = 0;
        self.prev_z = C32::new(0.0, 0.0);
        self.have_f = false;
        self.f_prev = 0.0;
        self.in_idx = 0;
        self.pos = 1.0;
        self.chain.init();
        self.lvl = 0.0;
    }

    pub(super) fn feed(&mut self, x: &[C32], out: &mut Sink) {
        let dp = -2.0 * PI * self.off / self.fs;
        for &s in x {
            let v = if self.off != 0.0 {
                let r = s * C32::new(self.ph.cos() as f32, self.ph.sin() as f32);
                self.ph += dp;
                if self.ph > PI {
                    self.ph -= 2.0 * PI;
                } else if self.ph < -PI {
                    self.ph += 2.0 * PI;
                }
                r
            } else {
                s
            };
            if let Some(a) = self.dec.push(v) {
                self.nd += 1;
                self.narrow(a, out);
            }
        }
        self.poll(out);
    }

    pub(super) fn poll(&mut self, out: &mut Sink) {
        if self.call.active && self.now() - self.call.last > 1.5 {
            self.end_call(false, out);
        }
    }
    pub(super) fn decoding(&self) -> bool {
        self.now() - self.last_good < 6.0
    }
    pub(super) fn level_db(&self) -> f32 {
        if self.lvl > 0.0 {
            to_db(self.lvl as f32)
        } else {
            -120.0
        }
    }

    pub(super) fn narrow(&mut self, a: C32, out: &mut Sink) {
        let r = C32::new(self.rot.0 as f32, self.rot.1 as f32);
        let (c, s) = self.rot;
        let (sc, ss) = self.rot_step;
        self.rot = (c * sc - s * ss, c * ss + s * sc);
        self.rot_n += 1;
        if self.rot_n >= 4096 {
            self.rot_n = 0;
            let m = self.rot.0.hypot(self.rot.1).max(1e-12);
            self.rot = (self.rot.0 / m, self.rot.1 / m);
        }
        let n = self.nh.len();
        let inp = a * r;
        self.nhist[self.n_pos] = inp;
        self.nhist[self.n_pos + n] = inp;
        self.n_pos = (self.n_pos + 1) % n;
        let x = &self.nhist[self.n_pos..self.n_pos + n];
        let mut acc = C32::new(0.0, 0.0);
        for (v, h) in x.iter().zip(self.nh.iter()) {
            acc += *v * *h;
        }
        self.demod(acc, out);
    }

    pub(super) fn afc(&mut self, hz: f64) {
        if (self.afc_hz + hz).abs() > 3500.0 {
            return;
        }
        self.afc_hz += hz;
        let w = -2.0 * PI * self.afc_hz / self.fd;
        self.rot_step = (w.cos(), w.sin());
        self.chain.d -= hz;
    }

    pub(super) fn demod(&mut self, a: C32, out: &mut Sink) {
        self.lvl = 0.999 * self.lvl + 0.001 * a.norm_sqr() as f64;
        let dz = a * self.prev_z.conj();
        self.prev_z = a;
        let f = (dz.im.atan2(dz.re) as f64 * self.fd / (2.0 * PI)) as f32;
        if !self.have_f {
            self.have_f = true;
            self.f_prev = f;
            self.in_idx = 0;
            return;
        }
        self.in_idx += 1;
        while self.pos <= self.in_idx as f64 {
            let frac = (self.pos - (self.in_idx - 1) as f64) as f32;
            self.chain.push(self.f_prev + (f - self.f_prev) * frac);
            self.pos += self.step;
            self.chain_step(out);
        }
        self.f_prev = f;
    }

    pub(super) fn sync_ok(v: &[f32], g: f64, d: f64) -> bool {
        if g.abs() < 0.4 * UNIT_HZ || g.abs() > 1.8 * UNIT_HZ {
            return false;
        }
        (0..FSW_SYM).all(|k| nearest_level((v[k] as f64 - d) / g) == FSW[k])
    }

    pub(super) fn chain_step(&mut self, out: &mut Sink) {
        let last = self.chain.yn - 1 - 2 * SD;
        if last < FSW_SYM as i64 * SPS {
            return;
        }
        if self.chain.mode == Mode::Search {
            let v = self.chain.fsw_at(last);
            let r = pearson(&v, &FSW);
            if r.abs() > 0.85 && r.abs() > self.chain.cand_r {
                let (g, d) = ls_fit(&v, &FSW);
                if Self::sync_ok(&v, g, d) {
                    self.chain.cand_n = last;
                    self.chain.cand_r = r.abs();
                }
            }
            if self.chain.cand_n >= 0 && last - self.chain.cand_n > SPS / 2 {
                let c = &mut self.chain;
                c.fs = c.cand_n;
                c.cand_n = -1;
                c.cand_r = 0.0;
                let v = c.fsw_at(c.fs);
                (c.g, c.d) = ls_fit(&v, &FSW);
                c.mode = Mode::Track;
                c.miss = 0;
                c.decoded = false;
                c.bad = 0;
                self.st.syncs += 1;
                out.energy();
            }
            return;
        }
        if !self.chain.decoded && last >= self.chain.fs + PAYLOAD_SYM as i64 * SPS {
            self.chain.decoded = true;
            let ok = self.decode_frame(out);
            self.chain.bad = if ok { 0 } else { self.chain.bad + 1 };
            if self.chain.bad >= 3 {
                self.chain.mode = Mode::Search;
                self.lost(out);
                return;
            }
        }
        let w = (SPS / 4).max(2);
        let nominal = self.chain.fs + FRAME_SYM as i64 * SPS;
        if last < nominal + w {
            return;
        }
        let c = &mut self.chain;
        let (mut best, mut bn) = (-2f32, nominal);
        let sgn = if c.g > 0.0 { 1.0 } else { -1.0 };
        for e in nominal - w..=nominal + w {
            let r = pearson(&c.fsw_at(e), &FSW) * sgn;
            if r > best {
                best = r;
                bn = e;
            }
        }
        let v = c.fsw_at(bn);
        let (bg, bd) = ls_fit(&v, &FSW);
        let lr = (bg / c.g).abs();
        if best > 0.6
            && bg * c.g > 0.0
            && (Self::sync_ok(&v, bg, bd) || (best > 0.8 && lr > 0.6 && lr < 1.6))
        {
            c.fs = bn;
            c.g = 0.5 * c.g + 0.5 * bg;
            c.d = 0.5 * c.d + 0.5 * bd;
            c.miss = 0;
        } else {
            c.miss += 1;
            if c.miss <= 2 {
                c.fs = nominal;
            } else {
                c.mode = Mode::Search;
                self.lost(out);
                return;
            }
        }
        self.chain.decoded = false;
    }

    pub(super) fn post(&self, kind: &str, id: &str, text: String, out: &mut Sink) {
        let id = if self.tag.is_empty() {
            id.to_string()
        } else {
            format!("{} {}", self.tag, id)
        };
        out.row(kind, id, text, self.level_db());
    }
}
