// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Chan {
    pub(super) fn new(r: f32) -> Chan {
        let mut n = 128;
        while n < 1024 && (n as f32) < 0.0053 * r {
            n <<= 1;
        }
        let mut m = 512;
        while m < 4096 && (m as f32) < 0.0213 * r {
            m <<= 1;
        }
        const Q8: [f32; 4] = [0.5098, 0.6013, 0.9000, 2.5629];
        let sub_hz = 300f32.min(0.2 * r);
        let mut c = Chan {
            rate: r,
            nr: SpecNr::new(n, r),
            nn: NeuralNr::new(r as u32),
            an: AutoNotch::new(m, r),
            manual: Svf::default(),
            man_g: Ramp::default(),
            man_hz: 0.0,
            man_q: 0.0,
            nr_w: Ramp::default(),
            eq_w: Ramp::default(),
            ds_w: Ramp::default(),
            sub_w: Ramp::default(),
            sub: Q8.map(|q| Biquad::highpass(sub_hz, q, r)),
            hp: Biquad::highpass(100.0, 0.707, r),
            pres: Biquad::peaking(2800f32.min(0.4 * r), 1.0, 5.0, r),
            warm: Biquad::peaking(280.0, 0.8, -2.5, r),
            sib: Svf::default(),
            sib_fc: 0.0,
            sib_env: 0.0,
            full_env: 0.0,
            ds_gain: 1.0,
            g_floor: FloorTracker::new(r / 32.0),
            l_floor: FloorTracker::new(r / 32.0),
            g_env_p: 0.0,
            g_gain: 1.0,
            g_hang: 0.0,
            g_open: true,
            g_primed: false,
            g_ctl: 0,
            l_p: 0.0,
            l_gain_db: 0.0,
            l_gain_lin: 1.0,
            l_primed: false,
            nr_mean: 0.0,
            c_nr_w: one_pole(0.010, r),
            c_eq: one_pole(0.020, r),
            c_gate_a: one_pole(0.002, r),
            c_gate_r: one_pole(0.030, r),
            c_env: one_pole(0.025, r),
        };
        c.reset();
        c
    }

    pub(super) fn reset(&mut self) {
        self.nr.reset();
        if let Some(nn) = self.nn.as_mut() {
            nn.reset();
        }
        for b in &mut self.sub {
            b.reset();
        }
        self.an.reset();
        self.manual.reset();
        self.hp.reset();
        self.pres.reset();
        self.warm.reset();
        self.sib.reset();
        self.sub_w = Ramp::default();
        self.man_g = Ramp::default();
        self.nr_w = Ramp::default();
        self.eq_w = Ramp::default();
        self.ds_w = Ramp::default();
        self.sib_env = 0.0;
        self.full_env = 0.0;
        self.ds_gain = 1.0;
        self.g_env_p = 0.0;
        self.g_floor.reset();
        self.l_floor.reset();
        self.g_gain = 0.001; // the chain fades in from silence
        self.g_hang = 0.0;
        self.g_open = true;
        self.g_primed = false;
        self.l_p = 0.0;
        self.l_gain_db = 0.0;
        self.l_gain_lin = 1.0;
        self.l_primed = false;
    }

    pub(super) fn process(&mut self, out: &mut [f32], s: &CleanupSettings) {
        let rate = self.rate;
        // 0. CTCSS / DCS remover
        let tgt = if s.sub_hp { 1.0 } else { 0.0 };
        if !self.sub_w.idle(tgt) {
            let c = one_pole(0.010, rate);
            for v in out.iter_mut() {
                let x = *v;
                let mut y = x;
                for b in &mut self.sub {
                    y = b.run(y);
                }
                *v = x + self.sub_w.step(tgt, c) * (y - x);
            }
        } else {
            for b in &mut self.sub {
                b.reset();
            }
        }
        // 1. notch: automatic, then manual
        if s.auto_notch || self.an.busy() {
            self.an.process(out, s.auto_notch);
        }
        let tgt = if s.notch { 1.0 } else { 0.0 };
        if !self.man_g.idle(tgt) {
            let hz = s.notch_hz.clamp(20.0, 0.45 * rate);
            let q = 60.0 * 0.05f32.powf(s.notch_width); // width 0 -> Q 60, 1 -> Q 3
            if hz != self.man_hz || q != self.man_q {
                self.man_hz = hz;
                self.man_q = q;
                self.manual.set(hz, q, rate);
            }
            let c = one_pole(0.010, rate);
            for v in out.iter_mut() {
                let g = self.man_g.step(tgt, c);
                *v -= g * self.manual.bp(*v);
            }
        } else {
            self.manual.reset();
        }
        // 2. noise reduction (always carries its delay, so a switch does not shift the sound)
        let tgt = if s.nr { 1.0 } else { 0.0 };
        let track = s.nr || self.nr_w.v > 1e-3;
        for v in out.iter_mut() {
            let (wet, dry) = self.nr.tick(*v, s.nr_strength, track);
            let w = self.nr_w.step(tgt, self.c_nr_w);
            *v = dry + w * (wet - dry);
        }
        if track {
            self.nr_mean = self.nr.mean_gain_db;
        }
        // 2b. neural voice noise remover (speech only; untouched while off)
        if let Some(nn) = self.nn.as_mut() {
            nn.process(out, s.neural, s.neural_strength);
        }
        // 3. voice EQ + de-esser
        let tgt = if s.voice { s.voice_amount } else { 0.0 };
        if !self.eq_w.idle(tgt) {
            for v in out.iter_mut() {
                let a = self.eq_w.step(tgt, self.c_eq);
                let x = *v;
                let y = self.warm.run(self.pres.run(self.hp.run(x)));
                *v = x + a * (y - x);
            }
        } else {
            self.hp.reset();
            self.pres.reset();
            self.warm.reset();
        }
        let dtg = if s.deess && rate >= 15000.0 { 1.0 } else { 0.0 };
        if !self.ds_w.idle(dtg) {
            let fc = 6500f32.min(0.42 * rate);
            if self.sib_fc != fc {
                self.sib_fc = fc;
                self.sib.set(fc, 1.6, rate);
            }
            let atk = one_pole(0.001, rate);
            let rel = one_pole(0.040, rate);
            let sm = one_pole(0.003, rate);
            let am = s.deess_amount;
            let thr = 0.35 - 0.15 * am;
            let max_cut = 0.25 + 0.6 * am;
            for v in out.iter_mut() {
                let a = self.ds_w.step(dtg, self.c_eq);
                let x = *v;
                let b = self.sib.bp(x);
                let (ab, ax) = (b.abs(), x.abs());
                self.sib_env += (ab - self.sib_env) * if ab > self.sib_env { atk } else { rel };
                self.full_env += (ax - self.full_env) * if ax > self.full_env { atk } else { rel };
                let mut want = 1.0f32;
                if self.full_env > 1e-4 {
                    let r = self.sib_env / self.full_env;
                    if r > thr {
                        let q = thr / r;
                        want = (1.0 - max_cut).max(q * q);
                    }
                }
                self.ds_gain +=
                    (want - self.ds_gain) * if want < self.ds_gain { atk * 2.0 } else { sm };
                *v = x - a * (1.0 - self.ds_gain) * b;
            }
        } else {
            self.sib.reset();
            self.sib_env = 0.0;
            self.full_env = 0.0;
            self.ds_gain = 1.0;
        }
        // 4. silence gate: mute below the tracked floor + offset, with a hang
        let on = s.gate;
        if on || self.g_gain < 0.999 {
            let sub_dt = 32.0 / rate;
            for v in out.iter_mut() {
                let x = *v;
                if !self.g_primed && x * x > 1e-10 {
                    self.g_env_p = x * x;
                }
                self.g_env_p += (x * x - self.g_env_p) * self.c_env;
                self.g_ctl += 1;
                if self.g_ctl >= 32 {
                    self.g_ctl = 0;
                    let db = 10.0 * (self.g_env_p + 1e-12).log10();
                    self.g_primed = self.g_primed || db > -100.0;
                    let floor = self.g_floor.update(db);
                    let want = !on || (db > floor + s.gate_offset_db && db > -75.0);
                    if want {
                        self.g_hang = 0.15;
                        self.g_open = true;
                    } else {
                        self.g_hang -= sub_dt;
                        if self.g_hang <= 0.0 {
                            self.g_open = false;
                        }
                    }
                }
                let (t, c) = if self.g_open {
                    (1.0, self.c_gate_a)
                } else {
                    (0.001, self.c_gate_r)
                };
                self.g_gain += (t - self.g_gain) * c;
                *v = x * self.g_gain;
            }
        } else {
            self.g_primed = false;
            self.g_floor.reset();
            self.g_open = true;
            self.g_hang = 0.0;
            self.g_env_p = 0.0;
            self.g_gain = 1.0;
        }
        // 5. leveller + soft limiter
        if s.level || self.l_gain_db.abs() > 0.05 {
            let dn = one_pole(0.008, rate / 32.0);
            let up = one_pole(0.600, rate / 32.0);
            let amount = if s.level {
                s.level_amount.clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut prev = self.l_gain_lin;
            for seg in out.chunks_mut(32) {
                let m = seg.len() as f32;
                let e = seg.iter().map(|x| x * x).sum::<f32>() / m;
                if !self.l_primed && e > 1e-10 {
                    self.l_p = e;
                    self.l_primed = true;
                }
                self.l_p += (e - self.l_p) * (1.0 - (-m / (0.05 * rate)).exp());
                let db = 10.0 * (self.l_p + 1e-12).log10();
                let floor = self.l_floor.update(db);
                let mut want = ((s.level_target_db - db) * amount).clamp(-18.0, 18.0);
                if db < -62.0 || (s.level_hold && db < floor + 8.0) {
                    want = want.min(self.l_gain_db); // never boost the noise
                }
                self.l_gain_db +=
                    (want - self.l_gain_db) * if want < self.l_gain_db { dn } else { up };
                self.l_gain_lin = 10f32.powf(self.l_gain_db / 20.0);
                for (j, v) in seg.iter_mut().enumerate() {
                    let gl = prev + (self.l_gain_lin - prev) * (j + 1) as f32 / m;
                    *v = soft_lim(*v * gl);
                }
                prev = self.l_gain_lin;
            }
        } else {
            self.l_primed = false;
            self.l_floor.reset();
            self.l_gain_db = 0.0;
            self.l_gain_lin = 1.0;
            self.l_p = 0.0;
        }
    }
}

impl CleanupChain {
    /// A chain for `rate` (at least 8 kHz), all stages off.
    pub fn new(rate: u32) -> CleanupChain {
        let rate = rate.max(8000);
        let r = rate as f32;
        CleanupChain {
            rate,
            s: CleanupSettings::default(),
            ch: [Chan::new(r), Chan::new(r)],
            in_l: vec![0.0; MAX_CHUNK],
            in_r: vec![0.0; MAX_CHUNK],
            out_l: vec![0.0; MAX_CHUNK],
            out_r: vec![0.0; MAX_CHUNK],
            master: Ramp::default(),
            c_master: one_pole(0.010, r),
            was_idle: true,
            stats: CleanupStats {
                gate_open: true,
                neural_ok: NeuralNr::rate_supported(rate),
                ..Default::default()
            },
        }
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }
    pub fn settings(&self) -> &CleanupSettings {
        &self.s
    }
    pub fn set(&mut self, s: CleanupSettings) {
        self.s = s.clamped();
    }
    pub fn stats(&self) -> CleanupStats {
        self.stats
    }
    /// The delay while the chain is on, samples (with the neural noise
    /// remover on, its delay adds).
    pub fn latency(&self) -> usize {
        let nn = match (&self.ch[0].nn, self.s.neural) {
            (Some(n), true) => n.latency(),
            _ => 0,
        };
        self.ch[0].nr.n + nn
    }
    pub fn reset(&mut self) {
        for c in &mut self.ch {
            c.reset();
        }
        self.master = Ramp::default();
        self.was_idle = true;
    }

    /// Processes interleaved stereo in place (any length).
    pub fn process(&mut self, st: &mut [f32]) {
        for chunk in st.chunks_mut(2 * MAX_CHUNK) {
            self.chunk(chunk);
        }
    }

    fn chunk(&mut self, st: &mut [f32]) {
        let frames = st.len() / 2;
        let tgt = if self.s.master { 1.0 } else { 0.0 };
        if self.master.idle(tgt) {
            self.was_idle = true;
            self.stats = CleanupStats {
                gate_open: true,
                neural_ok: self.ch[0].nn.is_some(),
                ..Default::default()
            };
            return;
        }
        if self.was_idle {
            for c in &mut self.ch {
                c.reset();
            }
            self.was_idle = false;
        }
        let mut mono = true;
        for i in 0..frames {
            let l = if st[2 * i].is_finite() {
                st[2 * i]
            } else {
                0.0
            };
            let r = if st[2 * i + 1].is_finite() {
                st[2 * i + 1]
            } else {
                0.0
            };
            self.in_l[i] = l;
            self.in_r[i] = r;
            mono &= (l - r).abs() <= 1e-6;
        }
        let s = &self.s;
        self.out_l[..frames].copy_from_slice(&self.in_l[..frames]);
        self.ch[0].process(&mut self.out_l[..frames], s);
        if mono {
            let (a, b) = (&self.out_l[..frames], &mut self.out_r[..frames]);
            b.copy_from_slice(a);
        } else {
            self.out_r[..frames].copy_from_slice(&self.in_r[..frames]);
            self.ch[1].process(&mut self.out_r[..frames], s);
        }
        for i in 0..frames {
            let m = self.master.step(tgt, self.c_master);
            st[2 * i] = self.in_l[i] + m * (self.out_l[i] - self.in_l[i]);
            st[2 * i + 1] = self.in_r[i] + m * (self.out_r[i] - self.in_r[i]);
        }
        let c0 = &self.ch[0];
        let mut hz = [0.0; AN_S];
        for (t, h) in hz.iter_mut().enumerate() {
            *h = c0.an.slot_hz(t);
        }
        self.stats = CleanupStats {
            active: true,
            nr_gain_db: if s.nr { c0.nr_mean } else { 0.0 },
            gate_open: !s.gate || c0.g_open,
            notch_hz: hz,
            voice_prob: match (&c0.nn, s.neural) {
                (Some(n), true) => n.vad(),
                _ => 0.0,
            },
            neural_ok: c0.nn.is_some(),
        };
    }
}
