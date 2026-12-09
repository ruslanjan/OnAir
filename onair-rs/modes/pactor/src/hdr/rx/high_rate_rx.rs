// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HighRateRx {
    pub fn new() -> Self {
        let b = block103([0, 0, 0]);
        let mut tk = Vec::new();
        let mut te = Vec::new();
        for k in 1..BLOCK {
            let same_barker = (33..=70).contains(&k) && (k - 32) % 13 != 0;
            if !(known_fixed(k) && known_fixed(k - 1)) && !same_barker {
                continue;
            }
            tk.push(k);
            te.push((psk8(b[k] as i32) * psk8(b[k - 1] as i32).conj()).conj());
        }
        HighRateRx {
            front: Front::new(),
            ybuf: Vec::new(),
            y: Vec::new(),
            y0: 0,
            ny: 0,
            tk,
            te,
            scan: 0,
            lock_scan: 0,
            cand_m: 0.0,
            cand_t: -1,
            cand_c: Cf::default(),
            state: 0,
            t0: 0.0,
            sps: SPS as f64,
            cfo: 0.0,
            bps: 0,
            frames: 0,
            bad_probes: 0,
            good_probes: 0,
            h_prev_pos: 0.0,
            ph_ref: 0.0,
            ph_pos: 0.0,
            ph_hist: VecDeque::new(),
            cir_l0: -6,
            prof_c: [0.0; 16],
            l0_votes: 0,
            prs: Vec::new(),
            frame_k: 1,
            probed_frames: 0,
            sync_before: false,
            supers: Vec::new(),
            in_scale: 1.0,
            eq_noise: 0.05,
            soft: Vec::new(),
            eom_win: 0,
            pending_bits: VecDeque::new(),
            cur_byte: 0,
            cur_bits: 0,
            parser: Parser5066::default(),
            good_est: 0,
            noise_updates: 0,
            block_bad: 0,
            cv_noise: 0.05,
            dd_noise: -1.0,
            st: HdrStatus::default(),
            events: Vec::new(),
            bytes: Vec::new(),
            pdus: Vec::new(),
            ended: Vec::new(),
        }
    }

    pub(super) fn event(&mut self, s: String) {
        self.events.push(s);
    }

    /// The interpolated sample at an absolute position, the frequency error removed (with the correction that was in
    /// force there).
    pub(super) fn at(&self, pos: f64) -> Cf {
        let i = pos.floor() as i64;
        let fr = (pos - i as f64) as f32;
        let a = i - self.y0;
        if a < 0 || a + 1 >= self.y.len() as i64 {
            return Cf::default();
        }
        let v = self.y[a as usize] * (1.0 - fr) + self.y[a as usize + 1] * fr;
        let ph = if pos >= self.ph_pos || self.ph_hist.is_empty() {
            self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS
        } else {
            let mut k = self.ph_hist.len();
            while k > 1 && self.ph_hist[k - 1].0 > pos {
                k -= 1;
            }
            let (gp, gph, gf) = self.ph_hist[k - 1];
            gph - 2.0 * PI * gf * (pos - gp) / FS
        };
        v * Cf::new(ph.cos() as f32, ph.sin() as f32)
    }

    /// A new frequency from sample `pos` on; the phase stays continuous.
    pub(super) fn set_cfo(&mut self, f: f64, pos: f64) {
        self.ph_hist.push_back((self.ph_pos, self.ph_ref, self.cfo));
        if self.ph_hist.len() > 64 {
            self.ph_hist.pop_front();
        }
        let p = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        self.ph_ref = p - 2.0 * PI * (p / (2.0 * PI)).round();
        self.ph_pos = pos;
        self.cfo = if f.is_finite() {
            f.clamp(-300.0, 300.0)
        } else {
            self.cfo
        };
    }

    pub(super) fn pos_of(&self, m: i64) -> f64 {
        self.t0 + m as f64 * self.sps
    }
    pub(super) fn sym_at(&self, m: i64) -> Cf {
        self.at(self.pos_of(m))
    }
    pub(super) fn sample_at(&self, m: i64) -> Cf {
        self.at(self.pos_of(m)) * self.in_scale
    }

    pub fn push(&mut self, x: &[Cf]) {
        for c in x.chunks(4096) {
            self.ybuf.clear();
            self.front.process(c, &mut self.ybuf);
            self.y.extend_from_slice(&self.ybuf);
            self.ny += c.len() as i64;
            self.work();
            let mut keep_from = self.ny - 60_000;
            keep_from = if self.state == 2 {
                keep_from.min(self.h_prev_pos as i64 - 4000)
            } else {
                keep_from.min(self.scan - 4000)
            };
            if keep_from > self.y0 + 48_000 {
                self.y.drain(..(keep_from - self.y0) as usize);
                self.y0 = keep_from;
            }
        }
    }

    pub(super) fn work(&mut self) {
        loop {
            let go = if self.state == 0 {
                self.acquire()
            } else {
                self.track_eq()
            };
            if !go {
                return;
            }
        }
    }

    pub(super) fn acquire(&mut self) -> bool {
        let span = (BLOCK * SPS) as i64 + 4;
        if self.scan < self.y0 + SPS as i64 {
            self.scan = self.y0 + SPS as i64;
        }
        while self.scan + span < self.ny {
            let base = (self.scan - self.y0) as usize;
            let mut c = Cf::default();
            let mut nrm = 0.0f32;
            let mut q = [0.0f32; 4];
            for (i, &k) in self.tk.iter().enumerate() {
                let a = base + k * SPS;
                let p = self.y[a] * self.y[a - SPS].conj();
                c += p * self.te[i];
                let ap = p.norm();
                nrm += ap;
                q[(k / 26).min(3)] += ap;
            }
            let qmax = q.iter().cloned().fold(0.0, f32::max);
            let qmin = q.iter().cloned().fold(f32::MAX, f32::min);
            // uneven quarters: the start or end of a signal, not the block
            let m = if nrm > 0.0 && qmax < 2.0 * qmin {
                (c.norm() / nrm) as f64
            } else {
                0.0
            };
            // two equal paths halve the match
            if m > 0.3 && m > self.cand_m {
                self.cand_m = m;
                self.cand_t = self.scan;
                self.cand_c = c;
            }
            // the highest within a block length: partly overlapping windows already pass the threshold
            if self.cand_t >= 0 && self.scan > self.cand_t + 110 * SPS as i64 {
                let t = self.cand_t;
                let cc = self.cand_c;
                self.cand_m = 0.0;
                self.cand_t = -1;
                self.scan = t + SPS as i64;
                self.lock_scan = t + SPS as i64;
                if self.lock_at(t, cc.arg() as f64 * BAUD / (2.0 * PI)) {
                    return true;
                }
                continue;
            }
            self.scan += 1;
        }
        false
    }

    /// Coherent fit of the D-independent symbols of the 103 block at position t with frequency f.
    pub(super) fn fit_fixed(&mut self, t: f64, f: f64, lo: usize, hi: usize) -> Cf {
        let (ts, cs) = (self.t0, self.cfo);
        self.t0 = t;
        self.cfo = f;
        let b = block103([0, 0, 0]);
        let acc: Cf = (lo..hi)
            .filter(|&k| known_fixed(k))
            .map(|k| self.sym_at(k as i64) * psk8(b[k] as i32).conj())
            .sum();
        self.t0 = ts;
        self.cfo = cs;
        acc
    }

    pub(super) fn best_timing(&mut self, t: i64, f: f64) -> f64 {
        let (mut best_t, mut best_e) = (t as f64, -1.0f32);
        for i in 0..=20 {
            let tt = t as f64 - 1.0 + 0.1 * i as f64;
            let e = self.fit_fixed(tt, f, 0, BLOCK).norm();
            if e > best_e {
                best_e = e;
                best_t = tt;
            }
        }
        best_t
    }

    pub(super) fn lock_at(&mut self, t: i64, _f0: f64) -> bool {
        self.ph_ref = 0.0;
        self.ph_pos = 0.0;
        self.ph_hist.clear();
        // with multipath the differential phase is biased (the probes are periodic): the frequency from the channel
        let f = self.search_freq(t as f64);
        let best_t = self.best_timing(t, f);
        self.t0 = best_t;
        self.cfo = f;
        self.sps = SPS as f64;
        let (ok, mut dv, hh, snr) = self.read_d();
        // with multipath the other paths count as noise in this fit
        if !ok && snr < -8.0 {
            return false;
        }
        if !self.eq_acquire(&mut dv, hh) {
            return false;
        }
        let Some((r, fr)) = from_d(dv) else {
            self.event(format!(
                "preamble with an unknown rate code D = {} {} {}",
                dv[0], dv[1], dv[2]
            ));
            return false;
        };
        // the start of a transmission (the 184 sync symbols just before) or a reinserted preamble?
        let (mut s, mut e) = (Cf::default(), 0.0f32);
        for k in 0..184 {
            let v = self.sym_at(k as i64 - 184);
            s += v * psk8(SYNC184[k] as i32).conj();
            e += v.norm();
        }
        let start = e > 0.0 && s.norm() / e > 0.35;
        self.bps = r;
        self.frames = fr;
        self.bad_probes = 0;
        self.good_probes = 0;
        self.eq_start(start, dv, hh);
        self.h_prev_pos = self.pos_of(BLOCK as i64 - 16);
        self.soft.clear();
        self.cur_byte = 0;
        self.cur_bits = 0;
        self.eom_win = 0;
        self.pending_bits.clear();
        self.state = 2;
        let m = mode_name(r, fr);
        self.st.state = 2;
        self.st.bps = r;
        self.st.frames = fr;
        self.st.cfo_hz = self.cfo;
        self.st.snr_db = snr;
        self.st.messages += 1;
        self.st.mode = m.clone();
        self.event(format!(
            "{}: {m}, frequency error {:+.1} Hz, SNR {snr:.0} dB",
            if start {
                "transmission start"
            } else {
                "joined at a reinserted preamble"
            },
            self.cfo
        ));
        true
    }

    /// D0 D1 D2 from the 103 block at t0 (and the channel there): (fits, D, channel, SNR).
    pub(super) fn read_d(&mut self) -> (bool, [u8; 3], Cf, f64) {
        let a = self.fit_fixed(self.t0, self.cfo, 0, BLOCK);
        let b = block103([0, 0, 0]);
        let hh = a / 64.0;
        let mut dv = [0u8; 3];
        if hh.norm() < 1e-9 {
            return (false, dv, hh, -99.0);
        }
        let (mut er, mut nk) = (0.0f64, 0);
        for k in (0..BLOCK).filter(|&k| known_fixed(k)) {
            er += (self.sym_at(k as i64) - hh * psk8(b[k] as i32)).norm_sqr() as f64;
            nk += 1;
        }
        for i in 0..3 {
            let mut z = Cf::default();
            for k in 0..13 {
                z += self.sym_at((32 + 13 * i + k) as i64) * psk8(BARKER[k] as i32).conj();
            }
            z /= hh;
            let q = (z.arg() as f64 / (PI / 2.0)).round() as i64;
            dv[i] = (q.rem_euclid(4) * 2) as u8;
        }
        let ns = er / nk.max(1) as f64;
        let snr = 10.0 * (hh.norm_sqr() as f64 / ns.max(1e-12)).log10();
        (snr > 0.0, dv, hh, snr)
    }

    /// The channel at lags lo..=hi samples (step) from n known symbols from symbol m0.
    pub(super) fn cir_at(&self, m0: i64, sym: &[u8], lo: i64, hi: i64, step: i64) -> Vec<Cf> {
        let mut c = Vec::new();
        let mut l = lo;
        while l <= hi {
            let a: Cf = sym
                .iter()
                .enumerate()
                .map(|(i, &s)| {
                    self.at(self.pos_of(m0 + i as i64) + l as f64) * psk8(s as i32).conj()
                })
                .sum();
            c.push(a / sym.len() as f32);
            l += step;
        }
        c
    }

    /// The frequency error at a 103-symbol block at sample t: the two mini-probes' channels added coherently over
    /// -96 .. +96 Hz, then the phase change between them (72 symbols apart).
    pub(super) fn search_freq(&mut self, t: f64) -> f64 {
        let (ts, cs, pr, pp0) = (self.t0, self.cfo, self.ph_ref, self.ph_pos);
        let pp: Vec<u8> = PROBE_PLUS.to_vec();
        let pm: Vec<u8> = PROBE_PLUS.iter().map(|&p| (p + 4) & 7).collect();
        self.t0 = t;
        self.ph_ref = 0.0;
        self.ph_pos = t;
        let eval = |s: &mut Self, f: f64| -> (f64, Cf) {
            s.cfo = f;
            let c1 = s.cir_at(0, &pp, -50, 60, 5);
            let c2 = s.cir_at(72, &pm, -50, 60, 5);
            let mut e = 0.0;
            let mut cross = Cf::default();
            for (a, b) in c1.iter().zip(&c2) {
                e += (a + b).norm_sqr() as f64;
                cross += b * a.conj();
            }
            (e, cross)
        };
        let (mut best, mut fb) = (-1.0, 0.0);
        for i in 0..=64 {
            let f = -96.0 + 3.0 * i as f64;
            let (e, _) = eval(self, f);
            if e > best {
                best = e;
                fb = f;
            }
        }
        for _ in 0..2 {
            let (_, cr) = eval(self, fb);
            fb += cr.arg() as f64 * BAUD / (2.0 * PI * 72.0);
        }
        self.t0 = ts;
        self.cfo = cs;
        self.ph_ref = pr;
        self.ph_pos = pp0;
        fb
    }

    // ---- the decision-feedback equaliser ----

    pub(super) fn data_start_of(k: i64) -> i64 {
        let s_idx = (k - 1) / FRAMES_PER_SUPER as i64;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        s_idx * SUPER as i64 + BLOCK as i64 + (f - 1) * FRAME as i64
    }

    /// The 8-PSK number of a known symbol (sync, the 103 block, a mini-probe), or -1 for data.
    pub(super) fn sym_known(&self, m: i64) -> i32 {
        if m < 0 {
            return if self.sync_before && m >= -184 {
                SYNC184[(m + 184) as usize] as i32
            } else {
                -1
            };
        }
        let s_idx = (m / SUPER as i64) as usize;
        let r = (m % SUPER as i64) as usize;
        let Some(si) = self.supers.get(s_idx) else {
            return -1;
        };
        if r < BLOCK {
            return si.blk[r] as i32;
        }
        let q = (r - BLOCK) % FRAME;
        let f = (r - BLOCK) / FRAME + 1;
        if q < DATA {
            return -1;
        }
        let add = if probe_sign(f, si.bps, si.frames) < 0 {
            4
        } else {
            0
        };
        ((PROBE_PLUS[q - DATA] + add) & 7) as i32
    }

    /// The channel from the 31 known symbols at symbol p0, for the 16 lags l0 .. l0 + 15.
    pub(super) fn estimate(&self, p0: i64) -> ProbeEst {
        let l0 = self.cir_l0;
        let mut e = ProbeEst {
            p0,
            c: p0 as f64 + l0 as f64 + 22.5,
            ..ProbeEst::default()
        };
        let sy: Vec<i32> = (0..31).map(|i| self.sym_known(p0 + i)).collect();
        let yv: Vec<Cf> = (l0 + 15..=l0 + 30)
            .map(|m| self.sample_at(p0 + m))
            .collect();
        for l in 0..CIR_N as i64 {
            let mut a = Cf::default();
            for m in l0 + 15..=l0 + 30 {
                let idx = m - (l + l0);
                let s = if (0..31).contains(&idx) {
                    sy[idx as usize]
                } else {
                    -1
                };
                a += yv[(m - l0 - 15) as usize] * psk8c(s).conj();
            }
            e.h[l as usize] = a / 16.0;
            e.e += e.h[l as usize].norm_sqr() as f64;
        }
        e
    }
}
