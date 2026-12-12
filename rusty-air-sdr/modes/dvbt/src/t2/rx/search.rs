// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl T2Demod {
    pub fn new(fs: f64) -> Self {
        T2Demod {
            fs,
            buf: Vec::new(),
            base: 0,
            scan_pos: 0,
            phase: Phase::Search,
            misses: 0,
            p1: None,
            fft_code: 0,
            n: 0,
            g: 0,
            gi: None,
            n_p2: 0,
            cfo: 0.0,
            sro: 0.0,
            frame_syms: 0,
            last_p1: None,
            pre: None,
            post: None,
            pm: None,
            want_plp: None,
            fft: None,
            p1fft: Fft::new(1024),
            interp: GridInterp::default(),
            bb: BbUnpacker::new(),
            out: Vec::new(),
            frames: 0,
            blocks_ok: 0,
            blocks_failed: 0,
            packets: 0,
            snr_db: 0.0,
            smooth: 0,
            level: 0,
            plp: None,
            plp_id: None,
            note: String::new(),
            l1_fails: 0,
            narrow: None,
            p1_count: 0,
            p1_spacing: None,
            last_p1_pos: None,
            p1_budget: NARROW_P1_TRIES,
            cp_frames: 0,
            gi_seen: None,
            gi_checked: None,
            l1_ok: 0,
            l1_failed: 0,
        }
    }

    pub fn reset(&mut self) {
        let (fs, want, narrow) = (self.fs, self.want_plp, self.narrow);
        *self = T2Demod::new(fs);
        self.want_plp = want;
        self.narrow = narrow;
    }

    /// The band the radio passes (Hz relative to the tuned frequency, low and high) when it is narrower than the
    /// channel; None for the whole channel. A change between whole and partial starts the search again.
    pub fn set_narrow(&mut self, vis: Option<(f64, f64)>) {
        let was = self.narrow.is_some();
        self.narrow = vis;
        if was != vis.is_some() {
            self.reset();
        }
    }

    /// The data PLP to decode (None: the first).
    pub fn set_plp(&mut self, id: Option<u32>) {
        self.want_plp = id;
    }

    /// Partial band: a DVB-T2 signal is there. Three P1s in a row with the same fields, and the symbols after the
    /// last two had a cyclic prefix at the FFT size the P1 gave (a narrow carrier can look like a P1; it has no
    /// OFDM symbols after it).
    pub fn narrow_found(&self) -> bool {
        self.narrow.is_some() && self.p1_count >= 3 && self.cp_frames >= 2
    }

    /// True once an L1-pre was decoded (the signal is DVB-T2).
    pub fn locked(&self) -> bool {
        self.level >= 2
    }

    pub fn status(&self) -> T2Status {
        T2Status {
            level: self.level,
            s1: self.p1.map_or(0, |p| p.s1),
            fft_name: if self.n > 0 {
                fft_mode(self.fft_code).map_or("?", |m| m.name)
            } else {
                ""
            },
            gi: self.gi,
            pre: self.pre.clone(),
            post: self.post.clone(),
            plp: self.plp,
            plp_id: self.plp_id,
            snr_db: self.snr_db,
            cfo_hz: self.cfo,
            clock_ppm: self.sro * 1e6,
            frames: self.frames,
            blocks_ok: self.blocks_ok,
            blocks_failed: self.blocks_failed,
            packets: self.packets,
            note: self.note.clone(),
            p1_count: self.p1_count,
            p1_spacing_s: self.p1_spacing.map(|v| v / self.fs),
            s1_seen: self.p1.is_some_and(|p| p.s1_seen),
            cp_frames: self.cp_frames,
            gi_seen: self.gi_seen,
            l1_ok: self.l1_ok,
            l1_failed: self.l1_failed,
        }
    }

    pub(super) fn end(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    pub(super) fn at(&self, i: i64) -> Complex32 {
        let k = i - self.base;
        if k >= 0 && (k as usize) < self.buf.len() {
            self.buf[k as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    /// Samples in; packets and loss marks out.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<FecOut>) {
        self.buf.extend_from_slice(x);
        self.p1_budget =
            (self.p1_budget + NARROW_P1_TRIES * x.len() as f64 / self.fs).min(NARROW_P1_TRIES);
        let mut guard = 0;
        while self.step() {
            guard += 1;
            if guard > 10_000 {
                break;
            }
        }
        out.append(&mut self.out);
        self.trim();
    }

    pub(super) fn trim(&mut self) {
        let keep_from = match self.phase {
            Phase::Search => self.scan_pos - 4096,
            Phase::Expect(p) => p as i64 - self.search_window() - 8192,
            Phase::Frame(p) => p as i64 - 8192,
        };
        let cut = keep_from - self.base;
        if cut > 1 << 16 {
            let cut = (cut as usize).min(self.buf.len());
            self.buf.drain(..cut);
            self.base += cut as i64;
        }
        if self.buf.len() > MAX_BUF {
            // nothing consumes the samples (a frame longer than any T2 frame): start over
            let drop = self.buf.len() - (1 << 20);
            self.buf.drain(..drop);
            self.base += drop as i64;
            self.phase = Phase::Search;
            self.scan_pos = self.base;
        }
    }

    pub(super) fn search_window(&self) -> i64 {
        let fl = self.frame_len() as f64;
        (600.0 + fl * 200e-6) as i64
    }

    pub(super) fn frame_len(&self) -> usize {
        P1_LEN + self.frame_syms * (self.n + self.g)
    }

    pub(super) fn step(&mut self) -> bool {
        match self.phase {
            Phase::Search => {
                let lo = self.scan_pos.max(self.base + P1_B as i64);
                let hi = self.end() - P1_LEN as i64 - 1;
                if hi - lo < 2 * PEAK_HALF + 4096 {
                    return false;
                }
                match self.search(lo, hi, true) {
                    Some(p) => {
                        self.found_p1(p, false);
                        true
                    }
                    None => {
                        self.scan_pos = hi - 2 * PEAK_HALF;
                        false
                    }
                }
            }
            Phase::Expect(pos) => {
                let w = self.search_window();
                let lo = (pos as i64 - w).max(self.base + P1_B as i64);
                let hi = pos as i64 + w;
                if self.end() < hi + P1_LEN as i64 + PEAK_HALF + 2 {
                    return false;
                }
                match self.search(lo, hi, false) {
                    Some(p) => {
                        self.misses = 0;
                        self.found_p1(p, true);
                    }
                    None => {
                        self.misses += 1;
                        if self.misses >= 3 || self.p1.is_none() {
                            self.lose("no P1 where it was expected");
                            self.phase = Phase::Search;
                            self.scan_pos = lo;
                        } else {
                            // fly on: the frame where the P1 should have been
                            self.phase = Phase::Frame(pos);
                        }
                    }
                }
                true
            }
            Phase::Frame(pos) => self.frame(pos),
        }
    }

    pub(super) fn lose(&mut self, why: &str) {
        self.note = why.to_owned();
        self.level = self.level.min(1);
        self.bb.lost(&mut Collect(&mut self.out, &mut self.packets));
    }

    // ------------------------------------------------------------------ P1
    /// The P1 metric at every position in [lo, hi]; the best peak above the threshold that is a maximum within
    /// +-PEAK_HALF and decodes.
    pub(super) fn search(&mut self, lo: i64, hi: i64, full: bool) -> Option<P1Info> {
        let from = lo - P1_B as i64;
        let to = hi + P1_LEN as i64;
        if from < self.base || to > self.end() {
            return None;
        }
        let n = (to - from) as usize;
        let x = &self.buf[(from - self.base) as usize..(to - self.base) as usize];
        // prefix sums of x[i] x*[i+542] e^-j2pi i/1024, x[i] x*[i-482] e^-j2pi i/1024 and |x|^2
        let mut pc = vec![(0f64, 0f64); n + 1];
        let mut pb = vec![(0f64, 0f64); n + 1];
        let mut pe = vec![0f64; n + 1];
        let tab: Vec<(f32, f32)> = (0..1024)
            .map(|i| {
                let a = -2.0 * PI * i as f64 / 1024.0;
                (a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let (mut cr, mut ci, mut br, mut bi, mut e) = (0f64, 0f64, 0f64, 0f64, 0f64);
        for i in 0..n {
            let a = x[i];
            let (c, s) = tab[((from + i as i64) & 1023) as usize];
            if i + P1_C < n {
                let y = x[i + P1_C];
                let tr = a.re * y.re + a.im * y.im;
                let ti = a.im * y.re - a.re * y.im;
                cr += (tr * c - ti * s) as f64;
                ci += (tr * s + ti * c) as f64;
            }
            if i >= P1_B {
                let y = x[i - P1_B];
                let tr = a.re * y.re + a.im * y.im;
                let ti = a.im * y.re - a.re * y.im;
                br += (tr * c - ti * s) as f64;
                bi += (tr * s + ti * c) as f64;
            }
            e += a.norm_sqr() as f64;
            pc[i + 1] = (cr, ci);
            pb[i + 1] = (br, bi);
            pe[i + 1] = e;
        }
        let off = (lo - from) as usize;
        let cnt = (hi - lo + 1) as usize;
        let mut m = vec![0f32; cnt];
        for (j, mv) in m.iter_mut().enumerate() {
            let d = off + j;
            let sc = (pc[d + P1_C].0 - pc[d].0, pc[d + P1_C].1 - pc[d].1);
            let sb = (
                pb[d + P1_LEN].0 - pb[d + P1_C + P1_A].0,
                pb[d + P1_LEN].1 - pb[d + P1_C + P1_A].1,
            );
            let en = 0.5 * (pe[d + P1_LEN] - pe[d]);
            let v = if en > 1e-12 {
                ((sc.0 * sc.0 + sc.1 * sc.1).sqrt() + (sb.0 * sb.0 + sb.1 * sb.1).sqrt()) / en
            } else {
                0.0
            };
            *mv = if v.is_finite() { v as f32 } else { 0.0 };
        }
        // candidates: local maxima above the threshold, strongest first
        let w = PEAK_HALF as usize;
        let mut cands: Vec<usize> = Vec::new();
        let mut j = 0;
        while j < cnt {
            if (m[j] as f64) < P1_THRESHOLD {
                j += 1;
                continue;
            }
            let a = j.saturating_sub(w);
            let b = (j + w).min(cnt - 1);
            let peak = (a..=b).all(|k| m[k] < m[j] || (m[k] == m[j] && k >= j));
            if peak {
                // a peak at the edge of a full search may continue past it: leave it for the next pass
                if full && j + w >= cnt {
                    break;
                }
                cands.push(j);
                j += w;
            } else {
                j += 1;
            }
        }
        cands.sort_by(|&a, &b| m[b].total_cmp(&m[a]));
        for j in cands {
            if self.narrow.is_some() && full {
                // a partial-band P1 decode tries hundreds of carrier offsets: a budget per second of signal for the
                // blind search (not for the window where the next P1 is expected)
                if self.p1_budget < 1.0 {
                    break;
                }
                self.p1_budget -= 1.0;
            }
            let d = lo + j as i64;
            let doff = off + j;
            let sc = (
                pc[doff + P1_C].0 - pc[doff].0,
                pc[doff + P1_C].1 - pc[doff].1,
            );
            // arg(sc e^{+j2pi d/1024}) = -2 pi f 542 / fs
            let rot = 2.0 * PI * ((d & 1023) as f64) / 1024.0;
            let ph = sc.1.atan2(sc.0) + rot;
            let cfo_c = -wrap_pi(ph) * self.fs / (2.0 * PI * P1_C as f64);
            if let Some(p) = self.decode_p1(d, cfo_c) {
                return Some(p);
            }
        }
        None
    }

    pub(super) fn decode_p1(&mut self, d: i64, cfo_c: f64) -> Option<P1Info> {
        if let Some(vis) = self.narrow {
            return self.decode_p1_narrow(d, cfo_c, vis);
        }
        let step = self.fs / P1_C as f64;
        let rnd = p1_randomiser();
        let bit = |bytes: &[u8], i: usize| ((bytes[i >> 3] >> (7 - (i & 7))) & 1) as f64;
        let mut best: Option<(f64, u8, u8, f64)> = None;
        let mut y = vec![Complex32::new(0.0, 0.0); 1024];
        for k in -17i32..=17 {
            let cfo = cfo_c + k as f64 * step;
            let w = -2.0 * PI * cfo / self.fs;
            for t in 0..1024 {
                y[t] = self.at(d + (P1_C + t) as i64);
            }
            rotate(&mut y, w * (d + P1_C as i64) as f64 % (2.0 * PI), w);
            self.p1fft.forward(&mut y);
            let mut z = [Complex32::new(0.0, 0.0); 384];
            let mut prev = Complex32::new(0.0, 0.0);
            let mut tot = 0f64;
            for i in 0..384 {
                let f = P1_ACTIVE_CARRIERS[i] as i64 + 86 - 512;
                let v = y[f.rem_euclid(1024) as usize] * rnd[i];
                if i > 0 {
                    z[i] = v * prev.conj();
                    tot += z[i].norm() as f64;
                }
                prev = v;
            }
            if !(tot > 0.0) || !tot.is_finite() {
                continue;
            }
            let (mut bs1, mut i1) = (-1e30, 0u8);
            for s in 0..8 {
                let mut sc = 0.0;
                for i in 1..64 {
                    sc += (1.0 - 2.0 * bit(&S1_PATTERNS[s], i)) * z[i].re as f64;
                }
                for i in 0..64 {
                    sc += (1.0 - 2.0 * bit(&S1_PATTERNS[s], i)) * z[320 + i].re as f64;
                }
                if sc > bs1 {
                    bs1 = sc;
                    i1 = s as u8;
                }
            }
            let (mut bs2, mut i2) = (-1e30, 0u8);
            for s in 0..16 {
                let mut sc = 0.0;
                for i in 0..256 {
                    sc += (1.0 - 2.0 * bit(&S2_PATTERNS[s], i)) * z[64 + i].re as f64;
                }
                if sc > bs2 {
                    bs2 = sc;
                    i2 = s as u8;
                }
            }
            let conf = (bs1 + bs2) / tot;
            if best.is_none_or(|b| conf > b.0) {
                best = Some((conf, i1, i2, cfo));
            }
        }
        let (conf, s1, s2, cfo) = best?;
        (conf >= P1_MIN_CONF && s1 < 5).then_some(P1Info {
            pos: d,
            s1,
            s1_seen: true,
            s2,
            cfo,
        })
    }

    pub(super) fn found_p1(&mut self, p: P1Info, tracked: bool) {
        self.scan_pos = p.pos + P1_LEN as i64;
        // P1s in a row with the same fields, at most 2 s apart (a T2 frame is at most 250 ms)
        let same = self.p1.is_some_and(|q| q.s1 == p.s1 && q.s2 == p.s2);
        match self.last_p1_pos {
            Some(l) if same && p.pos > l && ((p.pos - l) as f64) < 2.0 * self.fs => {
                self.p1_count += 1;
                let gap = (p.pos - l) as f64;
                self.p1_spacing = Some(self.p1_spacing.map_or(gap, |s: f64| s.min(gap)));
            }
            _ => {
                self.p1_count = 1;
                self.p1_spacing = None;
                self.cp_frames = 0;
            }
        }
        self.last_p1_pos = Some(p.pos);
        let code = match p.s2 >> 1 {
            6 => 1,
            7 => 5,
            c => c,
        };
        let usable = matches!(p.s1, 0 | 3) && code <= 5;
        if !usable {
            // MISO, non-T2 or a FEF: nothing to demodulate here
            self.note = format!("P1: {} (not demodulated)", s1_name(p.s1));
            self.p1 = Some(p);
            if self.level == 0 {
                self.level = 1;
            }
            self.phase = Phase::Search;
            return;
        }
        let changed = self.p1.is_none_or(|q| q.s1 != p.s1) || code != self.fft_code || self.n == 0;
        if changed {
            let Some(m) = fft_mode(code) else { return };
            self.fft_code = code;
            self.n = m.n;
            self.n_p2 = m.n_p2;
            self.gi = None;
            self.g = 0;
            self.frame_syms = 0;
            self.sro = 0.0;
            self.last_p1 = None;
            self.pre = None;
            self.post = None;
            self.pm = None;
            self.fft = Some(Fft::new(m.n));
            self.cfo = p.cfo;
        }
        if !tracked {
            self.cfo = p.cfo;
        }
        let pos = p.pos as f64;
        if let Some(lp) = self.last_p1
            && self.frame_syms > 0
        {
            let nominal = self.frame_len() as f64;
            let l = pos - lp;
            let k = (l / nominal).round();
            if k >= 1.0 {
                let meas = (l - k * nominal) / (k * nominal);
                if meas.abs() < 300e-6 {
                    self.sro = if self.sro == 0.0 {
                        meas
                    } else {
                        self.sro + 0.3 * (meas - self.sro)
                    };
                }
            }
        }
        self.last_p1 = Some(pos);
        self.p1 = Some(p);
        if self.level == 0 {
            self.level = 1;
        }
        self.phase = Phase::Frame(pos);
    }
}
