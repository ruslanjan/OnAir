// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TrafficRx {
    pub fn new() -> Self {
        TrafficRx {
            y: Vec::new(),
            y0: 0,
            ny: 0,
            scan: 0,
            det: [
                mk_det(0, &TLC, N_TLC2, N_TLC2),
                mk_det(1, &PRE1, DET_LEN, N_PRE1),
                mk_det(3, &PRE3, DET_LEN, N_PRE3),
            ],
            pend: Pending::default(),
            cfo: 0.0,
            ph_ref: 0.0,
            ph_pos: 0.0,
            bursts: 0,
            good: 0,
            bw3_failed: Default::default(),
            reasm: Default::default(),
            out: Vec::new(),
        }
    }

    pub(super) fn at(&self, pos: f64) -> Cf {
        let i = pos.floor() as i64;
        let fr = (pos - i as f64) as f32;
        let a = i - self.y0;
        if a < 0 || a + 1 >= self.y.len() as i64 {
            return Cf::default();
        }
        let v = self.y[a as usize] * (1.0 - fr) + self.y[a as usize + 1] * fr;
        let ph = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        v * Cf::new(ph.cos() as f32, ph.sin() as f32)
    }

    pub(super) fn set_cfo(&mut self, f: f64, pos: f64) {
        let p = self.ph_ref - 2.0 * PI * self.cfo * (pos - self.ph_pos) / FS;
        self.ph_ref = p - 2.0 * PI * (p / (2.0 * PI)).round();
        self.ph_pos = pos;
        self.cfo = f;
    }

    pub(super) fn fit(&self, t: f64, seq: &[u8], lo: usize, hi: usize) -> Cf {
        (lo..hi)
            .map(|k| self.at(t + (k * SPS) as f64) * psk8(seq[k]).conj())
            .sum()
    }

    pub(super) fn emit(&mut self, wf: u8, typ: &str, text: String, ok: bool, data: Vec<u8>) {
        if ok {
            self.good += 1;
        }
        self.out.push(Pdu {
            waveform: wf,
            typ: typ.into(),
            text,
            crc_ok: ok,
            data,
            snr_db: self.pend.snr,
            cfo_hz: self.cfo,
            bits: 0,
        });
    }

    /// Filtered samples from `Front`.
    pub fn push(&mut self, y: &[Cf]) {
        self.y.extend_from_slice(y);
        self.ny += y.len() as i64;
        self.work();
        let mut keep_from = (self.ny - 40_000).min(self.scan - 2000);
        if self.pend.id >= 0 {
            keep_from = keep_from.min(self.pend.t as i64 - 4000);
        }
        if keep_from > self.y0 + 40_000 {
            self.y.drain(..(keep_from - self.y0) as usize);
            self.y0 = keep_from;
        }
    }

    pub(super) fn have(&self, pos: f64) -> bool {
        pos + 8.0 < self.ny as f64
    }

    pub(super) fn work(&mut self) {
        let span = (DET_LEN * SPS) as i64 + 2;
        if self.scan < self.y0 + SPS as i64 {
            self.scan = self.y0 + SPS as i64;
        }
        loop {
            if self.pend.id >= 0 {
                if !self.progress() {
                    return;
                }
                continue;
            }
            if self.scan + span >= self.ny {
                return;
            }
            let base = (self.scan - self.y0) as usize;
            let mut en = 0.0f32;
            let mut q = [0.0f32; 4];
            for k in 0..DET_LEN {
                let e = self.y[base + k * SPS].norm_sqr();
                if k < N_TLC2 {
                    en += e;
                }
                q[(k / 72).min(3)] += e;
            }
            let qmax = q.iter().cloned().fold(0.0, f32::max);
            let qmin = q.iter().cloned().fold(f32::MAX, f32::min);
            let even = en > 0.0 && qmax < 2.0 * qmin;
            let scan = self.scan;
            for d in self.det.iter_mut() {
                let (mut m, mut slope, mut h_best) = (0.0f64, Cf::default(), 2);
                if even {
                    let ed: f32 = (0..d.len).map(|k| self.y[base + k * SPS].norm_sqr()).sum();
                    for (h, rh) in d.rh.iter().enumerate() {
                        let mut e = 0.0f64;
                        let (mut prev, mut sl) = (Cf::default(), Cf::default());
                        for j in 0..d.len / SEG {
                            let mut sj = Cf::default();
                            for k in j * SEG..(j + 1) * SEG {
                                sj += self.y[base + k * SPS] * rh[k];
                            }
                            e += sj.norm_sqr() as f64;
                            if j > 0 {
                                sl += sj * prev.conj();
                            }
                            prev = sj;
                        }
                        let mh = e / (SEG as f64 * ed as f64);
                        if mh > m {
                            m = mh;
                            slope = sl;
                            h_best = h;
                        }
                    }
                }
                if m > 0.12 && m > d.cand_m {
                    d.cand_m = m;
                    d.cand_t = scan;
                    d.cand_c = slope;
                    d.cand_h = h_best;
                }
            }
            let mut started = false;
            for i in 0..3 {
                let d = &self.det[i];
                if d.cand_t >= 0 && self.scan > d.cand_t + (d.len * SPS) as i64 {
                    if !self.have(d.cand_t as f64 + (d.full * SPS) as f64 + 40.0) {
                        return;
                    }
                    let t = d.cand_t;
                    let f0 = -80.0
                        + 40.0 * d.cand_h as f64
                        + d.cand_c.arg() as f64 * BAUD / (2.0 * PI * SEG as f64);
                    self.det[i].cand_m = 0.0;
                    self.det[i].cand_t = -1;
                    if self.start_burst(i, t, f0) {
                        started = true;
                        break;
                    }
                }
            }
            if !started {
                self.scan += STRIDE;
            }
        }
    }

    pub(super) fn start_burst(&mut self, di: usize, t: i64, f0: f64) -> bool {
        let seq = self.det[di].seq;
        let full = self.det[di].full;
        let id = self.det[di].id;
        self.ph_ref = 0.0;
        self.ph_pos = t as f64;
        self.cfo = f0;
        let (mut best_t, mut best_e) = (t as f64, -1.0f32);
        for i in 0..=24 {
            let tt = t as f64 - 3.0 + 0.25 * i as f64;
            let e = self.fit(tt, seq, 0, full).norm();
            if e > best_e {
                best_e = e;
                best_t = tt;
            }
        }
        let mut f = f0;
        let q = full / 4;
        for span in [q, 2 * q] {
            self.ph_ref = 0.0;
            self.ph_pos = best_t;
            self.cfo = f;
            let a = self.fit(best_t, seq, 0, span);
            let b = self.fit(best_t, seq, span, 2 * span);
            f += (b * a.conj()).arg() as f64 * BAUD / (2.0 * PI * span as f64);
        }
        self.ph_ref = 0.0;
        self.ph_pos = best_t;
        self.cfo = f;
        let hh = self.fit(best_t, seq, 0, full) / full as f32;
        let er: f64 = (0..full)
            .map(|k| (self.at(best_t + (k * SPS) as f64) - hh * psk8(seq[k])).norm_sqr() as f64)
            .sum();
        let mut p = Pending {
            id,
            t: best_t,
            hh,
            noise: (er / full as f64).max(1e-12),
            ..Pending::default()
        };
        p.snr = 10.0 * (hh.norm_sqr() as f64 / p.noise).log10();
        // the channel at half-symbol lags over +-6 symbols: up to three paths, at least 7 dB below the strongest
        let cv: Vec<Cf> = (0..25)
            .map(|j| self.fit(best_t + (j as f64 - 12.0) * 5.0, seq, 0, full) / full as f32)
            .collect();
        let pw: Vec<f32> = cv.iter().map(|c| c.norm_sqr()).collect();
        p.nf = 1;
        p.f_h[0] = cv[12];
        let mut used = [false; 25];
        for u in used.iter_mut().take(15).skip(10) {
            *u = true;
        }
        for fi in 1..3 {
            let mut bj: Option<usize> = None;
            for j in 0..25 {
                if !used[j]
                    && (j == 0 || pw[j] >= pw[j - 1])
                    && (j == 24 || pw[j] >= pw[j + 1])
                    && bj.is_none_or(|b| pw[j] > pw[b])
                {
                    bj = Some(j);
                }
            }
            let Some(bj) = bj else { break };
            if pw[bj] < 0.2 * pw[12] {
                break;
            }
            p.f_off[fi] = (bj as f64 - 12.0) * 5.0;
            p.f_h[fi] = cv[bj];
            p.nf += 1;
            for u in used
                .iter_mut()
                .take(bj.min(22) + 3)
                .skip(bj.saturating_sub(2))
            {
                *u = true;
            }
        }
        if p.snr < -10.0 || !p.snr.is_finite() {
            return false;
        }
        self.pend = p;
        true
    }

    pub(super) fn finish(&mut self, end_pos: f64, burst: bool) {
        if burst {
            self.bursts += 1;
            self.scan = self.scan.max(end_pos as i64);
            for d in self.det.iter_mut() {
                d.cand_m = 0.0;
                d.cand_t = -1;
            }
        } else {
            self.scan += STRIDE;
        }
        self.pend.id = -1;
    }

    /// Coherent 16-ary Walsh symbols (16 chips repeated `rep` times), the channel followed from symbol to symbol;
    /// several paths are added with their gains (RAKE). Soft bits b3 first.
    pub(super) fn walsh16(
        &mut self,
        t0: f64,
        n_sym: usize,
        rep: usize,
        pn: &[u8],
        hh: &mut Cf,
        soft: &mut Vec<f32>,
        g0: usize,
    ) {
        let nc = 16 * rep;
        let nf = self.pend.nf;
        let noise = self.pend.noise;
        if nf == 1 {
            self.pend.f_h[0] = *hh;
        }
        let mut z = vec![Cf::default(); nc * nf];
        for g in g0..g0 + n_sym {
            for f in 0..nf {
                for i in 0..nc {
                    z[f * nc + i] = self.at(t0 + ((nc * g + i) * SPS) as f64 + self.pend.f_off[f])
                        * psk8(pn[(nc * g + i) % pn.len()]).conj();
                }
            }
            let mut met = [0.0f32; 16];
            let mut cc = [[Cf::default(); 16]; 3];
            let mut best = 0;
            for n in 0..16u32 {
                for f in 0..nf {
                    let a: Cf = (0..nc)
                        .map(|i| {
                            let v = z[f * nc + i];
                            if walsh_chip(n, (i & 15) as u32) != 0 {
                                -v
                            } else {
                                v
                            }
                        })
                        .sum();
                    cc[f][n as usize] = a;
                    met[n as usize] += (a * self.pend.f_h[f].conj()).re;
                }
                if met[n as usize] > met[best] {
                    best = n as usize;
                }
            }
            let scale = (1.0 / (0.5 * nc as f64 * noise)) as f32;
            for k in 0..4 {
                let (mut m0, mut m1) = (-1e30f32, -1e30f32);
                for n in 0..16 {
                    if (n >> (3 - k)) & 1 == 1 {
                        m1 = m1.max(met[n]);
                    } else {
                        m0 = m0.max(met[n]);
                    }
                }
                soft.push(((m0 - m1) * scale).clamp(-50.0, 50.0));
            }
            for f in 0..nf {
                self.pend.f_h[f] = self.pend.f_h[f] * 0.5 + cc[f][best] / nc as f32 * 0.5;
            }
            *hh = self.pend.f_h[0];
        }
    }

    /// False while waiting for samples.
    pub(super) fn progress(&mut self) -> bool {
        match self.pend.id {
            1 => {
                let d0 = self.pend.t + (N_PRE1 * SPS) as f64;
                if !self.have(d0 + (N_DATA1 * SPS) as f64) {
                    return false;
                }
                let mut soft = Vec::with_capacity(144);
                let mut hh = self.pend.hh;
                self.walsh16(d0, 36, 4, &PN, &mut hh, &mut soft, 0);
                let r = bw1_parse(bw1_decode(&soft));
                let show = r.crc_ok || self.pend.snr >= 3.0;
                if show {
                    self.emit(1, &r.typ.clone(), r.text.clone(), r.crc_ok, Vec::new());
                    if let Some(l) = self.out.last_mut() {
                        l.bits = r.bits;
                    }
                }
                self.finish(d0 + (N_DATA1 * SPS) as f64, show);
                true
            }
            3 => self.progress_bw3(),
            0 => self.progress_tlc(),
            2 => self.progress_bw2(),
            4 => self.progress_bw4(),
            _ => {
                self.pend.id = -1;
                true
            }
        }
    }

    pub(super) fn progress_bw3(&mut self) -> bool {
        let d0 = self.pend.t + (N_PRE3 * SPS) as f64;
        while self.pend.stage < 4 {
            let n = BW3_N[self.pend.stage];
            if !bw3_decodable(n) {
                self.pend.stage = 4;
                break;
            }
            let n_sym = 2 * n + 16;
            if !self.have(d0 + (16 * n_sym * SPS) as f64) {
                return false;
            }
            let done = self.pend.soft.len() / 4;
            if done < n_sym {
                let mut hh = if self.pend.h_track == Cf::default() {
                    self.pend.hh
                } else {
                    self.pend.h_track
                };
                let mut soft = std::mem::take(&mut self.pend.soft);
                self.walsh16(d0, n_sym - done, 1, &PN3, &mut hh, &mut soft, done);
                self.pend.soft = soft;
                self.pend.h_track = hh;
            }
            let nb = 8 * n + 64;
            let o = bw3_order(n);
            let mut eb = vec![0.0f32; nb];
            for f in 0..nb {
                eb[o[f] as usize] = self.pend.soft[f];
            }
            let try_decode = |b0: &[f32], b1: &[f32]| -> Option<Vec<u8>> {
                let mut s = vec![0.0f32; 2 * nb];
                for i in 0..nb {
                    s[2 * i] = b0.get(i).copied().unwrap_or(0.0);
                    s[2 * i + 1] = b1.get(i).copied().unwrap_or(0.0);
                }
                let d = viterbi(&CODE7, &s, false);
                if d.len() != nb {
                    return None;
                }
                let pk = d[..8 * n + 25].to_vec();
                (crc_bits(&pk, CRC32, 32) as u64 == get_bits(&d, 8 * n + 25, 32)).then_some(pk)
            };
            let st = self.pend.stage;
            let prev = &self.bw3_failed[st];
            let found = try_decode(&eb, &[])
                .map(|p| (p, 0))
                .or_else(|| try_decode(&[], &eb).map(|p| (p, 1)))
                .or_else(|| {
                    if prev.len() == eb.len() {
                        try_decode(prev, &eb)
                            .or_else(|| try_decode(&eb, prev))
                            .map(|p| (p, 2))
                    } else {
                        None
                    }
                });
            if let Some((pk, how)) = found {
                self.bw3_failed[st].clear();
                self.ldl_data(&pk, n, how);
                self.finish(d0 + (16 * n_sym * SPS) as f64, true);
                return true;
            }
            self.pend.fail_soft[st] = eb;
            self.pend.stage += 1;
        }
        // no size gave a good CRC: keep the encoded blocks for the retransmission (the other half of the code)
        for i in 0..4 {
            if !self.pend.fail_soft[i].is_empty() {
                self.bw3_failed[i] = std::mem::take(&mut self.pend.fail_soft[i]);
            }
        }
        let show = self.pend.snr >= 3.0;
        if show {
            self.emit(
                3,
                "LDL_DATA",
                "BW3 burst, CRC bad for 64 and 128 bytes (256 and 512 are not decodable as printed)".into(),
                false,
                Vec::new(),
            );
        }
        self.finish(d0, show);
        true
    }

    pub(super) fn ldl_data(&mut self, pk: &[u8], n: usize, how: u8) {
        let data: Vec<u8> = (0..n).map(|i| get_bits(pk, 8 * i, 8) as u8).collect();
        let seq = get_bits(pk, 8 * n, 17) as u32;
        let mut shown = data.clone();
        if (seq >> 16) & 1 == 1 {
            shown.truncate((seq & 0x3FF) as usize);
        }
        let t = format!(
            "{n}-byte packet, {}{}: {}",
            seq_text(seq),
            match how {
                2 => " (two transmissions combined)",
                1 => " (second half of the code)",
                _ => "",
            },
            bytes_text(&shown)
        );
        self.emit(3, "LDL_DATA", t, true, shown);
        self.reassemble(1, seq, data);
    }
}
