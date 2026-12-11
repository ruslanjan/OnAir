// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// mioty uplink (ETSI TS 103 357 V1.1.1, TS-UNB, UL-ULP mode, standard TSMA mode, 2 380.371 Hz carrier spacing): a radio frame
// is split into 24 core radio-bursts (plus one extension burst per payload byte beyond 20) of 36 MSK symbols at
// 2 380.371 sym/s, spread over time and 24 carriers by a TSMA pattern.
//
// Receive chain: pilot search over the whole 100 kHz channel (FFT of each 12-symbol window against the pilot), a pattern
// search that fits the 17 uplink TSMA patterns to the bursts found, coherent demodulation of every burst of the fitted pattern,
// de-interleaving (clause 6.4.4.6), rate 1/3 K = 7 Viterbi, PN9 de-whitening, header and payload CRC-8, then the extension
// frame. MAC fields of the fixed MAC mode are shown; the MAC payload is encrypted with the network key and stays encrypted.
// Not implemented: the downlink, the sync burst, UL-ER mode, the narrow and wide TSMA modes. Port of core/src/xlink/mioty.cpp
// (with its marked choices where the specification is open: MAC header bit 0 = LSB, the extension LFSR shifting right, the
// code's tap order as in 802.11).

use super::*;

impl MiotyRx {
    pub(super) fn detect(&mut self, w0: i64) {
        let mut x: Vec<Complex32> = (0..1024)
            .map(|i| {
                if i < TMPL_LEN {
                    self.at(w0 + i as i64) * self.tmpl[i].conj()
                } else {
                    Complex32::default()
                }
            })
            .collect();
        fft_plan(1024, false).process(&mut x);
        let pw: Vec<f32> = x.iter().map(|v| v.norm_sqr()).collect();
        let mean = pw.iter().map(|&v| f64::from(v)).sum::<f64>() / 1024.0;
        let mx = pw.iter().copied().fold(0f32, f32::max);
        let thr = ((18.0 * mean) as f32).max(0.1 * mx);
        let tc = w0 + TMPL_LEN as i64 / 2;
        for k in 0..1024usize {
            if pw[k].is_nan() || pw[k] < thr {
                continue;
            }
            if (-12i32..=12).any(|d| d != 0 && pw[(k as i32 + d + 1024) as usize & 1023] > pw[k]) {
                continue;
            }
            let f = (if k < 512 { k as f64 } else { k as f64 - 1024.0 }) * RATE / 1024.0;
            let mut merged = false;
            for c in self.cand.iter_mut() {
                if (c.t - tc).abs() <= 14 * SPSI && (c.f - f).abs() < 300.0 {
                    if pw[k] > c.p {
                        c.t = tc;
                        c.f = f;
                        c.p = pw[k];
                    }
                    merged = true;
                    break;
                }
            }
            if !merged && self.cand.len() < 4096 {
                self.cand.push(Ev {
                    t: tc,
                    f,
                    p: pw[k],
                    used: false,
                });
            }
        }
        let mut i = 0;
        while i < self.cand.len() {
            if self.cand[i].t < tc - 16 * SPSI {
                let e = self.cand.remove(i);
                if self.ev.len() < 20_000 {
                    self.ev.push(e);
                }
                self.pilots += 1;
            } else {
                i += 1;
            }
        }
    }

    /// Matched-filter output of symbol `n` of a burst centred at `tc`, carrier `f`.
    pub(super) fn sym(&self, tc: f64, f: f64, n: usize) -> Complex64 {
        let tn = tc + (n as f64 + 0.5 - 18.0) * SPS as f64;
        let fl = tn.floor();
        let q = (((tn - fl) * 32.0 + 0.5) as usize).min(31);
        let a = fl as i64 - SPSI;
        let w = 2 * SPS + 1;
        let wts = &self.wts[q * w..q * w + w];
        let om = -2.0 * PI * f / RATE;
        let mut ph = Complex64::from_polar(1.0, om * a as f64);
        let step = Complex64::from_polar(1.0, om);
        let mut acc = Complex64::default();
        for (k, &wt) in wts.iter().enumerate() {
            acc += c64(self.at(a + k as i64)) * ph * f64::from(wt);
            ph *= step;
        }
        acc
    }

    pub(super) fn pilot_fit(&self, tc: f64, f: f64, pilot: &[u8; 12]) -> (f64, Complex64) {
        let mut acc = Complex64::default();
        for k in 0..12 {
            acc += self.sym(tc, f, 12 + k) * c64(symbol_of(pilot[k], 12 + k)).conj();
        }
        (acc.norm_sqr(), acc / 12.0)
    }

    /// Refines a burst around (tc, f) and writes its 36 soft values (> 0 a one); (signal, noise).
    pub(super) fn burst(
        &self,
        tc: &mut f64,
        f: &mut f64,
        pilot: &[u8; 12],
        soft: &mut [f32],
    ) -> (f64, f64) {
        let (mut bt, mut bf, mut bm) = (*tc, *f, -1.0);
        for dt in (-24..=24).step_by(6) {
            for df in (-150..=150).step_by(30) {
                let m = self
                    .pilot_fit(*tc + f64::from(dt), *f + f64::from(df), pilot)
                    .0;
                if m > bm {
                    bm = m;
                    bt = *tc + f64::from(dt);
                    bf = *f + f64::from(df);
                }
            }
        }
        let (t1, f1) = (bt, bf);
        for dt in -5..=5 {
            for df in (-25..=25).step_by(5) {
                let m = self
                    .pilot_fit(t1 + f64::from(dt), f1 + f64::from(df), pilot)
                    .0;
                if m > bm {
                    bm = m;
                    bt = t1 + f64::from(dt);
                    bf = f1 + f64::from(df);
                }
            }
        }
        *tc = bt;
        *f = bf;
        let mut a1 = Complex64::default();
        let mut a2 = Complex64::default();
        for k in 0..12 {
            let v = self.sym(*tc, *f, 12 + k) * c64(symbol_of(pilot[k], 12 + k)).conj();
            if k < 6 {
                a1 += v;
            } else {
                a2 += v;
            }
        }
        let slope = (a2 * a1.conj()).arg() / 6.0;
        *f += slope * SYM_RATE / (2.0 * PI);
        let hh = self.pilot_fit(*tc, *f, pilot).1;
        let e: f64 = (0..12)
            .map(|k| (self.sym(*tc, *f, 12 + k) - hh * c64(symbol_of(pilot[k], 12 + k))).norm_sqr())
            .sum();
        let sig = hh.norm_sqr();
        let noise = e / 12.0 + 1e-12;
        for n2 in 0..BURST_SYMS {
            let r = self.sym(*tc, *f, n2) * hh.conj() * c64(symbol_of(0, n2)).conj();
            soft[n2] = (-r.re / noise) as f32;
        }
        (sig, noise)
    }

    /// One hypothesis: Ok(Some) decoded, Ok(None) failed, Err(()) not all samples in yet.
    pub(super) fn decode(
        &self,
        pattern: usize,
        t0: i64,
        f0: f64,
        found: i32,
    ) -> Result<Option<Frame>, ()> {
        let mut soft = vec![0f32; 24 * BURST_SYMS];
        let mut tcs = [0f64; 24];
        let mut fs = [0f64; 24];
        let (mut sig_sum, mut noise_sum, mut dt_acc, mut df_acc) = (0f64, 0f64, 0f64, 0f64);
        let mut t = 0i64;
        for s in 0..24 {
            if s > 0 {
                t += pattern_time(pattern, s);
            }
            let mut tc = t0 as f64 + (t * SPSI) as f64 + dt_acc;
            let mut f = f0 + f64::from(pattern_carrier(pattern, s)) * CARRIER_STEP + df_acc;
            if !self.have(
                (tc - 21.0 * SPS as f64) as i64,
                (tc + 21.0 * SPS as f64) as i64,
            ) {
                return Err(());
            }
            let (tp, fp) = (tc, f);
            let (sg, nz) = self.burst(
                &mut tc,
                &mut f,
                &PILOT_CORE,
                &mut soft[s * BURST_SYMS..(s + 1) * BURST_SYMS],
            );
            if sg > 4.0 * nz {
                dt_acc += 0.5 * (tc - tp);
                df_acc += 0.5 * (f - fp);
            }
            tcs[s] = tc;
            fs[s] = f;
            sig_sum += sg;
            noise_sum += nz;
        }
        // PHY header first: the first 240 coded bits sit in the same core places whatever the extension length
        let p0 = placement(576);
        let c0: Vec<f32> = (0..240)
            .map(|j| soft[p0[j].s * BURST_SYMS + p0[j].m])
            .collect();
        let hb = viterbi(&c0, 80, false);
        let mut hv = hb[..24].to_vec();
        whiten(&mut hv);
        let (hc, pc, psi) = (
            val(&hv, 0, 8) as u8,
            val(&hv, 8, 8) as u8,
            val(&hv, 16, 8) as usize,
        );
        if crc8(&hv[8..24]) != hc || !(1..=245).contains(&psi) {
            return Ok(None);
        }
        let se = psi.saturating_sub(20);
        let n = 576 + 24 * se;
        soft.resize((24 + se) * BURST_SYMS, 0.0);
        if se > 0 {
            let sc = schedule(pattern, se, hc, pc);
            let base23 = sc[23].t;
            for e in 0..se {
                let mut tc = tcs[23] + (sc[24 + e].t - base23) * SPS as f64;
                let mut f = fs[0] - f64::from(pattern_carrier(pattern, 0)) * CARRIER_STEP
                    + f64::from(sc[24 + e].carrier) * CARRIER_STEP;
                if !self.have(
                    (tc - 21.0 * SPS as f64) as i64,
                    (tc + 21.0 * SPS as f64) as i64,
                ) {
                    return Err(());
                }
                let (sg, nz) = self.burst(
                    &mut tc,
                    &mut f,
                    &PILOT_EXT,
                    &mut soft[(24 + e) * BURST_SYMS..(25 + e) * BURST_SYMS],
                );
                sig_sum += sg;
                noise_sum += nz;
            }
        }
        let pl = placement(n);
        let c: Vec<f32> = (0..n)
            .map(|j| soft[pl[j].s * BURST_SYMS + pl[j].m])
            .collect();
        let l = n / 3;
        let mut u = viterbi(&c, l, true);
        u.truncate(l - 6);
        whiten(&mut u);
        if val(&u, 0, 8) as u8 != hc || val(&u, 8, 8) as u8 != pc {
            return Ok(None);
        }
        let mpdu: Vec<u8> = (0..psi).map(|i| val(&u, 24 + 8 * i, 8) as u8).collect();
        let mmode = val(&u, u.len() - 2, 2);
        let mut chk = Vec::new();
        for &b in &mpdu {
            push_bits(&mut chk, u32::from(b), 8);
        }
        push_bits(&mut chk, mmode, 2);
        if crc8(&chk) != pc {
            return Ok(None);
        }
        Ok(Some(Frame {
            pattern,
            psi,
            mmode,
            mpdu,
            freq_hz: fs[0] - f64::from(pattern_carrier(pattern, 0)) * CARRIER_STEP,
            snr_db: 10.0 * (sig_sum / noise_sum + 1e-12).log10(),
            bursts_found: found,
            at: tcs[0] as i64,
        }))
    }

    pub(super) fn search(&mut self, fin: bool, out: &mut Vec<Frame>) {
        self.ev.sort_by_key(|e| e.t);
        let span = cum_max() * SPSI;
        let mut cums = [[0i64; 24]; 17];
        for p in 0..17 {
            for s in 1..24 {
                cums[p][s] = cums[p][s - 1] + pattern_time(p, s);
            }
        }
        for ai in 0..self.ev.len() {
            let a = self.ev[ai];
            if a.used {
                continue;
            }
            let (mut best_score, mut bp, mut bt0, mut bf0) = (0, 0usize, 0i64, 0f64);
            let mut incomplete = false;
            for p in 0..17 {
                let cum = &cums[p];
                for s in 0..24 {
                    let t0 = a.t - cum[s] * SPSI;
                    let f0 = a.f - f64::from(pattern_carrier(p, s)) * CARRIER_STEP;
                    if t0 < self.base + 22 * SPSI {
                        continue;
                    }
                    if t0 + cum[23] * SPSI + 24 * SPSI > self.n {
                        if !fin {
                            incomplete = true;
                        }
                        continue;
                    }
                    let mut score = 0;
                    for k in 0..24 {
                        let tk = t0 + cum[k] * SPSI;
                        let fk = f0 + f64::from(pattern_carrier(p, k)) * CARRIER_STEP;
                        let lo = self.ev.partition_point(|e| e.t < tk - 60);
                        if self.ev[lo..]
                            .iter()
                            .take_while(|e| e.t <= tk + 60)
                            .any(|e| !e.used && (e.f - fk).abs() < 200.0)
                        {
                            score += 1;
                        }
                    }
                    if score > best_score {
                        best_score = score;
                        bp = p;
                        bt0 = t0;
                        bf0 = f0;
                    }
                }
            }
            let key =
                ((bp as i64) << 40) ^ ((bt0 / 24) << 12) ^ (bf0 / 100.0 + 2048.0).round() as i64;
            if best_score >= 5 && !self.tried.contains(&key) {
                match self.decode(bp, bt0, bf0, best_score) {
                    Err(()) => continue,
                    Ok(None) => {
                        if self.tried.len() > 100_000 {
                            self.tried.clear();
                        }
                        self.tried.insert(key);
                    }
                    Ok(Some(fr)) => {
                        out.push(fr);
                        let mut cum = 0;
                        for k in 0..24 {
                            if k > 0 {
                                cum += pattern_time(bp, k);
                            }
                            let tk = bt0 + cum * SPSI;
                            let fk = bf0 + f64::from(pattern_carrier(bp, k)) * CARRIER_STEP;
                            for e in self.ev.iter_mut() {
                                if (e.t - tk).abs() <= 60 && (e.f - fk).abs() < 200.0 {
                                    e.used = true;
                                }
                            }
                        }
                        continue;
                    }
                }
            }
            if incomplete && !fin && a.t > self.n - 3 * span {
                continue;
            }
            self.ev[ai].used = true;
        }
        let (n, base) = (self.n, self.base);
        self.ev
            .retain(|e| !(e.used && e.t < n - 3 * span) && e.t >= base + 22 * SPSI);
    }

    pub(super) fn rows(frames: Vec<Frame>, rows: &mut Vec<Row>) {
        for f in frames {
            let full = f.mpdu.first().is_some_and(|b| b >> 5 & 1 != 0);
            let na = if full { 9 } else { 3 };
            let addr = hex_compact(&f.mpdu[1.min(f.mpdu.len())..f.mpdu.len().min(na)]);
            rows.push(Row {
                proto: "mioty",
                id: format!("{} {addr}", if full { "EUI-64" } else { "short" }),
                kind: format!("uplink {}", pattern_name(f.pattern)),
                detail: describe_mpdu(&f.mpdu),
                hex: hex_compact(&f.mpdu[..f.mpdu.len().min(32)]),
                cfo_hz: f.freq_hz + 12.0 * CARRIER_STEP,
                snr_db: Some(f.snr_db as f32),
            });
        }
    }
}
