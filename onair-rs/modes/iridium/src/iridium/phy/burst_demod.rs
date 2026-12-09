// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium radio layer: the constants of the burst format, the DQPSK mapping, the FFT burst detector over the whole capture and
// the per-burst demodulator. Port of `core/src/iridium/iridium_phy.cpp`. Facts from gr-iridium (iridium.h, burst_downmix_impl.cc,
// iridium_qpsk_demod_impl.cc, fft_burst_tagger_impl.cc) and iridium-toolkit (bitsparser.py, util.py).

use super::*;

impl BurstDemod {
    pub fn new(rate: f64) -> BurstDemod {
        let m1 = ((rate / 500e3).floor() as usize).max(1);
        let fs1 = rate / m1 as f64;
        let fs2 = fs1 / 2.0;
        let sps = fs2 / SYMBOL_RATE;
        let l = 31;
        let fc = 60e3 / fs1;
        let mut hb = vec![0f32; l];
        let mut s = 0.0;
        for (i, h) in hb.iter_mut().enumerate() {
            let t = i as f64 - (l as f64 - 1.0) / 2.0;
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (l as f64 - 1.0)).cos()
                + 0.08 * (4.0 * PI * i as f64 / (l as f64 - 1.0)).cos();
            let v = if t.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            } * w;
            *h = v as f32;
            s += v;
        }
        for h in hb.iter_mut() {
            *h = (*h as f64 / s) as f32;
        }
        let mut a = vec![1.0f64; m1];
        for _ in 1..3 {
            let mut b = vec![0.0; a.len() + m1 - 1];
            for i in 0..a.len() {
                for k in 0..m1 {
                    b[i + k] += a[i];
                }
            }
            a = b;
        }
        let sum: f64 = a.iter().sum();
        BurstDemod {
            rate,
            fs2,
            sps,
            m1,
            hb,
            rrc: rrc_taps(sps, RRC_ALPHA, 5),
            cic: a.iter().map(|v| (v / sum) as f32).collect(),
            s1_base: Vec::new(),
            freq_base: 0.0,
        }
    }

    pub(super) fn prepare(&mut self, x: &[C], freq_hz: f64) {
        self.freq_base = freq_hz;
        let m = self.m1;
        let l = self.cic.len();
        let n1 = x.len() / m;
        let w = -2.0 * PI * freq_hz / self.rate;
        let mut mixed = vec![C::default(); x.len() + l];
        let mut ph = num_complex_polar(0.0);
        let step = num_complex_polar(w);
        for (i, &v) in x.iter().enumerate() {
            mixed[l - 1 + i] = v * C::new(ph.0 as f32, ph.1 as f32);
            ph = cmul(ph, step);
            if i & 1023 == 1023 {
                let a = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
                ph = (ph.0 / a, ph.1 / a);
            }
        }
        self.s1_base.clear();
        for j in 0..n1 {
            // window ending at input j m + m - 1
            let end = j * m + m - 1 + (l - 1);
            let start = end + 1 - l;
            let mut acc = C::default();
            for (k, &h) in self.cic.iter().enumerate() {
                acc += mixed[start + k] * h;
            }
            self.s1_base.push(acc);
        }
    }

    /// x: input samples of one burst (margins included), freq_hz: its centre, max_symbols: data symbols after the unique word.
    pub fn demod(&mut self, x: &[C], freq_hz: f64, max_symbols: usize) -> DemodResult {
        let mut out = DemodResult {
            freq_hz,
            ..Default::default()
        };
        if self.rate <= 0.0 || x.len() < self.m1 * 64 {
            return out;
        }
        self.prepare(x, freq_hz);
        out = self.demod_at(freq_hz, max_symbols);
        if out.uw_ok && (out.freq_hz - freq_hz).abs() < 4e3 {
            return out;
        }
        // centre on the carrier found, and try 12.5 kHz either side (uplink preambles show two lines)
        let mut cands = Vec::with_capacity(3);
        if out.found {
            cands.push(out.freq_hz);
        }
        cands.push(freq_hz + SYMBOL_RATE / 2.0);
        cands.push(freq_hz - SYMBOL_RATE / 2.0);
        let mut best = out.clone();
        let mut have = out.uw_ok && (out.freq_hz - freq_hz).abs() < 4e3;
        for c in cands {
            let mut r = self.demod_at(c, max_symbols);
            if r.found && (r.freq_hz - c).abs() > 4e3 {
                let c2 = r.freq_hz;
                r = self.demod_at(c2, max_symbols);
            }
            if r.uw_ok && (!have || r.snr_db > best.snr_db) {
                best = r;
                have = true;
            }
        }
        if have { best } else { out }
    }

    pub(super) fn demod_at(&self, freq_hz: f64, max_symbols: usize) -> DemodResult {
        let mut out = DemodResult {
            freq_hz,
            ..Default::default()
        };
        let n1 = self.s1_base.len();
        if n1 < 64 {
            return out;
        }
        // 1. move by what is left at the low rate
        let w = -2.0 * PI * (freq_hz - self.freq_base) * self.m1 as f64 / self.rate;
        let mut s1 = Vec::with_capacity(n1);
        let mut ph = (1.0f64, 0.0f64);
        let step = num_complex_polar(w);
        for (k, &v) in self.s1_base.iter().enumerate() {
            s1.push(v * C::new(ph.0 as f32, ph.1 as f32));
            ph = cmul(ph, step);
            if k & 255 == 255 {
                let a = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
                ph = (ph.0 / a, ph.1 / a);
            }
        }
        // 2. low pass and decimate by 2, 3. matched filter
        let n2 = n1 / 2;
        let s2: Vec<C> = (0..n2)
            .map(|k| fir_at(&s1, 2 * k as i64, &self.hb))
            .collect();
        let mf: Vec<C> = (0..n2).map(|k| fir_at(&s2, k as i64, &self.rrc)).collect();
        let m1 = self.m1 as f64;
        let cic_delay = -1.5 * (m1 - 1.0);
        let input_time = |k2: f64| (2.0 * k2 * m1 + (m1 - 1.0) + cic_delay) / self.rate;
        let sps = self.sps;

        // 4. unique word search: differential correlation over the last 16 preamble symbols and the unique word
        let dl = sps.round() as usize;
        let nk = PREAMBLE_SHORT + UW_LEN;
        let mut d = vec![C::default(); n2];
        for k in dl..n2 {
            d[k] = mf[k] * mf[k - dl].conj();
        }
        let off: Vec<usize> = (0..nk).map(|j| (j as f64 * sps).round() as usize).collect();
        let mut ref_dl = vec![0u8; nk];
        let mut ref_ul = vec![0u8; nk];
        for j in 0..PREAMBLE_SHORT {
            ref_ul[j] = if (PREAMBLE_SHORT - j) % 2 == 1 { 0 } else { 2 };
        }
        ref_dl[PREAMBLE_SHORT..PREAMBLE_SHORT + UW_LEN].copy_from_slice(&UW_DL[..UW_LEN]);
        ref_ul[PREAMBLE_SHORT..PREAMBLE_SHORT + UW_LEN].copy_from_slice(&UW_UL[..UW_LEN]);
        let mut sgn_dl = vec![0f32; nk];
        let mut sgn_ul = vec![0f32; nk];
        for j in 1..nk {
            sgn_dl[j] = if ref_dl[j].wrapping_sub(ref_dl[j - 1]) & 3 == 0 {
                1.0
            } else {
                -1.0
            };
            sgn_ul[j] = if ref_ul[j].wrapping_sub(ref_ul[j - 1]) & 3 == 0 {
                1.0
            } else {
                -1.0
            };
        }
        let last_p = (n2 as i64 - off[nk - 1] as i64 - 2 * dl as i64 - 1)
            .min(((PREAMBLE_LONG + 24) as f64 * sps + 0.6e-3 * self.fs2) as i64);
        if last_p < 1 {
            return out;
        }
        let last_p = last_p as usize;
        let d_abs: Vec<f32> = d.iter().map(|v| v.norm()).collect();
        let mut m_dl = vec![0f32; last_p + 1];
        let mut m_ul = vec![0f32; last_p + 1];
        let mut c_dl = vec![C::default(); last_p + 1];
        let mut c_ul = vec![C::default(); last_p + 1];
        let mut best: i64 = -1;
        let mut best_dl = true;
        let mut best_m = 0f32;
        for p in 0..=last_p {
            let mut a = C::default();
            let mut b = C::default();
            let mut e = 0f32;
            for j in 1..nk {
                let v = d[p + off[j]];
                a += v * sgn_dl[j];
                b += v * sgn_ul[j];
                e += d_abs[p + off[j]];
            }
            let e = e.max(1e-30);
            c_dl[p] = a;
            c_ul[p] = b;
            m_dl[p] = a.norm() / e;
            m_ul[p] = b.norm() / e;
            if m_dl[p] > best_m {
                best_m = m_dl[p];
                best = p as i64;
                best_dl = true;
            }
            if m_ul[p] > best_m {
                best_m = m_ul[p];
                best = p as i64;
                best_dl = false;
            }
        }
        if best < 0 || best_m < 0.3 || !best_m.is_finite() {
            return out;
        }
        let best = best as usize;
        out.found = true;
        out.downlink = best_dl;
        let m = if best_dl { &m_dl } else { &m_ul };
        let mut pf = best as f64;
        if best > 0 && best < last_p {
            let (a, b, c) = (m[best - 1] as f64, m[best] as f64, m[best + 1] as f64);
            let den = a - 2.0 * b + c;
            if den.abs() > 1e-12 {
                pf += (0.5 * (a - c) / den).clamp(-0.5, 0.5);
            }
        }
        let cc = if best_dl { c_dl[best] } else { c_ul[best] };
        let mut w_sym = cc.arg() as f64 * sps / dl as f64;
        let rf = if best_dl { &ref_dl } else { &ref_ul };

        // 5. fine timing
        {
            let score = |t0: f64| {
                let mut acc = C::default();
                for k in 0..nk {
                    acc += cubic_at(&mf, t0 + k as f64 * sps)
                        * POINT[rf[k] as usize].conj()
                        * C::from_polar(1.0, (-w_sym * k as f64) as f32);
                }
                acc.norm() as f64
            };
            let st = sps / 16.0;
            let mut best_t = pf;
            let mut best_s = -1.0;
            for i in -8..=8 {
                let sc = score(pf + i as f64 * st);
                if sc > best_s {
                    best_s = sc;
                    best_t = pf + i as f64 * st;
                }
            }
            let h = st / 2.0;
            let (a, c) = (score(best_t - h), score(best_t + h));
            let den = a - 2.0 * best_s + c;
            if den.abs() > 1e-12 {
                best_t += h * (0.5 * (a - c) / den).clamp(-1.0, 1.0);
            }
            pf = best_t.max(0.0);
        }
        let max_k = (nk + max_symbols).min(((n2 as f64 - 3.0 - pf) / sps).max(0.0) as usize);
        if max_k < nk + 4 {
            return out;
        }
        let mut y: Vec<C> = (0..max_k)
            .map(|k| cubic_at(&mf, pf + k as f64 * sps))
            .collect();
        {
            let mut acc = C::default();
            for k in 1..nk {
                let z1 = y[k] * POINT[rf[k] as usize].conj();
                let z0 = y[k - 1] * POINT[rf[k - 1] as usize].conj();
                acc += z1 * z0.conj();
            }
            if acc.norm() > 0.0 {
                w_sym = acc.arg() as f64;
            }
        }
        let mut pacc = C::default();
        for k in 0..nk {
            let r = C::from_polar(1.0, (-w_sym * (k as f64 - (nk / 2) as f64)) as f32);
            pacc += y[k] * r * POINT[rf[k] as usize].conj();
        }
        let theta = pacc.arg() as f64 - w_sym * (nk / 2) as f64;
        let mut omega = w_sym;
        // 6. remove the carrier found
        let mut mag = vec![0f32; max_k];
        let mut amp = 0f32;
        for k in 0..max_k {
            y[k] *= C::from_polar(1.0, -(theta + omega * k as f64) as f32);
            mag[k] = y[k].norm();
            if k < nk {
                amp += mag[k];
            }
        }
        amp /= nk as f32;
        // 7. end of the burst: three weak symbols in a row (below a third of the preamble amplitude)
        let weak = amp / 3.0;
        let mut n_end = max_k;
        let mut low = 0;
        for k in PREAMBLE_SHORT..max_k {
            if mag[k] < weak {
                low += 1;
                if low == 3 {
                    n_end = k - 2;
                    break;
                }
            } else {
                low = 0;
            }
        }
        if n_end == max_k {
            while n_end > nk && mag[n_end - 1] < weak {
                n_end -= 1;
            }
        }
        // 8. phase through the burst: fourth power over +-W symbols, unwrapped in quarter turns
        let mut sym = vec![0u8; max_k];
        {
            let wn = 10usize;
            let n = n_end;
            let mut acc = vec![(0.0f64, 0.0f64); n + 1];
            for k in 0..n {
                let (re, im) = (y[k].re as f64, y[k].im as f64);
                let m2 = re * re + im * im;
                let v2 = (re * re - im * im, 2.0 * re * im);
                let v4 = (v2.0 * v2.0 - v2.1 * v2.1, 2.0 * v2.0 * v2.1);
                let add = if m2 > 0.0 {
                    (v4.0 / m2, v4.1 / m2)
                } else {
                    (0.0, 0.0)
                };
                acc[k + 1] = (acc[k].0 + add.0, acc[k].1 + add.1);
            }
            let mut prev = 0.0;
            let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
            for k in 0..n {
                let a = k.saturating_sub(wn);
                let b = (k + wn + 1).min(n);
                let s = (acc[b].0 - acc[a].0, acc[b].1 - acc[a].1);
                let mut ph = (s.1.atan2(s.0) - PI) / 4.0;
                while ph - prev > PI / 4.0 {
                    ph -= PI / 2.0;
                }
                while ph - prev < -PI / 4.0 {
                    ph += PI / 2.0;
                }
                prev = ph;
                y[k] *= C::from_polar(1.0, -ph as f32);
                sym[k] = quadrant(y[k]);
                let kf = k as f64;
                sx += kf;
                sy += ph;
                sxx += kf * kf;
                sxy += kf * ph;
            }
            let nf = n as f64;
            let den = nf * sxx - sx * sx;
            if n > 2 && den > 0.0 {
                omega += (nf * sxy - sx * sy) / den;
            }
        }
        let n_data = n_end.saturating_sub(nk);
        out.n_symbols = n_data;
        out.uw_ok = uw_distance(&sym[PREAMBLE_SHORT..], best_dl) <= 2;
        symbols_to_bits(&sym[nk..nk + n_data], sym[nk - 1], &mut out.bits);
        // bit reliabilities from the phase step turned by -45 degrees
        out.rel = vec![0f32; out.bits.len()];
        {
            let norm = 1.0 / (amp * amp).max(1e-12);
            let rot = C::new(S2, -S2);
            for i in 0..n_data {
                let k = nk + i;
                let z = y[k] * y[k - 1].conj() * rot;
                let (r0, r1) = (z.im * norm, -z.re * norm);
                out.rel[2 * i] = if (r0 > 0.0) == (out.bits[2 * i] != 0) {
                    r0.abs()
                } else {
                    0.0
                };
                out.rel[2 * i + 1] = if (r1 > 0.0) == (out.bits[2 * i + 1] != 0) {
                    r1.abs()
                } else {
                    0.0
                };
            }
        }
        let (mut ok, mut cnt) = (0, 0);
        let (mut ps, mut es) = (0.0f64, 0.0f64);
        for k in PREAMBLE_SHORT..n_end {
            let q = quadrant(y[k]);
            let e = (y[k] * POINT[q as usize].conj()).arg();
            if e.abs() <= 22f32.to_radians() {
                ok += 1;
            }
            cnt += 1;
            ps += y[k].norm_sqr() as f64;
            es += (y[k] - POINT[q as usize] * amp).norm_sqr() as f64;
        }
        if cnt > 0 {
            out.confidence = 100.0 * ok as f32 / cnt as f32;
            out.snr_db = (10.0
                * ((amp as f64 * amp as f64).max(1e-12) / (es / cnt as f64).max(1e-12)).log10())
                as f32;
            out.level_db = (10.0 * (ps / cnt as f64).max(1e-20).log10()) as f32;
        }
        out.freq_hz = freq_hz + omega * SYMBOL_RATE / (2.0 * PI);
        out.uw_time = input_time(pf + PREAMBLE_SHORT as f64 * sps);
        out
    }
}

pub(super) fn num_complex_polar(w: f64) -> (f64, f64) {
    (w.cos(), w.sin())
}

pub(super) fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}
