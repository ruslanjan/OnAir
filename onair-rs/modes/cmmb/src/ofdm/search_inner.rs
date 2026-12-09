// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FrontEnd {
    pub fn new() -> FrontEnd {
        // the sync waveform: the 2048 point inverse transform of X_b (scaled 1/2048)
        let mut wave: Vec<Complex32> = sync_sequence()
            .iter()
            .map(|&c| Complex32::new(c as f32, 0.0))
            .collect();
        let mut p = FftPlanner::<f32>::new();
        p.plan_fft_inverse(SYNC_LEN).process(&mut wave);
        for v in wave.iter_mut() {
            *v /= SYNC_LEN as f32;
        }
        let fft = p.plan_fft_forward(FFT);
        FrontEnd {
            buf: Vec::new(),
            base: 0,
            wave,
            rho: Vec::new(),
            scratch: vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()],
            fft,
            rot: Vec::new(),
            scrambler: 0,
            search_scrambler: false,
            last_sync: None,
            pending: None,
            clock_ppm: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.base = 0;
        self.last_sync = None;
        self.pending = None;
        self.clock_ppm = 0.0;
    }

    /// Feeds samples (finite values at 10 MHz); calls `slot` for every slot demodulated.
    pub fn process(&mut self, x: &[Complex32], mut slot: impl FnMut(SlotOut)) {
        self.buf.extend_from_slice(x);
        loop {
            let (start, cfo) = match self.pending {
                Some(p) => p,
                None => {
                    if self.buf.len() < SEARCH_MIN {
                        return;
                    }
                    match self.search_beacon() {
                        Search::Found(start, cfo) => {
                            self.pending = Some((start, cfo));
                            (start, cfo)
                        }
                        Search::Wait(from) => {
                            self.drop_front(from);
                            return;
                        }
                        Search::None => {
                            // the beacon cannot start before the samples kept
                            self.drop_front(self.buf.len() - KEEP);
                            return;
                        }
                    }
                }
            };
            if start + SLOT_SAMPLES + GI > self.buf.len() {
                return;
            }
            self.pending = None;
            let abs = self.base + start as u64;
            if let Some(last) = self.last_sync {
                let d = abs as f64 - last as f64 - SLOT_SAMPLES as f64;
                if d.abs() < 2000.0 {
                    self.clock_ppm = d * 1e6 / SLOT_SAMPLES as f64;
                }
            }
            self.last_sync = Some(abs);
            if let Some(s) = self.demod_slot(start, cfo) {
                slot(s);
            }
            self.drop_front((start + SLOT_SAMPLES).saturating_sub(SLOT_MARGIN));
        }
    }

    pub(super) fn drop_front(&mut self, n: usize) {
        let n = n.min(self.buf.len());
        self.buf.drain(..n);
        self.base += n as u64;
        if let Some(p) = &mut self.pending {
            p.0 = p.0.saturating_sub(n);
        }
    }

    /// The normalised delay-and-multiply of the two copies of the sync.
    pub(super) fn delay_multiply(&mut self) {
        let x = &self.buf;
        let n = x.len();
        self.rho.clear();
        self.rho.resize(n, 0.0);
        if n < 2 * SYNC_LEN {
            return;
        }
        let mut acc = Complex32::new(0.0, 0.0);
        let (mut e1, mut e2) = (0f64, 0f64);
        for i in 0..SYNC_LEN {
            acc += x[SYNC_LEN + i] * x[i].conj();
            e1 += x[SYNC_LEN + i].norm_sqr() as f64;
            e2 += x[i].norm_sqr() as f64;
        }
        // accumulate in f64 to keep the sliding sums from drifting
        let mut acc = (acc.re as f64, acc.im as f64);
        let mut u = SYNC_LEN;
        while u + SYNC_LEN <= n {
            let den = (e1.max(0.0) * e2.max(0.0)).sqrt();
            self.rho[u] = if den > 0.0 {
                (acc.0 * acc.0 + acc.1 * acc.1).sqrt() / den
            } else {
                0.0
            };
            if u + SYNC_LEN >= n {
                break;
            }
            let a = x[u + SYNC_LEN] * x[u].conj() - x[u] * x[u - SYNC_LEN].conj();
            acc.0 += a.re as f64;
            acc.1 += a.im as f64;
            e1 += x[u + SYNC_LEN].norm_sqr() as f64 - x[u].norm_sqr() as f64;
            e2 += x[u].norm_sqr() as f64 - x[u - SYNC_LEN].norm_sqr() as f64;
            u += 1;
        }
    }

    pub(super) fn corr(&self, t: usize, f: f64, len: usize, refw: &[Complex32]) -> f64 {
        let dw = -2.0 * PI * f / SAMPLE_RATE;
        let step = cis(dw);
        let mut rot = Complex32::new(1.0, 0.0);
        let mut acc = Complex32::new(0.0, 0.0);
        for i in 0..len {
            acc += self.buf[t + i] * refw[i].conj() * rot;
            rot *= step;
            if i & 255 == 255 {
                rot /= rot.norm().max(1e-6);
            }
        }
        acc.norm() as f64
    }

    /// The beacon: the start of the first slot in the buffer and the carrier offset.
    pub(super) fn search_beacon(&mut self) -> Search {
        match self.search_inner() {
            Ok(Some(f)) => Search::Found(f.0, f.1),
            Ok(None) => Search::None,
            Err(from) => Search::Wait(from),
        }
    }

    /// Ok(None): no beacon; Err(n): a beacon that needs more samples, the first n samples can go.
    pub(super) fn search_inner(&mut self) -> std::result::Result<Option<(usize, f64)>, usize> {
        let count = self.buf.len();
        if count < SYNC_LEN + FFT {
            return Ok(None);
        }
        self.delay_multiply();
        // 1. the top of the first triangle of the delay-and-multiply that stands out of the noise
        let Some(first) = (SYNC_LEN..count).find(|&t| self.rho[t] >= RHO_FLOOR) else {
            return Ok(None);
        };
        if first + 3 * SYNC_LEN + 2 * POS_SPAN as usize > count {
            // the whole triangle is not in the buffer yet
            return Err(first.saturating_sub(SYNC_BODY_AT + 2 * SYNC_LEN + 64));
        }
        let hi = (first + 2 * SYNC_LEN).min(count);
        let mut u = first;
        for t in first..hi {
            if self.rho[t] > self.rho[u] {
                u = t;
            }
        }
        let Some(tau0) = u.checked_sub(SYNC_LEN) else {
            return Ok(None);
        };
        let mut tau = tau0 as isize;
        if tau as usize + SYNC_LEN > count {
            return Ok(None);
        }
        // 2. the position and the coarse offset together, on the grid of the short reference
        let grid = SAMPLE_RATE / SYNC_SHORT as f64;
        let mut coarse_f = 0.0;
        let mut best = -1.0;
        let refw: Vec<Complex32> = self.wave[..SYNC_SHORT].to_vec();
        let lo = (tau - POS_SPAN).max(0);
        let hi = (tau + POS_SPAN).min(count as isize - SYNC_SHORT as isize);
        let center = tau;
        for k in -CFO_GRID..=CFO_GRID {
            let f = k as f64 * grid;
            for t in lo..=hi {
                let v = self.corr(t as usize, f, SYNC_SHORT, &refw);
                if v > best {
                    best = v;
                    coarse_f = f;
                    tau = t;
                }
            }
        }
        let _ = center;
        if tau < 0 || tau as usize + SYNC_LEN > count {
            return Ok(None);
        }
        // 3. the fine offset on a finer grid, interpolated
        let fine_step = SAMPLE_RATE / (4.0 * SYNC_LEN as f64);
        let wave = self.wave.clone();
        let mut mag = [0f64; (2 * FINE_GRID + 1) as usize];
        for j in -FINE_GRID..=FINE_GRID {
            mag[(j + FINE_GRID) as usize] = self.corr(
                tau as usize,
                coarse_f + j as f64 * fine_step,
                SYNC_LEN,
                &wave,
            );
        }
        let mut bi = 0usize;
        for i in 1..mag.len() {
            if mag[i] > mag[bi] {
                bi = i;
            }
        }
        let mut fine_f = coarse_f + (bi as i32 - FINE_GRID) as f64 * fine_step;
        if bi > 0 && bi + 1 < mag.len() && mag[bi - 1] > 0.0 && mag[bi + 1] > 0.0 {
            let (a, b, c) = (mag[bi - 1].ln(), mag[bi].ln(), mag[bi + 1].ln());
            let den = a - 2.0 * b + c;
            if den < -1e-12 {
                fine_f += (0.5 * (a - c) / den).clamp(-0.5, 0.5) * fine_step;
            }
        }
        // 4. the position: the whole waveform with the offset taken out
        let mut bt = tau;
        let mut bv = 0.0;
        for t in tau - TAU_SPAN..=tau + TAU_SPAN {
            if t < 0 || t as usize + SYNC_LEN > count {
                continue;
            }
            let v = self.corr(t as usize, fine_f, SYNC_LEN, &wave);
            if v > bv {
                bv = v;
                bt = t;
            }
        }
        // 5. the slot: the sync body starts 408 samples into it
        let start = bt - SYNC_BODY_AT as isize;
        if start < 0 || !fine_f.is_finite() {
            return Ok(None);
        }
        Ok(Some((start as usize, fine_f)))
    }

    /// The carriers of one symbol from a window of 4096 samples, descrambled.
    pub(super) fn transform(&mut self, win: &[Complex32], symbol: usize, out: &mut [Complex32]) {
        let mut spec = win.to_vec();
        self.fft.process_with_scratch(&mut spec, &mut self.scratch);
        let pn = &scrambler(self.scrambler)[symbol * VALID..(symbol + 1) * VALID];
        for i in 0..VALID {
            out[i] = spec[carrier_bin(i)] * pn[i].conj();
        }
    }

    pub(super) fn body_at(start: usize, s: usize) -> usize {
        start + FIRST_SYMBOL + GI + OFDM_CP - WINDOW_ADVANCE + OFDM_STEP * s
    }

    pub(super) fn demod_symbol_cfo(
        &mut self,
        at: usize,
        symbol: usize,
        cfo: f64,
        out: &mut [Complex32],
    ) {
        let ph0 = -2.0 * PI * cfo * (self.base + at as u64) as f64 / SAMPLE_RATE;
        let step = cis(-2.0 * PI * cfo / SAMPLE_RATE);
        let mut rot = cis(ph0);
        let mut w = vec![Complex32::new(0.0, 0.0); FFT];
        for i in 0..FFT {
            w[i] = self.buf[at + i] * rot;
            rot *= step;
            if i & 1023 == 1023 {
                rot /= rot.norm().max(1e-6);
            }
        }
        self.transform(&w, symbol, out);
    }

    pub(super) fn derotate(&mut self, start: usize, cfo: f64) {
        let len = (SLOT_SAMPLES + FFT).min(self.buf.len() - start);
        self.rot.clear();
        self.rot
            .resize(SLOT_SAMPLES + FFT, Complex32::new(0.0, 0.0));
        let ph0 = -2.0 * PI * cfo * (self.base + start as u64) as f64 / SAMPLE_RATE;
        let step = cis(-2.0 * PI * cfo / SAMPLE_RATE);
        let mut rot = cis(ph0);
        for j in 0..len {
            self.rot[j] = self.buf[start + j] * rot;
            rot *= step;
            if j & 1023 == 1023 {
                rot /= rot.norm().max(1e-6);
            }
        }
    }
}
