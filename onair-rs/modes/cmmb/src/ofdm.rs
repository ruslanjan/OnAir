// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the receiver front end at 10 MHz. The beacon search of 4.3.2 (slot start and
//! carrier offset), the OFDM demodulation of 5.7, the descrambling of 5.6, the carrier offset and timing
//! drift from the scattered pilots, the channel estimate and equalisation, the noise of every carrier and
//! the transmission indication information of 5.5.1.

use crate::defs::*;
use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const SYNC_SHORT: usize = 256;
const CFO_GRID: i32 = 8;
const FINE_GRID: i32 = 20;
const RHO_FLOOR: f64 = 0.3;
const TAU_SPAN: isize = 8;
const POS_SPAN: isize = 32;
const TOOTH_SPAN: i32 = 10;
const SLOT_MARGIN: usize = 96;
/// The FFT window starts this many samples into the cyclic prefix before its nominal end, so that a clock
/// offset never moves the window over the start of the next symbol (the C++ app sampled at the very end).
const WINDOW_ADVANCE: usize = 32;
/// The samples a beacon search needs, and the ones kept when it finds nothing.
const SEARCH_MIN: usize = 4 * SYNC_LEN + FFT;
const KEEP: usize = 3 * SYNC_LEN + 64;

enum Search {
    Found(usize, f64),
    Wait(usize),
    None,
}

/// One demodulated slot.
pub struct SlotOut {
    /// 53 * 3076 carriers: the data carriers equalised (unit power constellation), the pilots as received.
    pub carriers: Vec<Complex32>,
    /// The reliability (1 / noise variance) of every payload carrier, in the order of 5.5.3.
    pub reliability: Vec<f32>,
    pub txinfo: TxInfo,
    pub cfo_hz: f64,
    /// Timing drift, samples per slot (the clock offset).
    pub drift: f64,
    /// Coherence of the scattered pilots, 0..1.
    pub pilot_score: f64,
}

/// The front end.
pub struct FrontEnd {
    buf: Vec<Complex32>,
    base: u64,
    wave: Vec<Complex32>,
    rho: Vec<f64>,
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    rot: Vec<Complex32>,
    pub scrambler: usize,
    /// Look for the scrambler option in every slot.
    pub search_scrambler: bool,
    last_sync: Option<u64>,
    pending: Option<(usize, f64)>,
    pub clock_ppm: f64,
}

impl Default for FrontEnd {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
fn cis(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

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

    fn drop_front(&mut self, n: usize) {
        let n = n.min(self.buf.len());
        self.buf.drain(..n);
        self.base += n as u64;
        if let Some(p) = &mut self.pending {
            p.0 = p.0.saturating_sub(n);
        }
    }

    /// The normalised delay-and-multiply of the two copies of the sync.
    fn delay_multiply(&mut self) {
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

    fn corr(&self, t: usize, f: f64, len: usize, refw: &[Complex32]) -> f64 {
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
    fn search_beacon(&mut self) -> Search {
        match self.search_inner() {
            Ok(Some(f)) => Search::Found(f.0, f.1),
            Ok(None) => Search::None,
            Err(from) => Search::Wait(from),
        }
    }

    /// Ok(None): no beacon; Err(n): a beacon that needs more samples, the first n samples can go.
    fn search_inner(&mut self) -> std::result::Result<Option<(usize, f64)>, usize> {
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
    fn transform(&mut self, win: &[Complex32], symbol: usize, out: &mut [Complex32]) {
        let mut spec = win.to_vec();
        self.fft.process_with_scratch(&mut spec, &mut self.scratch);
        let pn = &scrambler(self.scrambler)[symbol * VALID..(symbol + 1) * VALID];
        for i in 0..VALID {
            out[i] = spec[carrier_bin(i)] * pn[i].conj();
        }
    }

    fn body_at(start: usize, s: usize) -> usize {
        start + FIRST_SYMBOL + GI + OFDM_CP - WINDOW_ADVANCE + OFDM_STEP * s
    }

    fn demod_symbol_cfo(&mut self, at: usize, symbol: usize, cfo: f64, out: &mut [Complex32]) {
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

    fn derotate(&mut self, start: usize, cfo: f64) {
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

    fn demod_slot(&mut self, start: usize, cfo0: f64) -> Option<SlotOut> {
        let map = carrier_map();
        let mut sym = vec![Complex32::new(0.0, 0.0); SLOT_CARRIERS];
        // the tooth of the comb of the sync (and the scrambler option, when it is searched): two symbols of
        // the same parity, the coherence of the ratios of their pilots
        let tooth = SAMPLE_RATE / SYNC_LEN as f64;
        let mut cfo;
        {
            let (a0, a2) = (Self::body_at(start, 0), Self::body_at(start, 2));
            let options: Vec<usize> = if self.search_scrambler {
                (0..SCRAMBLER_OPTIONS).collect()
            } else {
                vec![self.scrambler]
            };
            let pilots: Vec<usize> = (0..VALID).filter(|&i| map.kind[0][i] == 1).collect();
            let mut best = vec![(-1.0f64, cfo0); options.len()];
            let mut s0 = vec![Complex32::new(0.0, 0.0); VALID];
            let mut s2 = vec![Complex32::new(0.0, 0.0); VALID];
            let keep = self.scrambler;
            self.scrambler = 0;
            for k in -TOOTH_SPAN..=TOOTH_SPAN {
                let f = cfo0 + k as f64 * tooth;
                // raw carriers: descrambled with option 0, then re-scrambled per option below
                self.demod_symbol_cfo(a0, 0, f, &mut s0);
                self.demod_symbol_cfo(a2, 2, f, &mut s2);
                for (oi, &o) in options.iter().enumerate() {
                    let p0 = scrambler(0);
                    let po = scrambler(o);
                    let (mut acc, mut mag) = (Complex32::new(0.0, 0.0), 0f64);
                    for &i in &pilots {
                        let (j0, j2) = (i, 2 * VALID + i);
                        let a = s0[i] * p0[j0] * po[j0].conj();
                        let b = s2[i] * p0[j2] * po[j2].conj();
                        let n2 = a.norm_sqr();
                        if n2 < 1e-20 {
                            continue;
                        }
                        let r = b * a.conj();
                        acc += r;
                        mag += r.norm() as f64;
                    }
                    let score = if mag > 0.0 {
                        acc.norm() as f64 / mag
                    } else {
                        0.0
                    };
                    if score > best[oi].0 {
                        best[oi] = (score, f);
                    }
                }
            }
            self.scrambler = keep;
            let cur = options.iter().position(|&o| o == keep).unwrap_or(0);
            let mut bi = cur;
            for (oi, b) in best.iter().enumerate() {
                if b.0 > best[bi].0 {
                    bi = oi;
                }
            }
            // hysteresis: another option only when it is clearly better
            if bi != cur && best[bi].0 > 2.0 * best[cur].0 {
                self.scrambler = options[bi];
            } else {
                bi = cur;
            }
            cfo = best[bi].1;
        }
        // the offset and the drift from the pilots, in up to three passes
        let mut turn = [0f64; SYMBOLS];
        let mut drift = 0f64; // phase per unit of carrier frequency index per symbol
        let mut score = 0.0;
        let freq: Vec<f64> = (0..VALID).map(|i| carrier_freq(i) as f64).collect();
        let mut win = vec![Complex32::new(0.0, 0.0); FFT];
        for pass in 0..3 {
            self.derotate(start, cfo);
            for s in 0..SYMBOLS {
                let at = Self::body_at(start, s) - start;
                win.copy_from_slice(&self.rot[at..at + FFT]);
                let mut out = vec![Complex32::new(0.0, 0.0); VALID];
                self.transform(&win, s, &mut out);
                sym[s * VALID..(s + 1) * VALID].copy_from_slice(&out);
            }
            // the ratio of the pilots of symbols two apart, per carrier
            let mut ratio = vec![Complex32::new(0.0, 0.0); VALID];
            for s in 2..SYMBOLS {
                for i in 0..VALID {
                    if map.kind[s % 2][i] != 1 {
                        continue;
                    }
                    let b = sym[(s - 2) * VALID + i];
                    let n2 = b.norm_sqr();
                    if n2 < 1e-20 {
                        continue;
                    }
                    ratio[i] += sym[s * VALID + i] * b.conj();
                }
            }
            // the timing drift: the slope of the ratio's phase over the carriers. Pairs 256 carriers apart
            // keep the noise down and stay unambiguous up to some 800 ppm.
            const D: i32 = 256;
            let mut slope = Complex32::new(0.0, 0.0);
            for i in 0..VALID {
                if ratio[i].norm_sqr() == 0.0 {
                    continue;
                }
                let fj = freq[i] as i32 + D;
                if fj == 0 || fj.abs() > 1538 {
                    continue;
                }
                let j = if fj > 0 {
                    (fj - 1) as usize
                } else {
                    (fj + 3076) as usize
                };
                if ratio[j].norm_sqr() > 0.0 {
                    slope += ratio[j] * ratio[i].conj();
                }
            }
            drift = if slope.norm() > 0.0 {
                slope.arg() as f64 / (2.0 * D as f64)
            } else {
                0.0
            };
            // the mean advance with the drift taken out
            let (mut acc, mut mag) = (Complex32::new(0.0, 0.0), 0f64);
            for i in 0..VALID {
                if ratio[i].norm_sqr() > 0.0 {
                    let r = ratio[i] * cis(-2.0 * drift * freq[i]);
                    acc += r;
                    mag += r.norm() as f64;
                }
            }
            if mag <= 0.0 {
                break;
            }
            let adv = acc.arg() as f64;
            score = acc.norm() as f64 / mag;
            for (s, t) in turn.iter_mut().enumerate() {
                *t = 0.5 * s as f64 * adv;
            }
            let corr = adv * SAMPLE_RATE / (2.0 * PI * 2.0 * OFDM_STEP as f64);
            if pass == 2 || score <= 0.3 || corr.abs() > 1000.0 || corr.abs() < 0.5 {
                break;
            }
            cfo += corr;
        }
        // the turn and the drift taken off every carrier (centred on the middle of the slot)
        let mid_turn = turn.iter().sum::<f64>() / SYMBOLS as f64;
        let mid = (SYMBOLS - 1) as f64 / 2.0;
        for s in 0..SYMBOLS {
            let a = -(turn[s] - mid_turn);
            let d = -drift * (s as f64 - mid);
            for i in 0..VALID {
                sym[s * VALID + i] *= cis(a + d * freq[i]);
            }
        }
        // the channel: the scattered pilots averaged over the slot
        let mut ch = vec![Complex32::new(0.0, 0.0); VALID];
        let mut cn = vec![0u32; VALID];
        let mut pe = vec![0f64; VALID];
        for s in 0..SYMBOLS {
            for i in 0..VALID {
                if map.kind[s % 2][i] == 1 {
                    let p = sym[s * VALID + i];
                    ch[i] += p;
                    pe[i] += p.norm_sqr() as f64;
                    cn[i] += 1;
                }
            }
        }
        let known: Vec<usize> = (0..VALID).filter(|&i| cn[i] > 0).collect();
        if known.len() < 2 {
            return None;
        }
        for &i in &known {
            ch[i] /= cn[i] as f32;
        }
        // interpolate magnitude and unwrapped phase; hold the end values beyond the outer pilots
        let mut ph: Vec<f64> = known.iter().map(|&i| ch[i].arg() as f64).collect();
        for k in 1..ph.len() {
            let mut d = ph[k] - ph[k - 1];
            d -= (d / (2.0 * PI)).round() * 2.0 * PI;
            ph[k] = ph[k - 1] + d;
        }
        let mut k = 0;
        for i in 0..VALID {
            while k + 1 < known.len() && known[k + 1] <= i {
                k += 1;
            }
            if cn[i] > 0 {
                continue;
            }
            if i < known[0] {
                ch[i] = ch[known[0]];
                continue;
            }
            if k + 1 >= known.len() {
                ch[i] = ch[known[k]];
                continue;
            }
            let (a, b) = (known[k], known[k + 1]);
            let t = (i - a) as f64 / (b - a) as f64;
            let m = ch[a].norm() as f64 * (1.0 - t) + ch[b].norm() as f64 * t;
            let p = ph[k] * (1.0 - t) + ph[k + 1] * t;
            ch[i] = Complex32::new((m * p.cos()) as f32, (m * p.sin()) as f32);
        }
        // the noise of the receiver from the spread of the pilots, and the error of the interpolation
        let mut sig2 = 0.0;
        let mut ncar = 0;
        for &i in &known {
            let var = pe[i] / cn[i] as f64 - ch[i].norm_sqr() as f64;
            if var > 0.0 {
                sig2 += var;
                ncar += 1;
            }
        }
        if ncar > 0 {
            sig2 /= ncar as f64;
        }
        let mut est2 = 0.0;
        if known.len() > 2 {
            let mut acc = 0.0;
            for k in 1..known.len() - 1 {
                let d = ch[known[k - 1]] - ch[known[k]] * 2.0 + ch[known[k + 1]];
                acc += d.norm_sqr() as f64;
            }
            est2 = acc / (known.len() - 2) as f64 / 64.0;
            let np = cn[known[0]].max(1) as f64;
            est2 = (est2 - 6.0 * sig2 / (np * 64.0)).max(0.0);
        }
        let floor = (sig2 + est2).max(1e-12);
        // equalise the data carriers; the reliability of every payload carrier
        let mut rel = Vec::with_capacity(PAYLOAD_CARRIERS);
        for s in 0..SYMBOLS {
            for i in 0..VALID {
                if map.kind[s % 2][i] != 0 {
                    continue;
                }
                let h = ch[i];
                let h2 = h.norm_sqr();
                let c = &mut sym[s * VALID + i];
                if h2 > 1e-20 {
                    *c = *c * h.conj() / h2;
                }
                if rel.len() < PAYLOAD_CARRIERS {
                    rel.push(if h2 > 1e-20 {
                        (h2 as f64 / floor) as f32
                    } else {
                        0.0
                    });
                }
            }
        }
        // the indication information: four pilots a bit, derotated by the scattered pilots around them
        let mut acc = [0f64; 16];
        for s in 0..SYMBOLS {
            let row = &sym[s * VALID..(s + 1) * VALID];
            let par = s % 2;
            for (b, pos) in TXINFO_PILOTS.iter().enumerate() {
                for &m in pos {
                    let m = m as usize;
                    let lo = (0..m).rev().find(|&i| map.kind[par][i] == 1);
                    let hi = (m + 1..VALID).find(|&i| map.kind[par][i] == 1);
                    let (Some(lo), Some(hi)) = (lo, hi) else {
                        continue;
                    };
                    let g = (row[lo] + row[hi]) * 0.5;
                    let g2 = g.norm_sqr();
                    if g2 < 1e-20 {
                        continue;
                    }
                    acc[b] += ((row[m] * g.conj()).re / g2) as f64;
                }
            }
        }
        let mut bits = [false; 16];
        for b in 0..16 {
            bits[b] = acc[b] < 0.0;
        }
        Some(SlotOut {
            carriers: sym,
            reliability: rel,
            txinfo: TxInfo::from_bits(&bits),
            cfo_hz: cfo,
            drift: drift * FFT as f64 / (2.0 * PI) * SYMBOLS as f64,
            pilot_score: score,
        })
    }
}
