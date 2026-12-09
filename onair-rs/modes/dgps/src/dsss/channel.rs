// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

// ------------------------------------------------------------------ codes

pub(super) fn g1_seq() -> [u8; CHIPS] {
    let mut g = [1u8; 11];
    let mut out = [0u8; CHIPS];
    for o in out.iter_mut() {
        *o = g[10];
        let f = g[3] ^ g[10];
        for i in (2..=10).rev() {
            g[i] = g[i - 1];
        }
        g[1] = f;
    }
    out
}

/// G2 from a start state (stage 1..=10 as `init[0..10]`).
pub(super) fn g2_seq(init: [u8; 10]) -> [u8; CHIPS] {
    let mut g = [0u8; 11];
    g[1..].copy_from_slice(&init);
    let mut out = [0u8; CHIPS];
    for o in out.iter_mut() {
        *o = g[10];
        let f = g[2] ^ g[3] ^ g[6] ^ g[8] ^ g[9] ^ g[10];
        for i in (2..=10).rev() {
            g[i] = g[i - 1];
        }
        g[1] = f;
    }
    out
}

/// The L1 C/A code with a G2 delay: chip i is G1(i) xor G2(i - delay).
pub fn l1_code_delay(delay: usize) -> [u8; CHIPS] {
    let g1 = g1_seq();
    let g2 = g2_seq([1; 10]);
    let mut out = [0u8; CHIPS];
    for (i, o) in out.iter_mut().enumerate() {
        *o = g1[i] ^ g2[(i + CHIPS - delay % CHIPS) % CHIPS];
    }
    out
}

/// The L1 C/A code of an SBAS PRN (120..=158).
pub fn sbas_code(prn: u8) -> Option<[u8; CHIPS]> {
    let d = *SBAS_DELAY.get(usize::from(prn).checked_sub(120)?)?;
    Some(l1_code_delay(usize::from(d)))
}

/// The NavIC L5 SPS code of a PRN (1..=14).
pub fn navic_code(prn: u8) -> Option<[u8; CHIPS]> {
    let s = NAVIC_G2_L5
        .get(usize::from(prn).checked_sub(1)?)?
        .as_bytes();
    // the table's bit 1 is the output stage (the ICD's check column shows it)
    let mut init = [0u8; 10];
    for i in 0..10 {
        init[i] = u8::from(s[9 - i] == b'1');
    }
    let g1 = g1_seq();
    let g2 = g2_seq(init);
    let mut out = [0u8; CHIPS];
    for i in 0..CHIPS {
        out[i] = g1[i] ^ g2[i];
    }
    Some(out)
}

/// conj(FFT(code sampled at FS)).
pub fn code_spectrum(code: &[u8; CHIPS]) -> Vec<Complex32> {
    let mut planner = FftPlanner::<f32>::new();
    let fft = planner.plan_fft_forward(N);
    let mut v: Vec<Complex32> = (0..N)
        .map(|n| {
            let chip = ((n as f64 * CHIP_RATE / FS) as usize) % CHIPS;
            Complex32::new(if code[chip] != 0 { -1.0 } else { 1.0 }, 0.0)
        })
        .collect();
    fft.process(&mut v);
    v.iter().map(|z| z.conj()).collect()
}

impl Acquirer {
    pub fn new(ms: usize, range_hz: f64, threshold: f32) -> Self {
        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(N);
        let ifft = planner.plan_fft_inverse(N);
        let scratch = vec![
            Complex32::default();
            fft.get_inplace_scratch_len()
                .max(ifft.get_inplace_scratch_len())
        ];
        let half_turn = (0..N)
            .map(|n| {
                let a = -2.0 * PI * STEP_HZ * n as f64 / FS;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        Acquirer {
            ifft,
            fft,
            ms,
            spectra: vec![vec![Complex32::default(); N]; 2 * ms],
            half_turn,
            work: vec![Complex32::default(); N],
            scratch,
            power: vec![0.0; N],
            grid: Vec::new(),
            range_hz,
            threshold,
        }
    }

    /// Samples one search needs.
    pub fn block_len(&self) -> usize {
        self.ms * N
    }

    /// Take a block of `block_len` samples (shorter blocks are padded).
    pub fn prepare(&mut self, block: &[Complex32]) {
        for ms in 0..self.ms {
            for h in 0..2 {
                let s = &mut self.spectra[h * self.ms + ms];
                for (n, o) in s.iter_mut().enumerate() {
                    let x = block.get(ms * N + n).copied().unwrap_or_default();
                    *o = if h == 1 { x * self.half_turn[n] } else { x };
                }
                self.fft.process_with_scratch(s, &mut self.scratch);
            }
        }
    }

    /// Search one code (from [`code_spectrum`]) in the prepared block.
    pub fn search(&mut self, prn: u8, code: &[Complex32]) -> Option<AcqHit> {
        if code.len() != N {
            return None;
        }
        let jmax = (self.range_hz / STEP_HZ).round().clamp(0.0, 40.0) as i32;
        let nb = (2 * jmax + 1) as usize;
        self.grid.clear();
        self.grid.reserve(nb * N);
        let mut best = (0f32, 0usize, 0usize);
        let mut total = 0f64;
        for (bi, j) in (-jmax..=jmax).enumerate() {
            let k = (i64::from(j.div_euclid(2))).rem_euclid(N as i64) as usize;
            let h = j.rem_euclid(2) as usize;
            self.power.iter_mut().for_each(|p| *p = 0.0);
            for ms in 0..self.ms {
                let s = &self.spectra[h * self.ms + ms];
                let (head, tail) = self.work.split_at_mut(N - k);
                for ((w, &x), &c) in head.iter_mut().zip(&s[k..]).zip(&code[..N - k]) {
                    *w = x * c;
                }
                for ((w, &x), &c) in tail.iter_mut().zip(&s[..k]).zip(&code[N - k..]) {
                    *w = x * c;
                }
                self.ifft
                    .process_with_scratch(&mut self.work, &mut self.scratch);
                for (p, w) in self.power.iter_mut().zip(self.work.iter()) {
                    *p += w.norm_sqr();
                }
            }
            for (lag, &p) in self.power.iter().enumerate() {
                total += f64::from(p);
                if p > best.0 {
                    best = (p, bi, lag);
                }
            }
            self.grid.extend_from_slice(&self.power);
        }
        let mean = (total / (nb * N) as f64) as f32;
        if mean.is_nan() || mean <= 0.0 || !best.0.is_finite() {
            return None;
        }
        let ratio = best.0 / mean;
        if ratio < self.threshold {
            return None;
        }
        let (_, bi, lag) = best;
        let amp = |b: usize, l: usize| self.grid[b * N + l % N].sqrt();
        let parab = |a: f32, b: f32, c: f32| {
            let d = a - 2.0 * b + c;
            if d.abs() > 1e-20 {
                (0.5 * (a - c) / d).clamp(-0.5, 0.5)
            } else {
                0.0
            }
        };
        let df = if bi > 0 && bi + 1 < nb {
            parab(amp(bi - 1, lag), amp(bi, lag), amp(bi + 1, lag))
        } else {
            0.0
        };
        let dl = parab(amp(bi, lag + N - 1), amp(bi, lag), amp(bi, lag + 1));
        let j = bi as f64 - f64::from(jmax) + f64::from(df);
        Some(AcqHit {
            prn,
            doppler_hz: j * STEP_HZ,
            code_start: (lag as f64 + f64::from(dl)).rem_euclid(N as f64),
            ratio,
        })
    }
}

impl SigGen {
    /// `carrier_hz`: the signal's nominal carrier; `doppler_hz`: the carrier
    /// offset seen; `clock_ppm`: the receiver's sample clock error (it moves
    /// the carrier by -ppm * carrier and stretches time).
    pub fn new(
        code: &[u8; CHIPS],
        carrier_hz: f64,
        doppler_hz: f64,
        clock_ppm: f64,
        amp: f32,
        start_chip: f64,
    ) -> Self {
        let e = clock_ppm * 1e-6;
        let dt = 1.0 / (FS * (1.0 + e));
        let f_obs = doppler_hz - e * carrier_hz;
        SigGen {
            code: code
                .iter()
                .map(|&b| if b != 0 { -1.0 } else { 1.0 })
                .collect(),
            code_phase: start_chip.rem_euclid(CHIPS as f64),
            code_step: CHIP_RATE * (1.0 + doppler_hz / carrier_hz) * dt,
            carr_phase: 0,
            carr_step: ((f_obs / FS) * 4_294_967_296.0).round() as i64 as u32,
            amp,
            epoch: 0,
        }
    }

    /// The next sample with data sign `sign`; true when a code period ended.
    pub fn next(&mut self, sign: f32) -> (Complex32, bool) {
        let c = self.code[(self.code_phase as usize).min(CHIPS - 1)];
        let z = nco(self.carr_phase) * (self.amp * sign * c);
        self.carr_phase = self.carr_phase.wrapping_add(self.carr_step);
        self.code_phase += self.code_step;
        let wrapped = self.code_phase >= CHIPS as f64;
        if wrapped {
            self.code_phase -= CHIPS as f64;
            self.epoch += 1;
        }
        (z, wrapped)
    }
}

/// Amplitude of a signal of `cn0_db` dB-Hz in complex noise of power `noise_var` at FS.
pub fn amp_for_cn0(cn0_db: f64, noise_var: f64) -> f32 {
    (10f64.powf(cn0_db / 10.0) * noise_var / FS).sqrt() as f32
}

/// exp(+j 2 pi phase / 2^32), from the table (for the generators).
pub fn nco(phase: u32) -> Complex32 {
    CARRIER[(phase >> 22) as usize].conj()
}

pub(super) fn loop2(bn: f64) -> (f64, f64) {
    let w0 = bn / 0.53;
    (std::f64::consts::SQRT_2 * w0, w0 * w0)
}

impl Channel {
    /// A channel on a hit found in a block that began `elapsed` samples ago.
    /// `carrier_hz` is the signal's carrier (for the code Doppler).
    pub fn new(hit: &AcqHit, code: &[u8; CHIPS], elapsed: u64, carrier_hz: f64) -> Self {
        let f = |b: u8| if b != 0 { -1.0 } else { 1.0 };
        let mut c = Vec::with_capacity(CHIPS + 2);
        c.push(f(code[CHIPS - 1]));
        c.extend(code.iter().map(|&b| f(b)));
        c.push(f(code[0]));
        let code_rate = CHIP_RATE * (1.0 + hit.doppler_hz / carrier_hz);
        let chips = ((elapsed as f64 - hit.code_start) * code_rate / FS).rem_euclid(CHIPS as f64);
        Channel {
            prn: hit.prn,
            code: c,
            carrier_hz,
            code_phase: ((chips * 4_294_967_296.0) as u64).min(PERIOD - 1),
            code_rate,
            carr_phase: 0,
            carr_freq: hit.doppler_hz,
            carr_int: hit.doppler_hz,
            acc: [Complex32::default(); 3],
            acc_n: 0,
            ms: 0,
            prev_p: Complex32::default(),
            noise_var: 0.0,
            pow_sum: 0.0,
            pow_len: 0.0,
            pow_n: 0,
            cn0: f64::NAN,
            low: 0,
            dead: false,
            prompts: Vec::new(),
        }
    }

    pub fn doppler(&self) -> f64 {
        self.carr_freq
    }

    /// True once the carrier loop has left the FLL.
    pub fn pulled_in(&self) -> bool {
        self.ms >= FLL_MS
    }

    pub fn process(&mut self, x: &[Complex32]) {
        if self.dead {
            return;
        }
        let table = &*CARRIER;
        for &s in x {
            let w = s * table[(self.carr_phase >> 22) as usize];
            let p = self.code_phase as i64;
            let idx = |ph: i64| -> usize { ((ph >> 32) + 1).clamp(0, CHIPS as i64 + 1) as usize };
            self.acc[0] += w * self.code[idx(p + HALF)];
            self.acc[1] += w * self.code[idx(p)];
            self.acc[2] += w * self.code[idx(p - HALF)];
            self.acc_n += 1;
            let pstep = ((self.carr_freq / FS) * 4_294_967_296.0).round() as i64 as u32;
            self.carr_phase = self.carr_phase.wrapping_add(pstep);
            let cstep =
                ((self.code_rate / FS) * 4_294_967_296.0).clamp(1.0, 4.0 * 4_294_967_296.0) as u64;
            self.code_phase += cstep;
            if self.code_phase >= PERIOD {
                self.code_phase -= PERIOD;
                self.epoch();
            }
        }
    }

    pub(super) fn epoch(&mut self) {
        let [e, p, l] = self.acc;
        let n = f64::from(self.acc_n.max(1));
        self.acc = [Complex32::default(); 3];
        self.acc_n = 0;
        self.ms += 1;
        let t = 1e-3;
        let (pi, pq) = (f64::from(p.re), f64::from(p.im));
        if self.ms <= FLL_MS {
            // FLL, insensitive to a data sign change (atan of cross / dot)
            let (qi, qq) = (f64::from(self.prev_p.re), f64::from(self.prev_p.im));
            if self.ms > 1 {
                let dot = qi * pi + qq * pq;
                let cross = qi * pq - qq * pi;
                if dot.abs() > 1e-30 {
                    let ferr = (cross / dot).atan() / (2.0 * PI * t);
                    let k = if self.ms < 100 { 0.25 } else { 0.1 };
                    self.carr_int += k * ferr;
                }
            }
            self.carr_freq = self.carr_int;
        } else {
            let err = if pi.abs() > 1e-30 {
                (pq / pi).atan()
            } else {
                0.0
            };
            let (kp, ki) = loop2(if self.ms < 600 { 25.0 } else { 15.0 });
            self.carr_int += ki * t * err / (2.0 * PI);
            self.carr_freq = self.carr_int + kp * err / (2.0 * PI);
        }
        self.prev_p = p;
        // DLL, first order, aided by the carrier
        let (ea, la) = (f64::from(e.norm()), f64::from(l.norm()));
        let tau = if ea + la > 0.0 {
            0.5 * (ea - la) / (ea + la)
        } else {
            0.0
        };
        let k = if self.ms < 1000 { 8.0 } else { 2.0 };
        self.code_rate = CHIP_RATE * (1.0 + self.carr_freq / self.carrier_hz) + k * tau;
        // C/N0 from the prompt power against the input noise
        self.pow_sum += f64::from(p.norm_sqr());
        self.pow_len += n;
        self.pow_n += 1;
        if self.pow_n >= CN0_MS {
            let l = self.pow_len / f64::from(self.pow_n);
            let ps = self.pow_sum / f64::from(self.pow_n);
            let sig = (ps - self.noise_var * l) / (l * l);
            let cn0 = if sig > 0.0 && self.noise_var > 0.0 {
                10.0 * (sig * FS / self.noise_var).log10()
            } else {
                0.0
            };
            self.cn0 = if self.cn0.is_nan() {
                cn0
            } else {
                0.7 * self.cn0 + 0.3 * cn0
            };
            self.pow_sum = 0.0;
            self.pow_len = 0.0;
            self.pow_n = 0;
            if self.ms > 1500 && self.cn0 < 26.0 {
                self.low += 1;
                if self.low >= 5 {
                    self.dead = true;
                }
            } else {
                self.low = 0;
            }
        }
        if self.ms > FLL_MS && self.prompts.len() < 100_000 {
            self.prompts.push(p.re);
        }
    }
}
