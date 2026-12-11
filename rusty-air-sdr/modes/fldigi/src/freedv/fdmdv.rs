// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Port of codec2 1.2.0 src/fdmdv.c, Copyright (C) 2012 David Rowe, GNU Lesser General Public License version 2.1
// (third_party/codec2): LGPL 2.1 code may be used under the GPL (its section 3).
//! The FDMDV modem of FreeDV 1600: 16 DQPSK carriers 75 Hz apart at 50 baud around 1500 Hz, plus a DBPSK pilot in the middle
//! that carries the frame sync and gives the frequency offset. 8 kHz, 160 samples (20 ms, 32 bits) a frame.
//!
//! The receiver follows the reference structure of fdmdv.c (frequency shift, pilot frequency estimate, per carrier down
//! conversion and root raised cosine filter at four samples a symbol, envelope timing estimate, DQPSK decisions, the sync state
//! machine); the decimating `down_convert_and_rx_filter` of the C code is an optimisation of the same filter and is not used.

use super::tables::{GT_ALPHA5_ROOT, HANNING, PILOT_COEFF};
use crate::common::FftC;
use rusty_air_sdr_core::Complex32 as C;
use std::f32::consts::PI;

const FS: f32 = 8000.0;
const RS: f32 = 50.0;
/// Samples a symbol.
pub const M: usize = 160;
const NSYM: usize = 6;
const NFILTER: usize = NSYM * M;
const NT: usize = 5;
const P: usize = 4;
const NPILOTCOEFF: usize = 30;
const NPILOTBASEBAND: usize = NPILOTCOEFF + M + M / P;
const NPILOTLPF: usize = 4 * M;
const MPILOTFFT: usize = 256;
const NSYNC_MEM: usize = 6;
const TRACK_COEFF: f32 = 0.5;
const SNR_COEFF: f32 = 0.9;
pub const FCENTRE: f32 = 1500.0;
const FSEP: f32 = 75.0;
/// Most input samples a frame.
pub const MAX_NIN: usize = M + M / P;
const SYNC_UW: [i32; NSYNC_MEM] = [1, -1, 1, -1, 1, -1];

fn pi_on_4() -> C {
    C::new(
        std::f32::consts::FRAC_1_SQRT_2,
        std::f32::consts::FRAC_1_SQRT_2,
    )
}

fn normalise(c: &mut C) {
    let m = c.norm();
    if m > 0.0 && m.is_finite() {
        *c /= m;
    } else {
        *c = C::new(1.0, 0.0);
    }
}

fn shift(out: &mut [C], input: &[C], foff: f32, phase: &mut C) {
    let r = C::from_polar(1.0, 2.0 * PI * foff / FS);
    for (o, &x) in out.iter_mut().zip(input) {
        *phase *= r;
        *o = x * *phase;
    }
    normalise(phase);
}

pub struct Fdmdv {
    nc: usize,
    freq: Vec<C>,
    fbb_rect: C,
    // transmitter
    phase_tx: Vec<C>,
    prev_tx_symbols: Vec<C>,
    tx_filter_memory: Vec<[C; NSYM]>,
    tx_pilot_bit: bool,
    fbb_phase_tx: C,
    // receiver
    fbb_phase_rx: C,
    pilot_lut: Vec<C>,
    pilot_lut_index: usize,
    prev_pilot_lut_index: usize,
    pilot_baseband: [Vec<C>; 2],
    pilot_lpf: [Vec<C>; 2],
    fft: FftC,
    pub foff: f32,
    foff_phase_rect: C,
    phase_rx: Vec<C>,
    rx_filter_memory: Vec<Vec<C>>,
    rx_filter_mem_timing: Vec<[C; NT * P]>,
    prev_rx_symbols: Vec<C>,
    phase_difference: Vec<C>,
    sig_est: Vec<f32>,
    noise_est: Vec<f32>,
    fest_state: u8,
    timer: u32,
    sync_mem: [i32; NSYNC_MEM],
    pub sync: bool,
    pub rx_timing: f32,
    /// Input samples the next `demod` wants.
    pub nin: usize,
    // scratch
    bb: Vec<C>,
    fcorr: Vec<C>,
    rx_baseband: Vec<C>,
}

impl Fdmdv {
    pub fn new(nc: usize) -> Self {
        let n1 = nc + 1;
        let mut freq = vec![C::new(1.0, 0.0); n1];
        for (c, f) in freq.iter_mut().enumerate().take(nc) {
            let k = if c < nc / 2 {
                c as f32 - (nc / 2) as f32
            } else {
                c as f32 - (nc / 2) as f32 + 1.0
            };
            *f = C::from_polar(1.0, 2.0 * PI * k * FSEP / FS);
        }
        let mut prev_tx = vec![C::new(1.0, 0.0); n1];
        prev_tx[nc] = C::new(2.0, 0.0);
        let mut f = Fdmdv {
            nc,
            fbb_rect: C::from_polar(1.0, 2.0 * PI * FCENTRE / FS),
            phase_tx: (0..n1)
                .map(|c| C::from_polar(1.0, 2.0 * PI * c as f32 / n1 as f32))
                .collect(),
            prev_tx_symbols: prev_tx,
            tx_filter_memory: vec![[C::default(); NSYM]; n1],
            tx_pilot_bit: false,
            fbb_phase_tx: C::new(1.0, 0.0),
            fbb_phase_rx: C::new(1.0, 0.0),
            pilot_lut: Vec::new(),
            pilot_lut_index: 0,
            prev_pilot_lut_index: 3 * M,
            pilot_baseband: [
                vec![C::default(); NPILOTBASEBAND],
                vec![C::default(); NPILOTBASEBAND],
            ],
            pilot_lpf: [vec![C::default(); NPILOTLPF], vec![C::default(); NPILOTLPF]],
            fft: FftC::new(MPILOTFFT),
            foff: 0.0,
            foff_phase_rect: C::new(1.0, 0.0),
            phase_rx: vec![C::new(1.0, 0.0); n1],
            rx_filter_memory: vec![vec![C::default(); NFILTER]; n1],
            rx_filter_mem_timing: vec![[C::default(); NT * P]; n1],
            prev_rx_symbols: vec![C::new(1.0, 0.0); n1],
            phase_difference: vec![C::default(); n1],
            sig_est: vec![0.0; n1],
            noise_est: vec![0.0; n1],
            fest_state: 0,
            timer: 0,
            sync_mem: [0; NSYNC_MEM],
            sync: false,
            rx_timing: 0.0,
            nin: M,
            bb: vec![C::default(); MAX_NIN],
            fcorr: vec![C::default(); MAX_NIN],
            rx_baseband: vec![C::default(); MAX_NIN],
            freq,
        };
        f.pilot_lut = pilot_lut();
        f
    }

    pub fn bits_per_frame(&self) -> usize {
        self.nc * 2
    }

    // ------------------------------------------------------------ transmitter

    /// One frame: `bits_per_frame()` bits to M complex samples (`tx_fdm` of fdmdv_mod, unscaled). Returns the sync bit for
    /// the next frame.
    pub fn modulate(&mut self, bits: &[u8], out: &mut [C]) -> bool {
        let nc = self.nc;
        let j = C::new(0.0, 1.0);
        let mut sym = vec![C::default(); nc + 1];
        for c in 0..nc {
            let p = self.prev_tx_symbols[c];
            sym[c] = match (bits[2 * c] & 1, bits[2 * c + 1] & 1) {
                (0, 0) => p,
                (0, 1) => j * p,
                (1, 0) => -j * p,
                _ => -p,
            };
        }
        sym[nc] = if self.tx_pilot_bit {
            -self.prev_tx_symbols[nc]
        } else {
            self.prev_tx_symbols[nc]
        };
        self.tx_pilot_bit = !self.tx_pilot_bit;
        self.prev_tx_symbols.copy_from_slice(&sym);
        // tx_filter_and_upconvert
        let gain = std::f32::consts::FRAC_1_SQRT_2;
        out[..M].fill(C::default());
        for c in 0..=nc {
            self.tx_filter_memory[c][NSYM - 1] = sym[c] * gain;
            for (i, o) in out.iter_mut().enumerate().take(M) {
                let mut acc = C::default();
                let mut k = M - i - 1;
                for jj in 0..NSYM {
                    acc += self.tx_filter_memory[c][jj] * (M as f32 * GT_ALPHA5_ROOT[k]);
                    k += M;
                }
                self.phase_tx[c] *= self.freq[c];
                *o += acc * self.phase_tx[c];
            }
        }
        for o in out.iter_mut().take(M) {
            self.fbb_phase_tx *= self.fbb_rect;
            *o = *o * self.fbb_phase_tx * 2.0;
        }
        for p in self.phase_tx.iter_mut() {
            normalise(p);
        }
        normalise(&mut self.fbb_phase_tx);
        for m in self.tx_filter_memory.iter_mut() {
            m.copy_within(1.., 0);
            m[NSYM - 1] = C::default();
        }
        self.tx_pilot_bit
    }

    // ------------------------------------------------------------ receiver

    fn est_freq_offset(&mut self, nin: usize, do_fft: bool) -> f32 {
        let mut res = [(0.0f32, 0.0f32); 2];
        for b in 0..2 {
            let pb = &mut self.pilot_baseband[b];
            pb.copy_within(nin.., 0);
            let mut idx = if b == 0 {
                self.pilot_lut_index
            } else {
                self.prev_pilot_lut_index
            };
            for i in 0..nin {
                pb[NPILOTBASEBAND - nin + i] = self.bb[i] * self.pilot_lut[idx];
                idx = (idx + 1) % (4 * M);
            }
            // lpf_peak_pick
            let lpf = &mut self.pilot_lpf[b];
            lpf.copy_within(nin.., 0);
            for i in NPILOTLPF - nin..NPILOTLPF {
                let j = i + NPILOTBASEBAND - NPILOTLPF;
                let mut s = C::default();
                for k in 0..NPILOTCOEFF {
                    s += pb[j + 1 + k - NPILOTCOEFF] * PILOT_COEFF[k];
                }
                lpf[i] = s;
            }
            if do_fft {
                let mpilot = (FS / (2.0 * 200.0)) as usize;
                let mut s = vec![C::default(); MPILOTFFT];
                for (j, i) in (0..NPILOTLPF).step_by(mpilot).enumerate() {
                    s[j] = lpf[i] * HANNING[i];
                }
                self.fft.forward(&mut s);
                let (mut imax, mut ix) = (0.0f32, 0usize);
                for (i, v) in s.iter().enumerate() {
                    let m = v.norm_sqr();
                    if m > imax {
                        imax = m;
                        ix = i;
                    }
                }
                let r = 2.0 * 200.0 / MPILOTFFT as f32;
                let f = if ix >= MPILOTFFT / 2 {
                    (ix as f32 - MPILOTFFT as f32) * r
                } else {
                    ix as f32 * r
                };
                res[b] = (f, imax);
            }
        }
        self.pilot_lut_index = (self.pilot_lut_index + nin) % (4 * M);
        self.prev_pilot_lut_index = (self.prev_pilot_lut_index + nin) % (4 * M);
        if res[0].1 > res[1].1 {
            res[0].0
        } else {
            res[1].0
        }
    }

    /// Demodulates `rx` (exactly `self.nin` samples) into `bits` (`bits_per_frame()`); returns the reliable sync bit.
    pub fn demod(&mut self, rx: &[C], bits: &mut [u8]) -> bool {
        let nin = self.nin.min(rx.len()).min(MAX_NIN);
        let nc = self.nc;
        let mut bb = std::mem::take(&mut self.bb);
        let mut fbb = self.fbb_phase_rx;
        shift(&mut bb[..nin], &rx[..nin], -FCENTRE, &mut fbb);
        self.fbb_phase_rx = fbb;
        self.bb = bb;
        let coarse = self.est_freq_offset(nin, !self.sync);
        if !self.sync {
            self.foff = coarse;
        }
        let mut fcorr = std::mem::take(&mut self.fcorr);
        let mut ph = self.foff_phase_rect;
        shift(&mut fcorr[..nin], &self.bb[..nin], -self.foff, &mut ph);
        self.foff_phase_rect = ph;
        // down conversion and the receive filter, P outputs a symbol (P - 1 or P + 1 when nin is short or long)
        let n = M / P;
        let mut rx_filt = vec![[C::default(); P + 1]; nc + 1];
        for c in 0..=nc {
            for i in 0..nin {
                self.phase_rx[c] *= self.freq[c];
                self.rx_baseband[i] = fcorr[i] * self.phase_rx[c].conj();
            }
            let mem = &mut self.rx_filter_memory[c];
            for (j, i) in (0..nin).step_by(n).enumerate().take(P + 1) {
                mem.copy_within(n.., 0);
                mem[NFILTER - n..].copy_from_slice(&self.rx_baseband[i..i + n]);
                let mut acc = C::default();
                for k in 0..NFILTER {
                    acc += mem[k] * GT_ALPHA5_ROOT[k];
                }
                rx_filt[c][j] = acc;
            }
            normalise(&mut self.phase_rx[c]);
        }
        self.fcorr = fcorr;
        // timing
        let adjust = (P as i32 - (nin * P / M) as i32).clamp(-1, 1);
        let keep = ((NT - 1) * P) as i32 + adjust;
        let new = (NT * P) as i32 - keep;
        for c in 0..=nc {
            let t = &mut self.rx_filter_mem_timing[c];
            t.copy_within((P as i32 - adjust) as usize..NT * P, 0);
            for j in 0..new as usize {
                t[keep as usize + j] = rx_filt[c][j];
            }
        }
        let mut x = C::default();
        for i in 0..NT * P {
            let env: f32 = (0..=nc)
                .map(|c| self.rx_filter_mem_timing[c][i].norm())
                .sum();
            x += C::from_polar(env, 2.0 * PI * i as f32 / P as f32);
        }
        let mut norm_t = x.im.atan2(x.re) / (2.0 * PI);
        if !norm_t.is_finite() {
            norm_t = 0.0;
        }
        let mut t = norm_t * P as f32 + P as f32 / 4.0;
        if t > P as f32 {
            t -= P as f32;
        }
        if t < -(P as f32) {
            t += P as f32;
        }
        t += (NT / 2) as f32 * P as f32;
        let low = (t.floor() as usize).clamp(1, NT * P);
        let high = (t.ceil() as usize).clamp(1, NT * P);
        let fract = t - t.floor();
        let rx_symbols: Vec<C> = (0..=nc)
            .map(|c| {
                self.rx_filter_mem_timing[c][low - 1] * (1.0 - fract)
                    + self.rx_filter_mem_timing[c][high - 1] * fract
            })
            .collect();
        self.rx_timing = norm_t * M as f32;
        self.nin = M;
        if self.rx_timing > (M / P) as f32 {
            self.nin += M / P;
        }
        if self.rx_timing < -((M / P) as f32) {
            self.nin -= M / P;
        }
        // qpsk_to_bits
        for c in 0..nc {
            let norm = 1.0 / (self.prev_rx_symbols[c].norm() + 1e-6);
            let d = rx_symbols[c] * (self.prev_rx_symbols[c].conj() * norm) * pi_on_4();
            self.phase_difference[c] = d;
            let (msb, lsb) = match (d.re >= 0.0, d.im >= 0.0) {
                (true, true) => (0, 0),
                (false, true) => (0, 1),
                (false, false) => (1, 1),
                (true, false) => (1, 0),
            };
            bits[2 * c] = msb;
            bits[2 * c + 1] = lsb;
        }
        let norm = 1.0 / (self.prev_rx_symbols[nc].norm() + 1e-6);
        let pd = rx_symbols[nc] * (self.prev_rx_symbols[nc].conj() * norm);
        let (sync_bit, ferr) = if pd.re < 0.0 {
            (1, pd.im * norm)
        } else {
            (0, -pd.im * norm)
        };
        self.phase_difference[nc] = pd * pi_on_4();
        self.prev_rx_symbols.copy_from_slice(&rx_symbols);
        // snr_update
        for c in 0..=nc {
            let d = self.phase_difference[c];
            if !(d.re.is_finite() && d.im.is_finite()) {
                continue;
            }
            self.sig_est[c] = SNR_COEFF * self.sig_est[c] + (1.0 - SNR_COEFF) * d.norm();
            let refl = C::new(d.re.abs(), d.im.abs());
            let nse = (pi_on_4() * self.sig_est[c] - refl).norm();
            self.noise_est[c] = SNR_COEFF * self.noise_est[c] + (1.0 - SNR_COEFF) * nse;
        }
        let reliable = self.freq_state(sync_bit);
        if ferr.is_finite() {
            self.foff -= TRACK_COEFF * ferr;
        }
        if !self.foff.is_finite() || self.foff.abs() > 500.0 {
            self.foff = 0.0;
        }
        reliable
    }

    fn freq_state(&mut self, sync_bit: i32) -> bool {
        self.sync_mem.copy_within(1.., 0);
        self.sync_mem[NSYNC_MEM - 1] = 1 - 2 * sync_bit;
        let corr: i32 = self.sync_mem.iter().zip(SYNC_UW).map(|(a, b)| a * b).sum();
        let uw = corr.unsigned_abs() as usize == NSYNC_MEM;
        let reliable = corr == NSYNC_MEM as i32;
        self.fest_state = match self.fest_state {
            0 if uw => {
                self.timer = 0;
                1
            }
            0 => 0,
            1 if uw => {
                self.timer += 1;
                if self.timer == 25 { 2 } else { 1 }
            }
            1 => 0,
            2 if !uw => {
                self.timer = 0;
                3
            }
            2 => 2,
            _ if uw => 2,
            _ => {
                self.timer += 1;
                if self.timer == 50 { 0 } else { 3 }
            }
        };
        self.sync = self.fest_state != 0;
        reliable
    }

    /// SNR estimate in 3 kHz (calc_snr).
    pub fn snr_db(&self) -> f32 {
        let s: f32 = self.sig_est.iter().map(|v| v * v).sum();
        let sdb = 10.0 * (s + 1e-12).log10();
        let mean = self.noise_est.iter().sum::<f32>() / self.noise_est.len() as f32;
        let n50db = 10.0 * (mean * mean + 1e-12).log10();
        sdb - (n50db + 10.0 * (3000.0 / RS).log10())
    }
}

/// The DBPSK pilot over four symbols (it repeats), conjugated (generate_pilot_lut).
fn pilot_lut() -> Vec<C> {
    let mut bit = false;
    let mut symbol = 2f32.sqrt();
    let mut mem = vec![0f32; NFILTER];
    let mut lut = Vec::with_capacity(4 * M);
    for f in 0..8 {
        if bit {
            symbol = -symbol;
        }
        bit = !bit;
        mem[NFILTER - 1] = std::f32::consts::FRAC_1_SQRT_2 * symbol;
        let mut tx = [0f32; M];
        for (i, t) in tx.iter_mut().enumerate() {
            let (mut j, mut k) = (M - 1, M - i - 1);
            while j < NFILTER {
                *t += M as f32 * mem[j] * GT_ALPHA5_ROOT[k];
                j += M;
                k += M;
            }
        }
        mem.copy_within(M.., 0);
        mem[NFILTER - M..].fill(0.0);
        // the pilot is at 0 Hz: the oscillator stays at 1
        if f >= 4 {
            lut.extend(
                tx.iter()
                    .map(|&t| C::new(2f32.sqrt() * 2.0 * t, 0.0).conj()),
            );
        }
    }
    lut
}
