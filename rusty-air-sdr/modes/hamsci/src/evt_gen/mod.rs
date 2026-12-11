// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Simulated test signals of the event monitors (nothing here is a recording of a real event). Port of
//! core/src/hamsci/hamsci_evt_gen.cpp; the burst generator is rewritten as streaming block synthesis (the C++
//! rotated a comb of up to 360 tones per sample, too slow at 2 Msps).

use crate::evt::{EvtKind, EvtMonitor};
use crate::util::{Cd, PI, Rng, ifft};
use rusty_air_sdr_core::Complex32;

#[derive(Clone, Debug)]
pub struct GenOpt {
    pub seconds: f64,
    pub noise_db: f64,
    pub offset_hz: f64,
    pub drift_hz: f64,
    pub seed: u32,
    /// Event strength (kind specific, 1.0 = the default).
    pub level: f64,
}

impl Default for GenOpt {
    fn default() -> Self {
        GenOpt {
            seconds: 60.0,
            noise_db: 0.0,
            offset_hz: 0.0,
            drift_hz: 0.0,
            seed: 1,
            level: 1.0,
        }
    }
}

fn sigma(o: &GenOpt) -> f64 {
    10f64.powf(o.noise_db / 20.0)
}

fn c32(re: f64, im: f64) -> Complex32 {
    Complex32::new(re as f32, im as f32)
}

/// Ornstein-Uhlenbeck process (standard deviation sd, correlation time tau, step dt).
struct Ou {
    x: f64,
    a: f64,
    b: f64,
}
impl Ou {
    fn new(sd: f64, tau: f64, dt: f64) -> Ou {
        let a = (-dt / tau.max(1e-9)).exp();
        Ou {
            x: 0.0,
            a,
            b: sd * (1.0 - a * a).sqrt(),
        }
    }
    fn step(&mut self, r: &mut Rng) -> f64 {
        self.x = self.a * self.x + self.b * r.gauss();
        self.x
    }
}

/// Five resonances (7.83 .. 32.5 Hz, about 20 % wide, each from 21 sinusoids with Rayleigh amplitudes), 50 Hz mains
/// and, when `level` > 1, a decaying 12 Hz transient every 60 s from 70 s on. Real samples.
pub fn schumann(rate: f64, o: &GenOpt, f1: f64) -> Vec<Complex32> {
    let mut r = Rng::new(o.seed);
    let n = (o.seconds * rate) as usize;
    let dec = EvtMonitor::decimation(EvtKind::Schumann, rate);
    let fo = rate / dec as f64;
    const MODE: [f64; 5] = [7.83, 14.1, 20.3, 26.3, 32.5];
    const RATIO: [f64; 5] = [10.0, 7.0, 5.0, 4.0, 3.0];
    let k_n = 21;
    let mut comps = Vec::new();
    for m in 0..5 {
        let fm = MODE[m] * f1 / 7.83 + o.offset_hz;
        let bw = 0.2 * fm;
        let pw = RATIO[m] * bw / (fo / 2.0);
        for k in 0..k_n {
            let u = (k as f64 + 0.5) / k_n as f64 - 0.5;
            let f = fm + bw * u * 1.5;
            let w = (-0.5 * (u * 3.0).powi(2)).exp();
            let a = (2.0 * pw / k_n as f64 * w * 1.8).sqrt() * (-(r.uni().max(1e-9)).ln()).sqrt();
            comps.push((f, a, 2.0 * PI * r.uni()));
        }
    }
    let sg = sigma(o);
    let mut last = 0.0;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f64 / rate;
        if i % dec == 0 {
            let to = (t * fo).floor() / fo;
            let mut v = 0.0;
            for &(f, a, ph) in &comps {
                v += a * (2.0 * PI * (f + o.drift_hz * to / o.seconds.max(1.0)) * to + ph).cos();
            }
            v += sg * r.gauss();
            if o.level > 1.0 && t >= 70.0 {
                let tt = (t - 70.0).rem_euclid(60.0);
                v += 6.0
                    * o.level
                    * (-0.5 * ((tt - 0.5) / 0.25).powi(2)).exp()
                    * (2.0 * PI * 12.0 * tt).sin();
            }
            last = v;
        }
        out.push(c32(last + 0.5 * (2.0 * PI * 50.0 * t).sin(), 0.0));
    }
    out
}

/// White noise, sferic impulses about every 0.7 s, whistlers t = t0 + D / sqrt(f) from 9 kHz down to 1.5 kHz and
/// tweeks (the two lowest waveguide modes, cut-off `fc` and 2 fc). Real samples.
pub fn whistler(
    rate: f64,
    o: &GenOpt,
    at: &[f64],
    tweeks: &[f64],
    d: f64,
    fc: f64,
) -> Vec<Complex32> {
    let mut r = Rng::new(o.seed);
    let n = (o.seconds * rate) as usize;
    let dec = EvtMonitor::decimation(EvtKind::Whistler, rate) as f64;
    let sg = sigma(o);
    let snr = 10f64.powf((if o.level == 1.0 { 15.0 } else { o.level }) / 10.0);
    let a = (snr / 85.0).sqrt() * sg / dec.sqrt() * 1.5;
    let mut x: Vec<f64> = (0..n).map(|_| sg * r.gauss()).collect();
    let impulse = |x: &mut Vec<f64>, r: &mut Rng, t: f64, amp: f64| {
        let i0 = (t * rate) as usize;
        let l = ((0.002 * rate) as usize).max(1);
        for k in 0..l {
            if i0 + k < n {
                x[i0 + k] += amp * (-3.0 * k as f64 / l as f64).exp() * r.gauss();
            }
        }
    };
    let mut t = 0.4;
    while t < o.seconds - 0.5 {
        let near = at.iter().any(|&w| t > w - 0.1 && t < w + 2.2)
            || tweeks.iter().any(|&w| t > w - 0.3 && t < w + 0.3);
        let amp = 12.0 * sg * dec.sqrt() * (0.5 + r.uni());
        if !near {
            impulse(&mut x, &mut r, t, amp);
        }
        t += 0.5 + r.uni() * 0.4;
    }
    for &tw in at {
        impulse(&mut x, &mut r, tw, 16.0 * sg * dec.sqrt());
        let t1 = d / 9000f64.sqrt();
        let t2 = d / 1500f64.sqrt();
        let mut i = ((tw + t1) * rate) as usize;
        while i < n && (i as f64 / rate) < tw + t2 {
            let tau = i as f64 / rate - tw;
            let env = ((tau - t1) / 0.03).min((t2 - tau) / 0.1).clamp(0.0, 1.0);
            x[i] += a * env * (-2.0 * PI * d * d / tau + o.offset_hz).cos();
            i += 1;
        }
    }
    for &tk in tweeks {
        impulse(&mut x, &mut r, tk, 16.0 * sg * dec.sqrt());
        for mode in 1..=2 {
            let fcm = fc * mode as f64;
            let mut ph = 0.0;
            let mut i = ((tk + 0.001) * rate) as usize;
            while i < n && (i as f64 / rate) < tk + 0.12 {
                let dt = i as f64 / rate - tk;
                let q = 1.0 / (1.0 + dt / 0.010);
                let f = fcm / (1.0 - q * q).sqrt();
                ph += 2.0 * PI * f / rate;
                x[i] += 2.0 * a * if mode == 1 { 1.0 } else { 0.6 } * (-dt / 0.05).exp() * ph.cos();
                i += 1;
            }
        }
    }
    x.into_iter().map(|v| c32(v, 0.0)).collect()
}

/// Complex noise, a carrier at 30 Hz + offset keyed on at each start for `tx_len` s (50 dB over the noise in 4 Hz),
/// and its echo `delay` s later, shifted by `doppler` Hz, spread by `spread` Hz, `echo_snr` dB over the noise in 12 Hz.
pub fn eme(
    rate: f64,
    o: &GenOpt,
    starts: &[f64],
    tx_len: f64,
    delay: f64,
    doppler: f64,
    spread: f64,
    echo_snr: f64,
) -> Vec<Complex32> {
    let mut r = Rng::new(o.seed);
    let n = (o.seconds * rate) as usize;
    let dec = EvtMonitor::decimation(EvtKind::Eme, rate) as f64;
    let sg = sigma(o);
    let n_out = sg * sg / dec;
    let f_out = rate / dec;
    let atx = (1e5 * 4.0 / f_out * n_out).sqrt();
    let ae = (10f64.powf(echo_snr / 10.0) * 12.0 / f_out * n_out).sqrt();
    let mut ou = Ou::new(spread / 2.5, 0.3, 1.0 / rate);
    let (mut ph_tx, mut ph_e) = (0.0f64, 0.0f64);
    let f0 = 30.0 + o.offset_hz;
    let keyed = |t: f64, sh: f64| starts.iter().any(|&s| t >= s + sh && t < s + sh + tx_len);
    let s2 = 0.5f64.sqrt();
    (0..n)
        .map(|i| {
            let t = i as f64 / rate;
            let fd = o.drift_hz * t / o.seconds.max(1.0);
            ph_tx = (ph_tx + 2.0 * PI * (f0 + fd) / rate) % (2.0 * PI);
            ph_e = (ph_e + 2.0 * PI * (f0 + fd + doppler + ou.step(&mut r)) / rate) % (2.0 * PI);
            let mut v = Cd::new(sg * r.gauss() * s2, sg * r.gauss() * s2);
            if keyed(t, 0.0) {
                v += Cd::new(atx * ph_tx.cos(), atx * ph_tx.sin());
            }
            if keyed(t, delay) {
                v += Cd::new(ae * ph_e.cos(), ae * ph_e.sin());
            }
            c32(v.re, v.im)
        })
        .collect()
}

/// Complex noise plus a beacon carrier at `offset_hz`, present during the openings, `level` dB over the noise in one
/// 2 Hz bin (default 20 dB), Doppler spread `spread` Hz and slow fading of `flutter_db`.
pub fn beacon(
    rate: f64,
    o: &GenOpt,
    open_at: &[f64],
    open_sec: f64,
    spread: f64,
    flutter_db: f64,
) -> Vec<Complex32> {
    let mut r = Rng::new(o.seed);
    let n = (o.seconds * rate) as usize;
    let dec = EvtMonitor::decimation(EvtKind::Aurora, rate) as f64;
    let sg = sigma(o);
    let n_out = sg * sg / dec;
    let lvl = if o.level == 1.0 { 20.0 } else { o.level };
    let ac = (10f64.powf(lvl / 10.0) * n_out / (0.667 * 1024.0)).sqrt();
    let mut fm = Ou::new(spread / 2.5, 0.05, 1.0 / rate);
    let mut am = Ou::new(flutter_db, 3.0, 1.0 / rate);
    let mut ph = 0.0f64;
    let s2 = 0.5f64.sqrt();
    (0..n)
        .map(|i| {
            let t = i as f64 / rate;
            let fdev = if spread > 0.0 { fm.step(&mut r) } else { 0.0 };
            ph = (ph
                + 2.0 * PI * (o.offset_hz + o.drift_hz * t / o.seconds.max(1.0) + fdev) / rate)
                % (2.0 * PI);
            let mut v = Cd::new(sg * r.gauss() * s2, sg * r.gauss() * s2);
            let open = open_at.iter().any(|&s| t >= s && t < s + open_sec);
            let g = if flutter_db > 0.0 {
                am.step(&mut r)
            } else {
                0.0
            };
            if open {
                let a = ac * 10f64.powf(g / 20.0);
                v += Cd::new(a * ph.cos(), a * ph.sin());
            }
            c32(v.re, v.im)
        })
        .collect()
}

/// Streaming Jove / CALLISTO signal: complex noise (power 1 x noise_db) and bursts `level` dB (default 6) over the
/// background in the band they cover, `burst_bw` wide, centred on `offset_hz` and drifting by `drift` Hz/s. The
/// signal loops every `opt.seconds`. Made in blocks of 4096 samples by inverse FFT of shaped noise.
pub struct BurstSignal {
    rate: f64,
    o: GenOpt,
    at: Vec<f64>,
    burst_sec: f64,
    drift: f64,
    bw: f64,
    rng: Rng,
    n: u64,
    block: Vec<Cd>,
    pos: usize,
}

const BLK: usize = 4096;

impl BurstSignal {
    pub fn new(rate: f64, o: GenOpt, at: Vec<f64>, burst_sec: f64, drift: f64, bw: f64) -> Self {
        let rng = Rng::new(o.seed);
        BurstSignal {
            rate,
            o,
            at,
            burst_sec,
            drift,
            bw,
            rng,
            n: 0,
            block: Vec::new(),
            pos: BLK,
        }
    }

    fn make_block(&mut self) {
        let len = (self.o.seconds * self.rate).max(BLK as f64) as u64;
        let t = (self.n % len) as f64 / self.rate;
        let sg = sigma(&self.o);
        let lvl = if self.o.level == 1.0 {
            6.0
        } else {
            self.o.level
        };
        let add = 10f64.powf(lvl / 10.0) - 1.0;
        let active = self
            .at
            .iter()
            .find(|&&s| t >= s && t < s + self.burst_sec)
            .copied();
        let s2 = 0.5f64.sqrt();
        self.block.clear();
        // white noise in the frequency domain: an inverse FFT of N complex Gaussians of variance 1 / N is white noise
        // of variance 1 per sample
        let scale = 1.0 / (BLK as f64).sqrt();
        let bin_hz = self.rate / BLK as f64;
        let (c, half) = match active {
            Some(s) => (self.o.offset_hz + self.drift * (t - s), self.bw / 2.0),
            None => (0.0, -1.0),
        };
        for k in 0..BLK {
            let f = if k < BLK / 2 {
                k as f64
            } else {
                k as f64 - BLK as f64
            } * bin_hz;
            let mut g = sg * scale;
            if half >= 0.0 && (f - c).abs() <= half && f.abs() <= 0.45 * self.rate {
                g *= (1.0 + add).sqrt();
            }
            self.block.push(Cd::new(
                g * self.rng.gauss() * s2,
                g * self.rng.gauss() * s2,
            ));
        }
        ifft(&mut self.block);
        if self.o.drift_hz != 0.0 {
            let gdb = self.o.drift_hz * t / self.o.seconds.max(1.0);
            let gain = 10f64.powf(gdb / 20.0);
            self.block.iter_mut().for_each(|v| *v *= gain);
        }
        self.pos = 0;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= BLK {
                self.make_block();
            }
            let v = self.block[self.pos];
            *o = c32(v.re, v.im);
            self.pos += 1;
            self.n += 1;
        }
    }
}

#[cfg(test)]
mod tests;
