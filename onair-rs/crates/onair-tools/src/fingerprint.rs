// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RF fingerprint of one NFM, WFM or AM transmitter.
//!
//! Measured from the channel of one carrier (mixed to 0 Hz by [`Channel`]):
//! * the carrier offset (lag-1 phase estimator) and its warm-up drift,
//! * the keying transient: rise time, overshoot, start-up chirp, settling
//!   time (the carrier must come on inside the capture),
//! * FM: the audio deviation, the pre-emphasis tilt, mains hum; WFM: the
//!   19 kHz pilot level, its exact frequency and its phase jitter; AM: the
//!   modulation depth,
//! * spurs and the I/Q image from a wideband spectrum ([`WidePsd`]).
//!
//! [`Library`] keeps named fingerprints; [`compare`] gives a similarity of
//! 0..100. The oscillator error of the receiver adds to each offset.

use crate::util::{Cf, fft};
use num_complex::Complex64 as Cd;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Nfm,
    Wfm,
    Am,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Nfm => "NFM",
            Kind::Wfm => "WFM",
            Kind::Am => "AM",
        }
    }
    fn dev_default(self) -> f64 {
        match self {
            Kind::Nfm => 300.0,
            Kind::Wfm => 500.0,
            Kind::Am => 2.0,
        }
    }
}

fn pct(v: &[f64], p: f64) -> f64 {
    crate::util::pct(v, p / 100.0)
}

fn sinc_hamming(fc_norm: f64, l: usize) -> Vec<f64> {
    (0..l)
        .map(|j| {
            let t = j as f64 - (l - 1) as f64 / 2.0;
            let a = 2.0 * PI * fc_norm * t;
            let s = if a.abs() < 1e-9 { 1.0 } else { a.sin() / a };
            s * (0.54 - 0.46 * (2.0 * PI * j as f64 / (l - 1) as f64).cos())
        })
        .collect()
}

/// Zero-phase low pass; L/2 samples at each end are dropped.
fn lowpass(x: &[f32], fs: f64, fc: f64) -> Vec<f32> {
    let l = ((6.6 * fs / fc) as usize | 1).clamp(5, 1201);
    if l * 2 > x.len() {
        return Vec::new();
    }
    let h = sinc_hamming(fc / fs, l);
    let sum: f64 = h.iter().sum();
    let h: Vec<f64> = h.iter().map(|v| v / sum).collect();
    (0..x.len() - l + 1)
        .map(|i| {
            h.iter()
                .zip(&x[i..i + l])
                .map(|(a, b)| a * *b as f64)
                .sum::<f64>() as f32
        })
        .collect()
}

/// x minus its moving average over w samples.
fn highpass_box(x: &[f32], w: usize) -> Vec<f32> {
    if x.len() <= w + 2 || w < 2 {
        return x.to_vec();
    }
    let mut s: f64 = x[..w].iter().map(|v| *v as f64).sum();
    (0..x.len() - w)
        .map(|i| {
            let y = (x[i + w / 2] as f64 - s / w as f64) as f32;
            s += x[i + w] as f64 - x[i] as f64;
            y
        })
        .collect()
}

fn rms(x: &[f32]) -> f64 {
    if x.is_empty() {
        return 0.0;
    }
    (x.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
}

/// Peak amplitude of a sine at f (Hann-windowed one-bin DFT).
fn tone_amp(x: &[f32], fs: f64, f: f64) -> f64 {
    let n = x.len();
    if n < 16 {
        return 0.0;
    }
    let w0 = 2.0 * PI * f / fs;
    let (mut acc, mut ws) = (Cd::default(), 0.0);
    for (i, v) in x.iter().enumerate() {
        let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos();
        acc += Cd::from_polar(*v as f64 * w, -w0 * i as f64);
        ws += w;
    }
    2.0 * acc.norm() / ws
}

/// Slope of the spectrum (dB per octave) between flo and fhi.
fn tilt_of(x: &[f32], fs: f64, flo: f64, fhi: f64) -> Option<f64> {
    const N: usize = 1024;
    if x.len() < N {
        return None;
    }
    let mut p = vec![0.0; N / 2];
    let mut segs = 0;
    let mut s = 0;
    let mut buf = vec![Cd::default(); N];
    while s + N <= x.len() {
        for i in 0..N {
            let w = 0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos();
            buf[i] = Cd::new(x[s + i] as f64 * w, 0.0);
        }
        fft(&mut buf, false);
        for i in 0..N / 2 {
            p[i] += buf[i].norm_sqr();
        }
        segs += 1;
        s += N / 2;
    }
    let bh = fs / N as f64;
    let (mut sx, mut sy, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (k, pk) in p.iter().enumerate().skip(1) {
        let f = k as f64 * bh;
        let pk = pk / segs as f64;
        if f < flo || f > fhi || pk <= 0.0 {
            continue;
        }
        let (xx, yy) = (f.log2(), 10.0 * pk.log10());
        sx += xx;
        sy += yy;
        sxx += xx * xx;
        sxy += xx * yy;
        n += 1.0;
    }
    let d = n * sxx - sx * sx;
    (n >= 6.0 && d > 1e-9).then(|| (n * sxy - sx * sy) / d)
}

/// Lag-1 (Kay) frequency of z[a..b], Hz, and the lag sum. `corr` removes
/// the own lag-1 term of the noise.
fn kay(z: &[Cf], a: usize, b: usize, fs: f64, corr: f64) -> (f64, Cd) {
    let mut r = Cd::new(-corr * b.saturating_sub(a + 1) as f64, 0.0);
    for i in a..b.saturating_sub(1).max(a) {
        let p = z[i + 1] * z[i].conj();
        r += Cd::new(p.re as f64, p.im as f64);
    }
    (r.arg() * fs / (2.0 * PI), r)
}

// ------------------------------------------------------------------ Channel

/// Mixes the carrier at `offset_hz` (from the capture centre) to 0 Hz and
/// decimates to a few times the channel width. Streaming.
#[derive(Debug, Clone)]
pub struct Channel {
    out_rate: f64,
    theta: f64,
    noise_lag1: f64,
    dec: usize,
    taps: Vec<Cf>,
    hist: Vec<Cf>,
    ph: f64,
    skip: usize,
}

impl Channel {
    /// `chan_bw_hz` 0: the usual width of the kind.
    pub fn new(in_rate: f64, offset_hz: f64, kind: Kind, chan_bw_hz: f64) -> Channel {
        let in_rate = if in_rate > 0.0 && in_rate.is_finite() {
            in_rate
        } else {
            1.0
        };
        let mut target = match kind {
            Kind::Wfm => 300e3,
            Kind::Nfm => 50e3,
            Kind::Am => 24e3,
        };
        if chan_bw_hz > 0.0 {
            target = f64::max(target, 2.4 * chan_bw_hz);
        }
        let dec = ((in_rate / target).floor() as usize).max(1);
        let out_rate = in_rate / dec as f64;
        let def_bw = match kind {
            Kind::Wfm => 200e3,
            Kind::Nfm => 25e3,
            Kind::Am => 10e3,
        };
        let bw = if chan_bw_hz > 0.0 { chan_bw_hz } else { def_bw };
        let fc = (0.45 * out_rate).min(bw * 0.6).min(0.45 * in_rate);
        let tw = (0.1 * out_rate).max(out_rate - 2.0 * fc);
        let l = ((3.3 * in_rate / tw).ceil() as usize | 1).clamp(9, 4001);
        let theta = 2.0 * PI * offset_hz / in_rate;
        let g = sinc_hamming(fc / in_rate, l);
        let den: f64 = g.iter().map(|v| v * v).sum();
        let num: f64 = (0..l.saturating_sub(dec)).map(|j| g[j] * g[j + dec]).sum();
        let sum: f64 = g.iter().sum();
        let mut taps = vec![Cf::new(0.0, 0.0); l];
        for j in 0..l {
            let ph = (theta * j as f64) % (2.0 * PI);
            let v = g[j] / sum;
            taps[l - 1 - j] = Cf::new((v * ph.cos()) as f32, (v * ph.sin()) as f32);
        }
        Channel {
            out_rate,
            theta,
            noise_lag1: if den > 0.0 { num / den } else { 0.0 },
            dec,
            taps,
            hist: vec![Cf::new(0.0, 0.0); l - 1],
            ph: 0.0,
            skip: 0,
        }
    }
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    pub fn decimation(&self) -> usize {
        self.dec
    }
    /// Lag-1 correlation of white noise after the filter.
    pub fn noise_lag1(&self) -> f64 {
        self.noise_lag1
    }
    /// Appends the new channel samples to `out`.
    pub fn push(&mut self, x: &[Cf], out: &mut Vec<Cf>) {
        let l = self.taps.len();
        let mut buf = std::mem::take(&mut self.hist);
        buf.extend(x.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Cf::new(0.0, 0.0)
            }
        }));
        let n = x.len();
        let mut i = self.skip;
        while i < n {
            let mut acc = Cf::new(0.0, 0.0);
            for (t, b) in self.taps.iter().zip(&buf[i..i + l]) {
                acc += t * b;
            }
            let rot = Cf::new(self.ph.cos() as f32, -self.ph.sin() as f32);
            out.push(acc * rot);
            self.ph = (self.ph + self.theta * self.dec as f64) % (2.0 * PI);
            i += self.dec;
        }
        self.skip = i - n;
        self.hist = buf[buf.len() + 1 - l..].to_vec();
    }
}

// ------------------------------------------------------------------ features

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Spur {
    pub off_hz: f64,
    pub dbc: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Features {
    pub valid: bool,
    pub kind: Kind,
    pub tuned_hz: f64,
    pub rate: f64,
    pub duration_s: f64,
    pub cfo_hz: f64,
    pub cfo_std_hz: f64,
    pub drift_hz_per_s: f64,
    pub snr_db: f64,
    /// The known oscillator error of the receiver (0: unknown).
    pub rx_ppm: f64,
    pub carrier_only: bool,
    /// FM: audio deviation (Hz). AM: depth in percent.
    pub dev_rms_hz: f64,
    pub dev_p95_hz: f64,
    pub tilt_db_oct: f64,
    pub tilt_valid: bool,
    /// 50, 60, 100, 120 Hz (0: not significant).
    pub hum: [f64; 4],
    pub pilot: bool,
    pub pilot_dev_hz: f64,
    pub pilot_err_hz: f64,
    pub pilot_jitter_deg: f64,
    pub transient: bool,
    pub rise_us: f64,
    pub overshoot_pct: f64,
    pub chirp_hz: f64,
    pub settle_ms: f64,
    pub spur_valid: bool,
    pub rx_offset_hz: f64,
    pub spurs: Vec<Spur>,
    pub image_dbc: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Options {
    pub kind: Kind,
    pub tuned_hz: f64,
    /// 0: the default of the kind (NFM 300 Hz, WFM 500 Hz, AM 2 %).
    pub carrier_only_dev_hz: f64,
    /// [`Channel::noise_lag1`].
    pub noise_lag1: f64,
    /// Channel noise power when known; 0: estimated.
    pub noise_floor_pow: f64,
}

/// Analyse the channel samples `z` (carrier near 0 Hz) at rate `fs`. Give
/// the whole transmission with some noise before the carrier to get the
/// transient.
pub fn analyse(z: &[Cf], fs: f64, o: &Options) -> Features {
    let mut f = Features {
        kind: o.kind,
        tuned_hz: o.tuned_hz,
        rate: fs,
        image_dbc: 99.0,
        ..Default::default()
    };
    let n = z.len();
    if !(fs > 0.0) || !fs.is_finite() || n < (fs * 0.03) as usize || n < 16 {
        return f;
    }
    let zz = crate::util::sanitise(z);
    let z = &zz[..];
    // 1. Keying: block power at 0.5 ms.
    let w = ((fs * 0.0005) as usize).max(2);
    let nb = n / w;
    let pb: Vec<f64> = (0..nb)
        .map(|b| {
            z[b * w..(b + 1) * w]
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .sum::<f64>()
                / w as f64
        })
        .collect();
    let (lo, hi) = (pct(&pb, 10.0), pct(&pb, 90.0));
    let keyed = nb > 20 && hi > lo * 10.0 && lo > 0.0;
    let (mut s0, mut e1, mut on_block) = (0, n, 0);
    let mut noise = o.noise_floor_pow;
    if keyed {
        let thr = (lo * hi).sqrt();
        let mut b = 0;
        while b + 3 < nb && !(pb[b] > thr && pb[b + 1] > thr && pb[b + 2] > thr) {
            b += 1;
        }
        on_block = b;
        let mut be = nb;
        while be > on_block + 1 && pb[be - 1] < thr {
            be -= 1;
        }
        let after = be * w - on_block * w;
        let skip = ((fs * 0.06) as usize).min(after * 4 / 10);
        s0 = on_block * w + skip;
        e1 = n.min(be * w);
        if e1 > (fs * 0.004) as usize && be < nb {
            e1 -= (fs * 0.002) as usize;
        }
        if noise <= 0.0 && on_block >= 4 {
            noise = pb[..on_block].iter().sum::<f64>() / on_block as f64;
        }
    }
    if e1 <= s0 + (fs * 0.01) as usize {
        return f;
    }
    let nn = e1 - s0;
    f.duration_s = nn as f64 / fs;
    // 2. Power and SNR.
    let ptot = z[s0..e1].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / nn as f64;
    if noise <= 0.0 {
        let m = 512;
        let wv: Vec<f64> = (0..m)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / m as f64).cos())
            .collect();
        let wp: f64 = wv.iter().map(|v| v * v).sum();
        let mut acc = vec![0.0; m];
        let mut segs = 0;
        let mut a0 = s0;
        let mut buf = vec![Cd::default(); m];
        while a0 + m <= e1 {
            for i in 0..m {
                buf[i] = Cd::new(z[a0 + i].re as f64, z[a0 + i].im as f64) * wv[i];
            }
            fft(&mut buf, false);
            for i in 0..m {
                acc[i] += buf[i].norm_sqr();
            }
            segs += 1;
            a0 += m / 2;
        }
        if segs > 0 {
            acc.iter_mut().for_each(|v| *v /= segs as f64 * wp);
            noise = pct(&acc, 50.0);
        }
    }
    let noise = noise.max(1e-20);
    f.snr_db = 10.0 * ((ptot - noise).max(1e-20) / noise).log10();
    if f.snr_db < 3.0 {
        return f;
    }
    // 3. Carrier offset, its spread, the drift.
    let nc = noise * o.noise_lag1;
    let (f_res, r_all) = kay(z, s0, e1, fs, nc);
    f.cfo_hz = f_res;
    let v: Vec<f64> = (0..4)
        .map(|k| kay(z, s0 + nn * k / 4, s0 + nn * (k + 1) / 4, fs, nc).0)
        .collect();
    let m = v.iter().sum::<f64>() / 4.0;
    f.cfo_std_hz = (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / 3.0).sqrt() / 2.0;
    if nn >= (fs * 0.2) as usize {
        let seg = ((fs * 0.05) as usize).max(8);
        let kk = nn / seg;
        let (mut st, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
        for k in 0..kk {
            let t = (k as f64 + 0.5) * seg as f64 / fs;
            let ff = kay(z, s0 + k * seg, s0 + (k + 1) * seg, fs, nc).0;
            st += t;
            sf += ff;
            stt += t * t;
            stf += t * ff;
        }
        let d = kk as f64 * stt - st * st;
        if kk >= 4 && d > 0.0 {
            f.drift_hz_per_s = (kk as f64 * stf - st * sf) / d;
        }
    }
    // 4. Demodulation.
    let fm = o.kind != Kind::Am;
    let unrot = Cf::new((-r_all.arg()).cos() as f32, (-r_all.arg()).sin() as f32);
    let dem: Vec<f32> = if fm {
        (0..nn - 1)
            .map(|i| {
                let p = z[s0 + i + 1] * z[s0 + i].conj() * unrot;
                (p.im.atan2(p.re) as f64 * fs / (2.0 * PI)) as f32
            })
            .collect()
    } else {
        let mean = z[s0..e1].iter().map(|v| v.norm() as f64).sum::<f64>() / nn as f64;
        (0..nn - 1)
            .map(|i| (100.0 * (z[s0 + i].norm() as f64 / mean.max(1e-30) - 1.0)) as f32)
            .collect()
    };
    let audio_hi = if o.kind == Kind::Wfm { 15000.0 } else { 3000.0 };
    let aud = if fs > 2.4 * audio_hi {
        lowpass(&dem, fs, audio_hi)
    } else {
        Vec::new()
    };
    let aud_hp = if o.kind != Kind::Wfm && !aud.is_empty() {
        highpass_box(&aud, ((fs / 250.0) as usize).max(4))
    } else {
        aud.clone()
    };
    if !aud_hp.is_empty() {
        f.dev_rms_hz = rms(&aud_hp);
        let a: Vec<f64> = aud_hp.iter().map(|v| v.abs() as f64).collect();
        f.dev_p95_hz = pct(&a, 95.0);
    }
    let cthr = if o.carrier_only_dev_hz > 0.0 {
        o.carrier_only_dev_hz
    } else {
        o.kind.dev_default()
    };
    f.carrier_only = f.snr_db >= 6.0 && !aud_hp.is_empty() && f.dev_rms_hz < cthr;
    let modulated = !f.carrier_only && f.snr_db >= 12.0 && !aud_hp.is_empty();
    if modulated && f.snr_db >= 15.0 {
        let t = if o.kind == Kind::Wfm {
            if fs > 30_000.0 {
                tilt_of(&dem, fs, 2000.0, 12000.0)
            } else {
                None
            }
        } else {
            tilt_of(&dem, fs, 400.0, 2800.0)
        };
        if let Some(t) = t {
            f.tilt_db_oct = t;
            f.tilt_valid = true;
        }
    }
    // Hum.
    if !aud.is_empty() && aud.len() >= (fs * 0.4) as usize {
        const HZ: [f64; 4] = [50.0, 60.0, 100.0, 120.0];
        const NB: [f64; 6] = [-23.0, -17.0, -11.0, 11.0, 17.0, 23.0];
        // The tone sums are slow on long audio: at most 2 s.
        let au = &aud[..aud.len().min((fs * 2.0) as usize)];
        for k in 0..4 {
            let a = tone_amp(au, fs, HZ[k]);
            let rf: Vec<f64> = NB
                .iter()
                .map(|d| HZ[k] + d)
                .filter(|fr| *fr >= 10.0 && !HZ.iter().any(|h| (fr - h).abs() < 5.0))
                .map(|fr| tone_amp(au, fs, fr))
                .collect();
            let r = pct(&rf, 50.0);
            let min_abs = if fm { 0.5 } else { 0.05 };
            if !rf.is_empty() && a > 4.0 * r && a > min_abs {
                f.hum[k] = a;
            }
        }
    }
    // WFM pilot.
    if o.kind == Kind::Wfm && fs > 60_000.0 && dem.len() > (fs * 0.3) as usize {
        let b = (fs / 100.0) as usize;
        let kk = dem.len() / b;
        let w1 = 2.0 * PI * 19_000.0 / fs;
        let w2 = 2.0 * PI * 21_000.0 / fs;
        let mut c19 = Vec::with_capacity(kk);
        let mut c21 = Vec::with_capacity(kk);
        for k in 0..kk {
            let (mut a1, mut a2) = (Cd::default(), Cd::default());
            for i in 0..b {
                let j = (k * b + i) as f64;
                let d = dem[k * b + i] as f64;
                a1 += Cd::from_polar(d, -w1 * j);
                a2 += Cd::from_polar(d, -w2 * j);
            }
            c19.push(a1);
            c21.push(a2);
        }
        let m19 = c19.iter().map(|c| c.norm()).sum::<f64>() / kk as f64 * 2.0 / b as f64;
        let m21 = c21.iter().map(|c| c.norm()).sum::<f64>() / kk as f64 * 2.0 / b as f64;
        if m19 > 150.0 && m19 > 4.0 * m21 {
            let r: Cd = (0..kk - 1).map(|k| c19[k + 1] * c19[k].conj()).sum();
            let dph = r.arg();
            f.pilot = true;
            f.pilot_dev_hz = m19;
            f.pilot_err_hz = dph / (2.0 * PI) * fs / b as f64;
            let ph: Vec<f64> = (0..kk)
                .map(|k| (c19[k] * Cd::from_polar(1.0, -dph * k as f64)).arg())
                .collect();
            let mc: Cd = ph.iter().map(|p| Cd::from_polar(1.0, *p)).sum();
            let m = mc.arg();
            let acc: f64 = ph
                .iter()
                .map(|p| {
                    let d = p - m;
                    let d = d - 2.0 * PI * (d / (2.0 * PI)).round();
                    d * d
                })
                .sum();
            f.pilot_jitter_deg = (acc / kk as f64).sqrt().to_degrees();
        }
    }
    // 5. Transient.
    if keyed && on_block * w >= (fs * 0.003) as usize && f.snr_db >= 12.0 {
        let sw = ((fs * 50e-6) as usize).max(1);
        let from = (on_block * w).saturating_sub((fs * 0.003) as usize);
        let to = n.min(s0 + (fs * 0.002) as usize);
        let ab: Vec<f64> = (0..to - from + sw)
            .map(|i| z.get(from + i).map(|v| v.norm() as f64).unwrap_or(0.0))
            .collect();
        let mut amp = Vec::with_capacity(to - from);
        let mut acc: f64 = ab[..sw].iter().sum();
        for i in 0..to - from {
            amp.push(acc / sw as f64);
            acc += ab[i + sw] - ab[i];
        }
        let sa: Vec<f64> = z[s0..e1].iter().map(|v| v.norm() as f64).collect();
        let aa = pct(&sa, 50.0);
        let sig_a = (sa.iter().map(|v| (v - aa).powi(2)).sum::<f64>() / sa.len() as f64).sqrt();
        if let Some(i50) = amp.iter().position(|&a| a >= 0.5 * aa)
            && i50 > 2
        {
            let mut i10 = i50;
            while i10 > 0 && amp[i10 - 1] >= 0.1 * aa {
                i10 -= 1;
            }
            let mut i90 = i50;
            while i90 < amp.len() && amp[i90] < 0.9 * aa {
                i90 += 1;
            }
            if i10 > 0 && i90 < amp.len() {
                f.rise_us = (i90 - i10) as f64 / fs * 1e6;
                let mut pk = amp[i50..].iter().copied().fold(0.0, f64::max);
                let pe = (n - from).min(i50 + (fs * 0.05) as usize);
                let mut i = to;
                while i < from + pe && i + sw < n {
                    let a: f64 = z[i..i + sw].iter().map(|v| v.norm() as f64).sum();
                    pk = pk.max(a / sw as f64);
                    i += 1;
                }
                f.overshoot_pct = ((pk - aa) / aa * 100.0 - 3.0 * sig_a / aa * 100.0).max(0.0);
                let t90 = from + i90;
                let win = ((fs * 0.001) as usize).max(4);
                let mut dev = Vec::new();
                let mut k = 0;
                while k < 220 && t90 + (k + 1) * win < e1 {
                    dev.push(kay(z, t90 + k * win, t90 + (k + 1) * win, fs, nc).0 - f_res);
                    k += 1;
                }
                let mut st = Vec::new();
                let mut a = s0;
                while a + win < e1 && st.len() < 100 {
                    st.push(kay(z, a, a + win, fs, nc).0 - f_res);
                    a += win;
                }
                let sd = if st.is_empty() {
                    0.0
                } else {
                    (st.iter().map(|v| v * v).sum::<f64>() / st.len() as f64).sqrt()
                };
                if !dev.is_empty() {
                    f.chirp_hz = dev[0];
                    let tol = (3.0 * sd).max(0.15 * dev[0].abs());
                    let lim = dev.len().min(60);
                    let first = (0..lim.saturating_sub(2))
                        .find(|&k| {
                            dev[k].abs() <= tol
                                && dev[k + 1].abs() <= tol
                                && dev[k + 2].abs() <= tol
                        })
                        .unwrap_or(lim);
                    f.settle_ms = first as f64;
                    f.transient = true;
                }
            }
        }
    }
    f.valid = true;
    f
}

// ------------------------------------------------------------------ wideband spectrum

/// Decayed Welch spectrum of the wideband capture, for spurs and the I/Q
/// image.
#[derive(Debug, Clone)]
pub struct WidePsd {
    rate: f64,
    alpha: f64,
    win: Vec<f64>,
    p: Vec<f64>,
    discard: usize,
    skip_seg: usize,
    last_pow: f64,
    norm: f64,
    acc: Vec<Cf>,
    segs: usize,
}

impl WidePsd {
    pub const N: usize = 8192;

    pub fn new(rate: f64, memory_sec: f64) -> WidePsd {
        let n = Self::N;
        let rate = if rate > 0.0 && rate.is_finite() {
            rate
        } else {
            1.0
        };
        let seg_t = n as f64 / rate;
        WidePsd {
            rate,
            alpha: (-seg_t / memory_sec.max(seg_t)).exp(),
            win: (0..n)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos())
                .collect(),
            p: vec![0.0; n],
            discard: 0,
            skip_seg: (rate / n as f64 / 150.0).floor().max(1.0) as usize,
            last_pow: 0.0,
            norm: 0.0,
            acc: Vec::with_capacity(n),
            segs: 0,
        }
    }
    pub fn ready(&self) -> bool {
        self.segs > 0
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / Self::N as f64
    }
    pub fn add(&mut self, x: &[Cf]) {
        let n = Self::N;
        let mut i = 0;
        while i < x.len() {
            if self.discard > 0 {
                let d = self.discard.min(x.len() - i);
                self.discard -= d;
                i += d;
                continue;
            }
            let take = (n - self.acc.len()).min(x.len() - i);
            self.acc.extend_from_slice(&x[i..i + take]);
            i += take;
            if self.acc.len() < n {
                continue;
            }
            let pw = self.acc.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
            let jump = self.last_pow > 0.0 && (pw - self.last_pow).abs() > 0.25 * self.last_pow;
            self.last_pow = pw;
            if jump || !pw.is_finite() {
                self.acc.clear();
                self.discard = (self.skip_seg - 1) * n;
                continue;
            }
            let wp: f64 = self.win.iter().map(|w| w * w).sum();
            let mut b: Vec<Cd> = self
                .acc
                .iter()
                .zip(&self.win)
                .map(|(v, w)| Cd::new(v.re as f64 * w, v.im as f64 * w))
                .collect();
            fft(&mut b, false);
            let a = self.alpha;
            self.norm = a * self.norm + (1.0 - a);
            for (k, v) in b.iter().enumerate() {
                let d = &mut self.p[(k + n / 2) % n];
                *d = a * *d + (1.0 - a) * v.norm_sqr() / wp;
            }
            self.segs += 1;
            self.acc.clear();
            self.discard = (self.skip_seg - 1) * n;
        }
    }
    /// Fills the spur fields of `f`. `occ_bw_hz`: the width of the signal
    /// itself around the carrier.
    pub fn spurs(&self, carrier_offset_hz: f64, occ_bw_hz: f64, f: &mut Features) {
        let n = Self::N as i64;
        f.spurs.clear();
        f.image_dbc = 99.0;
        f.spur_valid = false;
        f.rx_offset_hz = carrier_offset_hz;
        if self.segs == 0 || self.norm <= 0.0 {
            return;
        }
        let p: Vec<f64> = self.p.iter().map(|v| v / self.norm).collect();
        let bh = self.bin_hz();
        let kc = (carrier_offset_hz / bh).round() as i64 + n / 2;
        let occ = ((occ_bw_hz / 2.0 / bh).ceil() as i64).max(2);
        if kc - occ < 2 || kc + occ >= n - 2 {
            return;
        }
        let at = |k: i64| p[k.clamp(0, n - 1) as usize];
        let pc: f64 = (kc - occ..=kc + occ).map(at).sum();
        if pc <= 0.0 {
            return;
        }
        let bl = 64i64;
        let nbk = n / bl;
        let fl: Vec<f64> = (0..nbk)
            .map(|b| {
                let v: Vec<f64> = (b * bl..(b + 1) * bl)
                    .filter(|&k| k < kc - occ - 4 || k > kc + occ + 4)
                    .map(at)
                    .collect();
                if v.is_empty() { 0.0 } else { pct(&v, 50.0) }
            })
            .collect();
        let floor_at = |k: i64| fl[(k / bl).clamp(0, nbk - 1) as usize];
        let sum7 = |k: i64| (-3..=3).map(|j| at(k + j)).sum::<f64>() - 7.0 * floor_at(k);
        let kimg = n - kc;
        if (kimg - kc).abs() > occ + 8 {
            let mut best = kimg;
            for j in -2..=2 {
                if at(kimg + j) > at(best) {
                    best = kimg + j;
                }
            }
            let s = sum7(best);
            if s > 7.0 * floor_at(best) * 3.0 {
                f.image_dbc = 10.0 * (s / pc).log10();
            }
        }
        let mut cand: Vec<(i64, f64)> = Vec::new();
        for k in 4..n - 4 {
            if (k - kc).abs() <= occ + 4 || (k - n / 2).abs() <= 4 || (k - kimg).abs() <= 3 {
                continue;
            }
            if (-3..=3).any(|j| at(k + j) > at(k)) || at(k) < floor_at(k) * 10.0 {
                continue;
            }
            let s = sum7(k);
            if s <= 0.0 {
                continue;
            }
            let dbc = 10.0 * (s / pc).log10();
            if dbc > -85.0 {
                cand.push((k, dbc));
            }
        }
        cand.sort_by(|a, b| b.1.total_cmp(&a.1));
        for &(k, dbc) in cand.iter().take(6) {
            let (l0, l1, l2) = (
                (at(k - 1) + 1e-30).ln(),
                (at(k) + 1e-30).ln(),
                (at(k + 1) + 1e-30).ln(),
            );
            let den = l0 - 2.0 * l1 + l2;
            let dk = if den.abs() > 1e-9 {
                (0.5 * (l0 - l2) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            f.spurs.push(Spur {
                off_hz: ((k - kc) as f64 + dk) * bh,
                dbc,
            });
        }
        f.spur_valid = true;
    }
}

// ------------------------------------------------------------------ compare

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub name: String,
    /// Normalised distance.
    pub d: f64,
    pub w: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Match {
    /// 0..100.
    pub score: f64,
    pub weight: f64,
    pub parts: Vec<Part>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MatchOptions {
    /// Receiver drift allowance for the carrier offset.
    pub cfo_tol_hz: f64,
}

impl Default for MatchOptions {
    fn default() -> Self {
        MatchOptions { cfo_tol_hz: 3.0 }
    }
}

fn abs_hz(a: &Features) -> f64 {
    (a.tuned_hz + a.cfo_hz) / (1.0 + a.rx_ppm * 1e-6)
}

/// Similarity of two fingerprints of the same kind.
pub fn compare(a: &Features, b: &Features, mo: &MatchOptions) -> Match {
    let mut m = Match::default();
    if !a.valid || !b.valid || a.kind != b.kind {
        return m;
    }
    let add = |m: &mut Match, name: &str, diff: f64, tol: f64, w: f64| {
        let d = diff.abs() / tol;
        let d = if d.is_finite() { d } else { 10.0 };
        m.parts.push(Part {
            name: name.into(),
            d,
            w,
        });
    };
    add(
        &mut m,
        "carrier offset",
        abs_hz(a) - abs_hz(b),
        mo.cfo_tol_hz.max(3.0 * a.cfo_std_hz.hypot(b.cfo_std_hz)),
        3.0,
    );
    if a.pilot && b.pilot {
        add(
            &mut m,
            "pilot frequency",
            a.pilot_err_hz - b.pilot_err_hz,
            0.05,
            3.0,
        );
        add(
            &mut m,
            "pilot level",
            a.pilot_dev_hz - b.pilot_dev_hz,
            0.04 * a.pilot_dev_hz.max(b.pilot_dev_hz) + 30.0,
            1.5,
        );
        add(
            &mut m,
            "pilot jitter",
            a.pilot_jitter_deg - b.pilot_jitter_deg,
            1.5 + 0.3 * a.pilot_jitter_deg.max(b.pilot_jitter_deg),
            1.0,
        );
    }
    if a.carrier_only && b.carrier_only && a.duration_s.min(b.duration_s) > 0.3 {
        add(
            &mut m,
            "warm-up drift",
            a.drift_hz_per_s - b.drift_hz_per_s,
            1.0 + 0.3 * a.drift_hz_per_s.abs().max(b.drift_hz_per_s.abs()),
            1.5,
        );
    }
    if !a.carrier_only && !b.carrier_only {
        add(
            &mut m,
            "deviation",
            a.dev_p95_hz - b.dev_p95_hz,
            0.5 * a.dev_p95_hz.max(b.dev_p95_hz) + 1.0,
            0.5,
        );
        if a.tilt_valid && b.tilt_valid {
            add(
                &mut m,
                "pre-emphasis",
                a.tilt_db_oct - b.tilt_db_oct,
                3.0,
                0.5,
            );
        }
    }
    for k in 0..4 {
        if a.hum[k] <= 0.0 && b.hum[k] <= 0.0 {
            continue;
        }
        let fl = if a.kind == Kind::Am { 0.05 } else { 0.5 };
        let da = 20.0 * (a.hum[k].max(fl) / fl).log10();
        let db = 20.0 * (b.hum[k].max(fl) / fl).log10();
        add(&mut m, "mains hum", da - db, 6.0, 0.7);
    }
    if a.transient && b.transient {
        add(
            &mut m,
            "rise time",
            (a.rise_us.max(1.0) / b.rise_us.max(1.0)).ln(),
            0.35,
            2.0,
        );
        add(
            &mut m,
            "overshoot",
            a.overshoot_pct - b.overshoot_pct,
            8.0,
            0.7,
        );
        add(
            &mut m,
            "start-up chirp",
            a.chirp_hz - b.chirp_hz,
            25.0 + 0.25 * a.chirp_hz.abs().max(b.chirp_hz.abs()),
            1.5,
        );
        add(
            &mut m,
            "settling",
            a.settle_ms - b.settle_ms,
            2.0 + 0.4 * a.settle_ms.max(b.settle_ms),
            1.5,
        );
    }
    if a.spur_valid && b.spur_valid {
        let (mut sd, mut cnt) = (0.0, 0);
        for (p, q) in [(a, b), (b, a)] {
            for s in p.spurs.iter().filter(|s| s.dbc >= -60.0) {
                sd += match q.spurs.iter().find(|t| (s.off_hz - t.off_hz).abs() < 400.0) {
                    Some(t) => ((s.dbc - t.dbc).abs() / 4.0).powi(2),
                    None => 9.0,
                };
                cnt += 1;
            }
        }
        if cnt > 0 {
            m.parts.push(Part {
                name: "spurs".into(),
                d: (sd / cnt as f64).sqrt(),
                w: 2.0,
            });
        }
        if a.image_dbc < 90.0
            && b.image_dbc < 90.0
            && (a.rx_offset_hz - b.rx_offset_hz).abs() < 25_000.0
        {
            add(&mut m, "I/Q image", a.image_dbc - b.image_dbc, 3.0, 0.7);
        }
    }
    // Each part adds w d^2 (the spurs part too: d = sqrt(sd / cnt)).
    let num: f64 = m.parts.iter().map(|p| p.w * p.d * p.d).sum();
    let den: f64 = m.parts.iter().map(|p| p.w).sum();
    m.weight = den;
    let pen: f64 = m
        .parts
        .iter()
        .filter(|p| p.d > 2.0)
        .map(|p| (p.d - 2.0).powi(2))
        .sum();
    m.score = 100.0 * (-0.5 * (num / den.max(1e-9) + pen)).exp();
    m
}

// ------------------------------------------------------------------ library

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub name: String,
    pub note: String,
    /// Unix seconds.
    pub created: i64,
    pub f: Features,
}

/// Named fingerprints, kept as JSON.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Library {
    pub items: Vec<Entry>,
}

impl Library {
    pub fn add(&mut self, name: &str, f: &Features, note: &str) {
        self.items.push(Entry {
            name: name.into(),
            note: note.into(),
            created: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0),
            f: f.clone(),
        });
    }
    pub fn remove(&mut self, i: usize) -> bool {
        if i < self.items.len() {
            self.items.remove(i);
            true
        } else {
            false
        }
    }
    /// Best matches first; only entries of the same kind.
    pub fn rank(&self, f: &Features, mo: &MatchOptions) -> Vec<(usize, Match)> {
        let mut r: Vec<(usize, Match)> = self
            .items
            .iter()
            .enumerate()
            .filter(|(_, e)| e.f.kind == f.kind)
            .map(|(i, e)| (i, compare(f, &e.f, mo)))
            .collect();
        r.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
        r
    }
    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }
    pub fn from_json(s: &str) -> Result<Library, String> {
        serde_json::from_str(s).map_err(|e| e.to_string())
    }
}

/// From a clip: channelise the carrier at `offset_hz`, analyse, and (with a
/// wide enough clip) measure spurs and the image.
pub fn fingerprint_clip(x: &[Cf], rate: f64, offset_hz: f64, o: &Options) -> Features {
    let mut ch = Channel::new(rate, offset_hz, o.kind, 0.0);
    let mut z = Vec::new();
    for c in x.chunks(65536) {
        ch.push(c, &mut z);
    }
    let mut opt = *o;
    opt.noise_lag1 = ch.noise_lag1();
    let mut f = analyse(&z, ch.out_rate(), &opt);
    if f.valid && x.len() >= WidePsd::N {
        let mut w = WidePsd::new(rate, 0.5);
        w.add(x);
        let occ = match o.kind {
            Kind::Wfm => 200e3,
            Kind::Nfm => 16e3,
            Kind::Am => 10e3,
        };
        w.spurs(offset_hz + f.cfo_hz, occ, &mut f);
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    struct Tx {
        cfo: f64,
        rise_s: f64,
        chirp: f64,
        hum: f64,
        dev: f64,
    }

    /// An NFM transmitter keyed up after 100 ms of noise (more than 10 % of
    /// the capture: the key-up finder compares percentiles), at rate fs.
    fn nfm(tx: &Tx, fs: f64, seed: u64) -> Vec<Cf> {
        let mut rng = Rng::new(seed);
        let n = (fs * 0.6) as usize;
        let on = (fs * 0.1) as usize;
        let mut ph = 0.0f64;
        (0..n)
            .map(|i| {
                let t = (i as f64 - on as f64) / fs;
                let amp = if i < on {
                    0.0
                } else {
                    (t / tx.rise_s).min(1.0)
                };
                let f = tx.cfo
                    + tx.chirp * (-t.max(0.0) / 0.003).exp()
                    + tx.dev * (2.0 * PI * 1000.0 * t).sin()
                    + tx.hum * (2.0 * PI * 50.0 * t).sin();
                ph += 2.0 * PI * f / fs;
                Cf::new((amp * ph.cos()) as f32, (amp * ph.sin()) as f32) + rng.noise(1e-4)
            })
            .collect()
    }

    #[test]
    fn analyse_measures_a_keyed_nfm_carrier() {
        let fs = 48_000.0;
        let tx = Tx {
            cfo: 230.0,
            rise_s: 0.002,
            chirp: 400.0,
            hum: 30.0,
            dev: 1500.0,
        };
        let z = nfm(&tx, fs, 1);
        let f = analyse(&z, fs, &Options::default());
        assert!(f.valid);
        assert!((f.cfo_hz - 230.0).abs() < 2.0, "{}", f.cfo_hz);
        assert!(f.snr_db > 30.0);
        assert!(!f.carrier_only);
        assert!(
            (f.dev_rms_hz - 1500.0 / 2f64.sqrt()).abs() < 150.0,
            "{}",
            f.dev_rms_hz
        );
        assert!(f.transient);
        assert!(f.rise_us > 1000.0 && f.rise_us < 2500.0, "{}", f.rise_us);
        assert!(f.chirp_hz > 50.0, "{}", f.chirp_hz);
        assert!(f.hum[0] > 10.0, "{:?}", f.hum);
    }

    #[test]
    fn same_transmitter_matches_better() {
        let fs = 48_000.0;
        let a = Tx {
            cfo: 230.0,
            rise_s: 0.002,
            chirp: 400.0,
            hum: 0.0,
            dev: 1500.0,
        };
        let b = Tx {
            cfo: -410.0,
            rise_s: 0.0004,
            chirp: -100.0,
            hum: 0.0,
            dev: 2500.0,
        };
        let fa1 = analyse(&nfm(&a, fs, 1), fs, &Options::default());
        let fa2 = analyse(&nfm(&a, fs, 2), fs, &Options::default());
        let fb = analyse(&nfm(&b, fs, 3), fs, &Options::default());
        let mo = MatchOptions::default();
        let same = compare(&fa1, &fa2, &mo).score;
        let other = compare(&fa1, &fb, &mo).score;
        assert!(same > 60.0 && other < 10.0, "{same} {other}");
        let mut lib = Library::default();
        lib.add("A", &fa1, "");
        lib.add("B", &fb, "");
        let r = lib.rank(&fa2, &mo);
        assert_eq!(lib.items[r[0].0].name, "A");
        let back = Library::from_json(&lib.to_json()).unwrap();
        assert_eq!(back.items.len(), 2);
        assert!(lib.remove(0) && !lib.remove(5));
    }

    #[test]
    fn channel_and_clip_path() {
        // The carrier 100 kHz from the centre of a 1 Msps clip.
        let fs = 1e6;
        let tx = Tx {
            cfo: 0.0,
            rise_s: 0.002,
            chirp: 0.0,
            hum: 0.0,
            dev: 0.0,
        };
        let base = nfm(&tx, fs, 5);
        let x = crate::util::mix(&base, fs, 100_000.0 + 57.0);
        let f = fingerprint_clip(&x, fs, 100_000.0, &Options::default());
        assert!(f.valid && f.carrier_only, "{f:?}");
        assert!((f.cfo_hz - 57.0).abs() < 2.0, "{}", f.cfo_hz);
        assert!(f.spur_valid);
        let ch = Channel::new(fs, 0.0, Kind::Nfm, 0.0);
        assert_eq!(ch.decimation(), 20);
        assert!(ch.noise_lag1() > 0.0 && ch.noise_lag1() < 1.0);
    }

    #[test]
    fn wfm_pilot() {
        let fs = 240_000.0;
        let mut ph = 0.0f64;
        let mut rng = Rng::new(9);
        let x: Vec<Cf> = (0..(fs * 0.5) as usize)
            .map(|i| {
                let t = i as f64 / fs;
                let f = 7_000.0 * (2.0 * PI * 19_000.3 * t).sin()
                    + 20_000.0 * (2.0 * PI * 700.0 * t).sin();
                ph += 2.0 * PI * f / fs;
                Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(1e-4)
            })
            .collect();
        let f = analyse(
            &x,
            fs,
            &Options {
                kind: Kind::Wfm,
                ..Default::default()
            },
        );
        assert!(f.pilot, "{f:?}");
        assert!(
            (f.pilot_dev_hz - 7000.0).abs() < 300.0,
            "{}",
            f.pilot_dev_hz
        );
        assert!((f.pilot_err_hz - 0.3).abs() < 0.1, "{}", f.pilot_err_hz);
    }

    #[test]
    fn bad_input() {
        assert!(!analyse(&[], 48_000.0, &Options::default()).valid);
        let nan = vec![Cf::new(f32::NAN, 0.0); 10_000];
        assert!(!analyse(&nan, 48_000.0, &Options::default()).valid);
        let mut ch = Channel::new(f64::NAN, 0.0, Kind::Am, 0.0);
        let mut out = Vec::new();
        ch.push(&nan, &mut out);
        assert!(out.iter().all(|v| v.re.is_finite()));
        let mut w = WidePsd::new(1e6, 0.5);
        w.add(&nan);
        let mut f = Features::default();
        w.spurs(0.0, 1e3, &mut f);
        assert!(compare(&f, &f, &MatchOptions::default()).score == 0.0);
    }
}
