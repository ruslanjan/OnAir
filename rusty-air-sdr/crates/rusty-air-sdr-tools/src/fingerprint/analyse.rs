// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
