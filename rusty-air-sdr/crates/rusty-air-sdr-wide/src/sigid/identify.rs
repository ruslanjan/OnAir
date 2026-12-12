// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A picked channel whose peak is less than this over the bins beside it
/// is noise.
const NOISE_CONTRAST_DB: f64 = 3.0;

pub(super) fn identify_impl(x: &[Complex32], fs: f64, o: &Options) -> IdResult {
    let sigs = signatures();
    let mut res = IdResult::default();
    let x = &x[..x.len().min(4 << 20)];
    let n = x.len();
    let f = &mut res.f;
    if n < 4096 || !(fs > 0.0 && fs.is_finite()) {
        f.why = "too few samples".into();
        res.headline = "Too few samples.".into();
        return res;
    }
    f.capture_sec = n as f64 / fs;
    let region = o.hi_hz > o.lo_hz;
    let want = if region {
        (o.hi_hz - o.lo_hz) / 256.0
    } else {
        fs / 4096.0
    };
    let sp = psd(x, fs, want);
    let (lo, hi) = if region {
        // a picked region far wider than the signal in it (a click with a
        // wide mode tuned): measure the signal, not the noise beside it,
        // which made a 25 kHz TETRA carrier "132 kHz wide"
        sp.regions(6.0)
            .into_iter()
            .filter(|r| r.hi_hz > o.lo_hz && r.lo_hz < o.hi_hz)
            .max_by(|a, b| a.power_db.total_cmp(&b.power_db))
            .map(|r| {
                let pad = (0.15 * r.bw_hz).max(2.0 * sp.bin_hz);
                ((r.lo_hz - pad).max(o.lo_hz), (r.hi_hz + pad).min(o.hi_hz))
            })
            .filter(|(a, b)| b - a >= 8.0 * sp.bin_hz && b - a < 0.5 * (o.hi_hz - o.lo_hz))
            .unwrap_or((o.lo_hz, o.hi_hz))
    } else {
        match sp
            .regions(6.0)
            .into_iter()
            .max_by(|a, b| a.power_db.total_cmp(&b.power_db))
        {
            Some(r) => (r.lo_hz - 2.0 * sp.bin_hz, r.hi_hz + 2.0 * sp.bin_hz),
            None => (0.0, 0.0),
        }
    };
    let mut ms = if hi > lo { sp.measure(lo, hi) } else { None };
    // a channel the user picked: flat noise with a raised floor there (the
    // radio's filter shape, the skirts of a strong neighbour) is over the
    // floor of the span but not over the bins beside it (finding N4: flat
    // noise read "QAM, 199 kHz wide, DVB-C")
    if region && sp.contrast(lo, hi).is_some_and(|c| c < NOISE_CONTRAST_DB) {
        ms = None;
    }
    let Some((centre, bw3, bw20, obw, snr, power)) = ms.filter(|m| m.4 >= 3.0) else {
        f.why = "no signal above the noise floor here".into();
        f.module = Mod::Noise;
        res.summary = "nothing but noise".into();
        res.headline = "Nothing but noise here.".into();
        return res;
    };
    f.valid = true;
    f.centre_hz = centre;
    f.bw3_hz = bw3;
    f.bw20_hz = bw20;
    f.obw_hz = obw;
    f.snr_db = snr;
    f.power_db = power;
    // ---- down to the signal
    let sig_w = obw.max(bw20).max(4.0 * sp.bin_hz);
    let mut half = (0.5 * sig_w * 1.15 + 2.0 * sp.bin_hz).min(fs / 2.0);
    if region {
        half = half.min((0.5 * (hi - lo)).max(4.0 * sp.bin_hz));
    }
    let out_rate = (6.0 * half).max(4e3).min(fs);
    let mut mixed = Vec::new();
    rusty_air_sdr_dsp::Mixer::new(fs, -centre).process(x, &mut mixed);
    let mut y = Vec::new();
    rusty_air_sdr_dsp::Resampler::new(fs, out_rate).process(&mixed, &mut y);
    if y.len() < 2048 {
        f.why = "too short a capture for this signal".into();
        f.valid = false;
        res.headline = "Too short a capture for this signal.".into();
        return res;
    }
    let mut w = Work {
        y,
        fsd: out_rate,
        on: Vec::new(),
        core: Vec::new(),
        runs: Vec::new(),
        // the floor is per bin (Blackman-Harris, ENBW about 2 bins): the noise
        // per sample of y is that times the bins in y's band
        noise: lin(sp.floor_db) * (out_rate.min(fs) / sp.bin_hz) / 2.0,
        d: Vec::new(),
        ds: Vec::new(),
        p: Default::default(),
    };
    gate(&mut w, f, sig_w);
    // ---- envelope
    let (mut m2, mut m4, mut non) = (0.0, 0.0, 0usize);
    for i in 0..w.y.len() {
        if w.core[i] {
            let p = w.y[i].norm_sqr() as f64;
            m2 += p;
            m4 += p * p;
            non += 1;
        }
    }
    m2 /= non.max(1) as f64;
    m4 /= non.max(1) as f64;
    let s2 = (m2 - w.noise).max(0.1 * m2);
    let s4 = (m4 - 4.0 * s2 * w.noise - 2.0 * w.noise * w.noise).max(0.5 * s2 * s2);
    f.env_kurt = s4 / (s2 * s2).max(1e-30);
    power_lines(&mut w, f);
    {
        let m = w.y.len().min(1 << 20);
        let z: Vec<Complex32> = (0..m)
            .map(|i| {
                if w.core[i] {
                    w.y[i]
                } else {
                    Complex32::default()
                }
            })
            .collect();
        let p = power_spec(&z);
        let tol = (4.0 * w.fsd / p.len() as f64).max((0.04 * sig_w).min(400.0));
        let c = find_line(&p, w.fsd, -tol, tol);
        f.carrier_db = if c.ok { c.db } else { 0.0 };
    }
    // ---- discriminator
    w.d = vec![0.0; w.y.len()];
    for i in 1..w.y.len() {
        if w.on[i] && w.on[i - 1] {
            w.d[i] = ((w.y[i] * w.y[i - 1].conj()).arg() as f64 * w.fsd / (2.0 * PI)) as f32;
        }
    }
    let fmin = (0.025 * sig_w).max(30.0);
    let fmax = (0.45 * w.fsd).min(1.6 * sig_w);
    let env: Vec<f32> = (0..w.y.len())
        .map(|i| if w.core[i] { w.y[i].norm_sqr() } else { 0.0 })
        .collect();
    let (mut dm, mut dn) = (0.0f64, 0usize);
    for i in 0..w.d.len() {
        if w.on[i] {
            dm += w.d[i] as f64;
            dn += 1;
        }
    }
    dm /= dn.max(1) as f64;
    let dsq: Vec<f32> = (0..w.d.len())
        .map(|i| {
            if w.core[i] {
                ((w.d[i] as f64 - dm).powi(2)) as f32
            } else {
                0.0
            }
        })
        .collect();
    let (le, pe) = rate_line(&env, w.fsd, fmin.max(0.25 * sig_w), fmax);
    let (ld, pd) = rate_line(&dsq, w.fsd, fmin, fmax);
    // The strongest line is not always the symbol rate: the rates of the
    // table with a line of their own (dB, rate), strongest first.
    let table_lines = || {
        let mut out: Vec<(f64, f64)> = Vec::new();
        let mut seen: Vec<f64> = Vec::new();
        for sg in sigs.iter().filter(|s| s.k.source == 0) {
            for &r in sg.k.rates {
                if r < 30.0 || r < fmin || r > fmax || seen.contains(&r) {
                    continue;
                }
                seen.push(r);
                let mut d = 0.0;
                let a = find_line(&pd, w.fsd, r * 0.99, r * 1.01);
                if a.ok {
                    d = a.db;
                }
                if r >= 0.25 * sig_w {
                    let b = find_line(&pe, w.fsd, r * 0.99, r * 1.01);
                    if b.ok {
                        d = f64::max(d, b.db - 4.0);
                    }
                }
                if d >= 9.0 {
                    out.push((d, r));
                }
            }
        }
        out.sort_by(|a, b| b.0.total_cmp(&a.0));
        out.truncate(4);
        out
    };
    // tones in the discriminator (analog FM with a tone), the FM pilot
    let mut tone_frac = 0.0;
    {
        let z: Vec<Complex32> = (0..w.d.len())
            .map(|i| {
                Complex32::new(
                    if w.on[i] {
                        (w.d[i] as f64 - dm) as f32
                    } else {
                        0.0
                    },
                    0.0,
                )
            })
            .collect();
        let p = power_spec(&z);
        let t = find_line(&p, w.fsd, 20.0, 0.45 * w.fsd);
        if t.ok {
            let nn = p.len();
            let k = (t.hz / (w.fsd / nn as f64)).round() as i64;
            let pt: f64 = p[1..nn / 2].iter().sum();
            let pl: f64 = (-3..=3)
                .map(|j| k + j)
                .filter(|&i| i > 0 && i < nn as i64 / 2)
                .map(|i| p[i as usize])
                .sum();
            tone_frac = if pt > 0.0 { pl / pt } else { 0.0 };
        }
        if sig_w > 80e3 && w.fsd > 45e3 {
            let pl = find_line(&p, w.fsd, 18_900.0, 19_100.0);
            f.fm_pilot = pl.ok && pl.db > 15.0;
        }
    }
    // ---- classification
    // a plain carrier is narrower than 400 Hz, or than the few bins that
    // sig_w is at least (a 30 kHz region has 94 Hz bins: a pure tone read
    // "GMSK / MSK, 469 Hz wide")
    let carrier_w = 400.0f64.max(6.0 * sp.bin_hz);
    let mut syms: Vec<f64> = Vec::new();
    let mut mid = 0.0;
    let const_env = f.env_kurt < 1.12;
    if let Some((frame, slot)) = gsm_test(&w, sig_w) {
        // repeats every GSM frame: GMSK of GSM whatever the shape reads as
        f.module = Mod::Gmsk;
        f.sym_rate = GSM_RATE;
        f.gsm_frame = frame;
        f.gsm_slot = slot;
    } else if let Some((rs, db)) = pi4_test(&w, f, sig_w, le) {
        f.module = Mod::Pi4Dqpsk;
        f.sym_rate = snap(sigs, rs);
        f.sym_line_db = db;
    } else if sig_w < carrier_w && f.carrier_db > 15.0 {
        f.module = Mod::Carrier;
    } else if f.env_kurt > 1.6 {
        if f.env_kurt < 3.5 && ofdm_test(&w, f) {
            f.module = Mod::Ofdm;
        } else if f.env_kurt < 2.2 && f.carrier_db < 10.0 && f.line_db[1].max(f.line_db[2]) > 20.0 {
            // a PSK with a small roll-off: the x^n analysis below
        } else if f.duty < 0.97 || le.db > 12.0 {
            f.module = Mod::Pulse;
            if le.ok && le.db > 10.0 {
                f.sym_rate = le.hz;
                f.sym_line_db = le.db;
            }
        } else {
            f.module = Mod::Qam;
        }
    } else if f.carrier_db > 12.0
        && f.env_kurt > 1.04
        && f.line_db[2].max(f.line_db[3]) < f.carrier_db + 6.0
    {
        f.module = Mod::Am;
    }
    if f.module == Mod::Unknown && const_env {
        if f.fm_pilot {
            f.module = Mod::Fm;
        } else if let Some((pair, rate, db)) = afsk_test(&w, dm) {
            f.module = Mod::Fm;
            f.afsk_hz = pair;
            f.sym_rate = rate;
            f.sym_line_db = db;
        } else {
            let line_min = if f.duty < 0.5 { 7.0 } else { 9.0 };
            let mut rl = if ld.ok && ld.db > line_min {
                ld
            } else if le.ok && le.db > line_min {
                le
            } else {
                Line::default()
            };
            let tl = table_lines();
            if !rl.ok
                && let Some(&(d, r)) = tl.first()
            {
                rl = Line {
                    hz: r,
                    db: d,
                    ok: true,
                };
            }
            if rl.ok && rl.hz >= sig_w / 30.0 && tone_frac < 0.85 {
                // the rate whose symbols fall into the cleanest levels
                let first = snap(sigs, rl.hz);
                let mut rs = first;
                let mut best_q = f64::MAX;
                let mut cands = vec![first];
                cands.extend(
                    tl.iter()
                        .map(|t| t.1)
                        .filter(|r| (r / first - 1.0).abs() > 0.02),
                );
                for &c in &cands {
                    smooth(&mut w, c);
                    let mut g = f.clone();
                    if fsk_test(&w, &mut g, c).is_none() {
                        continue;
                    }
                    let gap = if g.fsk_levels == 4 {
                        g.dev_hz[2] - g.dev_hz[1]
                    } else {
                        g.dev_hz[1] - g.dev_hz[0]
                    };
                    let q = g.dev_spread / gap.max(1e-9) * if c == first { 1.0 } else { 1.15 };
                    if q < best_q {
                        best_q = q;
                        rs = c;
                    }
                }
                // a sharply keyed FSK can show its second harmonic: try half the rate
                smooth(&mut w, rs);
                let mut g = f.clone();
                if let Some((sy, m2)) = fsk_test(&w, &mut g, rs) {
                    let lv: Vec<i32> = sy
                        .iter()
                        .map(|&s| if s.is_nan() { -1 } else { (s > m2) as i32 })
                        .collect();
                    let pairs = lv
                        .chunks(2)
                        .filter(|c| c.len() == 2 && c[0] >= 0 && c[1] >= 0);
                    let (mut agree, mut np) = (0, 0);
                    for c in pairs {
                        np += 1;
                        agree += (c[0] == c[1]) as usize;
                    }
                    if np >= 32 && agree as f64 >= 0.88 * np as f64 && rs / 2.0 >= fmin {
                        rs = snap(sigs, rs / 2.0);
                    }
                }
                smooth(&mut w, rs);
                if let Some((sy, m2)) = fsk_test(&w, f, rs) {
                    syms = sy;
                    mid = m2;
                    f.sym_rate = rs;
                    f.sym_line_db = rl.db;
                    if f.fsk_levels == 4 {
                        f.module = Mod::Fsk4;
                    } else {
                        let h = 2.0 * f.dev_hz[1] / rs;
                        f.module = if (h > 0.3 && h < 0.7 && f.line_db[1] > 10.0)
                            || (h > 0.35 && h < 0.65)
                        {
                            Mod::Gmsk
                        } else {
                            Mod::Fsk2
                        };
                    }
                }
            }
            if f.module == Mod::Unknown && f.line_db[1] > 14.0 && f.line_db[1] <= f.line_db[0] + 6.0
            {
                f.module = Mod::Gmsk;
                if ld.ok && ld.db > 8.0 {
                    f.sym_rate = snap(sigs, ld.hz);
                    f.sym_line_db = ld.db;
                }
            }
            if f.module == Mod::Unknown && !(f.line_db[1] > 14.0) {
                f.module = if f.carrier_db > 25.0 && sig_w < carrier_w {
                    Mod::Carrier
                } else {
                    Mod::Fm
                };
            }
        }
    }
    if f.module == Mod::Unknown {
        // linear modulation from the lines of (x/|x|)^n near the centre
        let mut rs = if le.ok && le.db > 9.0 {
            snap(sigs, le.hz)
        } else {
            0.0
        };
        if rs > 0.0 && snap(sigs, rs) == rs && snap(sigs, rs / 2.0) != rs / 2.0 {
            rs = snap(sigs, rs / 2.0);
        }
        if rs > 0.0 {
            f.sym_rate = rs;
            f.sym_line_db = le.db;
        }
        let near = |j: usize, k: f64| {
            f.line_db[j] > 18.0
                && f.line_hz[j].abs()
                    < (0.05 * sig_w * k).max(3.0 * w.fsd / w.p[j].len().max(1) as f64)
        };
        f.module = if near(1, 2.0) && f.line_db[0] < f.line_db[1] - 6.0 {
            Mod::Bpsk
        } else if near(2, 4.0) {
            if f.env_kurt > 1.5 {
                Mod::Qam
            } else {
                Mod::Qpsk
            }
        } else if near(3, 8.0) {
            Mod::Psk8
        } else if f.carrier_db > 12.0 {
            Mod::Am
        } else if f.env_kurt > 1.25 {
            Mod::Qam
        } else {
            Mod::Fm
        };
    }
    f.rf_hz = o.rf_hz + f.centre_hz;
    // ---- frame syncs
    let mut pocsag_hits = None;
    let mut ais_hits = None;
    if matches!(f.module, Mod::Fsk2 | Mod::Gmsk) && !syms.is_empty() {
        let bits: Vec<u8> = syms
            .iter()
            .map(|&s| if s.is_nan() { 255 } else { (s > mid) as u8 })
            .collect();
        pocsag_hits = Some(count_word(&bits, 0x7CD2_15D8, 32, 2));
        if (f.sym_rate - 9600.0).abs() < 100.0 {
            let mut nr = vec![255u8; bits.len()];
            for i in 1..bits.len() {
                if bits[i] <= 1 && bits[i - 1] <= 1 {
                    nr[i] = (bits[i] == bits[i - 1]) as u8;
                }
            }
            ais_hits = Some(count_word(&nr, 0x007E, 16, 1));
        }
    }
    let mut ssb_ok = false;
    if f.obw_hz > 1600.0 && f.obw_hz < 3800.0 && f.env_kurt > 2.6 && f.sym_rate <= 0.0 {
        let bl = ((0.005 * w.fsd) as usize).max(8);
        let nb = w.y.len() / bl;
        if nb >= 60 {
            let pb: Vec<f64> = (0..nb)
                .map(|b| {
                    (w.y[b * bl..(b + 1) * bl]
                        .iter()
                        .map(|v| v.norm_sqr() as f64)
                        .sum::<f64>()
                        / bl as f64
                        - w.noise)
                        .max(0.0)
                })
                .collect();
            let mean = pb.iter().sum::<f64>() / nb as f64;
            let var = pb.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / nb as f64;
            ssb_ok = mean > 0.0 && var.sqrt() / mean > 0.7;
        }
    }
    // ---- scores
    score(&mut res, sigs, o, pocsag_hits, ais_hits, ssb_ok);
    res.cands.sort_by(|a, b| b.score.total_cmp(&a.score));
    calibrate(&mut res);
    res.summary = summary(&res.f);
    res.headline = headline(&res);
    res
}
