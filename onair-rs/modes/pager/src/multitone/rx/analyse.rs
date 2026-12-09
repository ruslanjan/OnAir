// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The analysis of one transmission.

use super::*;

impl MultitoneReceiver {
    pub fn analyse(&mut self, disc: &[f32], start: f64, dur: f64) -> TxInfo {
        let mut tx = TxInfo {
            time_sec: start,
            dur_sec: dur,
            snr_db: self.snr_peak,
            ..Default::default()
        };
        tx.dev_hz = 0.5 * (pct(disc, 0.98) - pct(disc, 0.02)) * RATE / std::f64::consts::TAU;
        // audio at 8 kHz, spectra
        let mut aud: Vec<f32> = disc
            .chunks_exact(AUD_DECIM)
            .map(|c| c.iter().sum::<f32>() / AUD_DECIM as f32)
            .collect();
        let mean = if aud.is_empty() {
            0.0
        } else {
            aud.iter().map(|&v| f64::from(v)).sum::<f64>() / aud.len() as f64
        };
        for v in &mut aud {
            *v -= mean as f32;
        }
        let mut frames: Vec<Vec<f32>> = Vec::new();
        let mut buf = vec![Complex::<f32>::new(0.0, 0.0); FFT_N];
        let mut s = 0;
        while s + WIN <= aud.len() {
            buf.fill(Complex::new(0.0, 0.0));
            for i in 0..WIN {
                buf[i] = Complex::new(aud[s + i] * self.hann[i], 0.0);
            }
            self.fft.process(&mut buf);
            frames.push(buf[..=FFT_N / 2].iter().map(|c| c.norm_sqr()).collect());
            s += HOP;
        }
        let bin_hz = AUD_RATE / FFT_N as f64;
        let k0 = (LO_HZ / bin_hz).ceil() as usize;
        let k1 = (HI_HZ / bin_hz) as usize;
        let interp = |p: &dyn Fn(usize) -> f64, k: usize| -> f64 {
            let a = (p(k - 1) + 1e-30).ln();
            let b = (p(k) + 1e-30).ln();
            let c = (p(k + 1) + 1e-30).ln();
            let den = a - 2.0 * b + c;
            let off = if den != 0.0 { 0.5 * (a - c) / den } else { 0.0 };
            (k as f64 + off.clamp(-0.5, 0.5)) * bin_hz
        };
        // spectral lines of the average
        if frames.len() >= 4 {
            let mut avg = vec![0f64; FFT_N / 2 + 1];
            for f in &frames {
                for (a, &v) in avg.iter_mut().zip(f) {
                    *a += f64::from(v);
                }
            }
            let band: Vec<f32> = avg[k0..=k1].iter().map(|&v| v as f32).collect();
            let med = pct(&band, 0.5).max(1e-30);
            let mut pk: Vec<(f64, usize)> = Vec::new();
            for k in k0 + 3..=k1 - 3 {
                if (k - 3..=k + 3).all(|j| avg[j] <= avg[k])
                    && 10.0 * (avg[k] / med).log10() >= 12.0
                {
                    pk.push((avg[k], k));
                }
            }
            pk.sort_by(|a, b| b.0.total_cmp(&a.0).then(b.1.cmp(&a.1)));
            for &(v, k) in &pk {
                if tx.lines.len() >= 8 {
                    break;
                }
                let hz = interp(&|i| avg[i], k);
                if tx.lines.iter().any(|l| (l.0 - hz).abs() < 30.0) {
                    continue;
                }
                tx.lines.push((hz, 10.0 * (v / med).log10()));
            }
        }
        // steady tones frame by frame
        let mut ev: Vec<ToneEv> = Vec::new();
        {
            let hop_sec = HOP as f64 / AUD_RATE;
            let (mut run_hz, mut run_start, mut run_n, mut miss) = (0.0, 0.0, 0usize, 0);
            let close = |ev: &mut Vec<ToneEv>, run_hz: f64, run_start: f64, run_n: usize| {
                if run_n >= 3 {
                    ev.push(ToneEv {
                        hz: run_hz / run_n as f64,
                        start: run_start,
                        dur: run_n as f64 * hop_sec,
                    });
                }
            };
            for (fi, p) in frames.iter().enumerate() {
                let pf = |k: usize| f64::from(p[k]);
                let mut pk = k0;
                let mut tot = 0.0;
                for k in k0..=k1 {
                    tot += pf(k);
                    if p[k] > p[pk] {
                        pk = k;
                    }
                }
                let med = pct(&p[k0..=k1], 0.5).max(1e-30);
                let near: f64 = (pk.saturating_sub(3)..=(pk + 3).min(FFT_N / 2))
                    .map(pf)
                    .sum();
                let tone = tot > 0.0
                    && 10.0 * (pf(pk) / med).log10() >= 15.0
                    && near / tot >= 0.4
                    && pk > k0 + 1
                    && pk < k1 - 1;
                let hz = if tone { interp(&pf, pk) } else { 0.0 };
                if tone && (run_n == 0 || (hz - run_hz / run_n as f64).abs() < 14.0) {
                    if run_n == 0 {
                        run_start = start + fi as f64 * hop_sec;
                    }
                    run_hz += hz;
                    run_n += 1;
                    miss = 0;
                } else if run_n > 0 && !tone && miss < 1 {
                    miss += 1;
                } else {
                    close(&mut ev, run_hz, run_start, run_n);
                    (run_hz, run_n, miss) = (0.0, 0, 0);
                    if tone {
                        run_start = start + fi as f64 * hop_sec;
                        run_hz = hz;
                        run_n = 1;
                    }
                }
            }
            close(&mut ev, run_hz, run_start, run_n);
        }
        tx.tones = ev
            .iter()
            .map(|e| format!("{:.1} Hz {:.2} s", e.hz, e.dur))
            .collect::<Vec<_>>()
            .join("; ");
        tx.tone_count = ev.len();
        // a repeating audio pattern: the autocorrelation of the first 2 s, lags 10 - 400 ms
        {
            let n = aud.len().min((2.0 * AUD_RATE) as usize);
            let l0 = (0.010 * AUD_RATE) as usize;
            let l1 = (n / 2).min((0.400 * AUD_RATE) as usize);
            if n > 4 * l0 && l1 > l0 {
                let r0: f64 = aud[..n].iter().map(|&v| f64::from(v) * f64::from(v)).sum();
                let mut r = vec![0f64; l1 + 2];
                for (l, rl) in r.iter_mut().enumerate().take(l1 + 2).skip(l0 - 1) {
                    let acc: f64 = (0..n.saturating_sub(l))
                        .map(|i| f64::from(aud[i]) * f64::from(aud[i + l]))
                        .sum();
                    *rl = if r0 > 0.0 && n > l {
                        acc / r0 * n as f64 / (n - l) as f64
                    } else {
                        0.0
                    };
                }
                let is_max = |l: usize| r[l] >= r[l - 1] && r[l] >= r[l + 1];
                let gm = (l0..=l1)
                    .filter(|&l| is_max(l))
                    .map(|l| r[l])
                    .fold(0.0, f64::max);
                if gm >= 0.35
                    && let Some(l) = (l0..=l1).find(|&l| is_max(l) && r[l] >= 0.8 * gm)
                {
                    tx.period_ms = 1000.0 * l as f64 / AUD_RATE;
                    tx.period_strength = r[l];
                }
            }
        }
        // FSK: the whole transmission, then halves and quarters (a tone preamble may sit in front of the data)
        let n = disc.len();
        const PARTS: [(usize, usize); 7] = [(0, 1), (0, 2), (1, 2), (0, 4), (1, 4), (2, 4), (3, 4)];
        let mut fr = None;
        for &(a, dv) in &PARTS {
            let (lo, hi) = (n * a / dv, n * (a + 1) / dv);
            let r = slice_fsk(&disc[lo..hi], RATE);
            if r.found && r.bits.len() >= 64 {
                fr = Some((r, lo as f64 / RATE, (hi - lo) as f64 / RATE));
                break;
            }
        }
        for e in &ev {
            self.add_tone(e.hz, e.dur, e.start);
        }
        if let Some((r, fs, fd)) = fr {
            let mut b = Burst {
                ffsk: r.ffsk,
                tone_lo_hz: r.lo_hz,
                tone_hi_hz: r.hi_hz,
                baud: r.baud,
                nearest_std: nearest_standard_baud(r.baud),
                coherence: r.coherence,
                ..Default::default()
            };
            analyse_bits(&r.bits, &mut b);
            if b.best_run >= 2 {
                self.words_ok += b.valid_words as u64;
            }
            self.words_bad += b.total_words.saturating_sub(b.valid_words) as u64;
            tx.kind = if b.ffsk { "FFSK data" } else { "FSK data" };
            self.burst_rows.insert(
                0,
                vec![
                    format!("{:.2}", start + fs),
                    format!("{fd:.2}"),
                    if b.ffsk { "FFSK".into() } else { "FSK".into() },
                    format!("{:.1}", b.baud),
                    b.nearest_std.to_string(),
                    b.n_bits.to_string(),
                    format!("{}/{}", b.valid_words, b.total_words),
                    b.best_run.to_string(),
                    b.sync_count.to_string(),
                    b.bits_hex.chars().take(32).collect(),
                ],
            );
            self.burst_rows.truncate(ROWS_MAX);
            self.burst_total += 1;
            tx.burst = Some(b);
        } else if tx.tone_count >= 1 && (tx.lines.len() <= 2 || tx.tone_count >= 2) {
            tx.kind = "tone sequence";
        } else if tx.lines.len() >= 2 {
            tx.kind = if tx.period_ms > 0.0 {
                "repeating multi-tone audio"
            } else {
                "multi-tone audio"
            };
        } else {
            tx.kind = "other";
        }
        tx
    }
}
