// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Airband AM voice, 118-137 MHz (25 kHz and 8.33 kHz channels) and the military UHF air band 225-400 MHz (port of
// `core/src/airband/airband_rx.cpp` and `airband_gen.cpp`, with a simpler band watch than `airband_auto.cpp` /
// `airband_seen.cpp`).
//
// Every channel of the list (or found by the band watch) is mixed to 0 Hz and decimated to 48 kHz, filtered to its
// spacing (8.33 kHz: pass 3.4 kHz; 25 kHz: pass 5 kHz) and decimated to 16 kHz, and demodulated with a Costas-type
// synchronous AM loop that falls back to the envelope where it does not hold. The squelch runs every 128 samples on a
// 256-point spectrum: the carrier must stand `squelch` dB over the channel's noise floor (median of the pass band) and
// out of its neighbouring bins, twice in a row; it closes after the hang time. Open channels are mixed to 48 kHz audio
// 60 ms late, so the squelch has decided before a sample plays. Each transmission is one decode (channel, start, length,
// SNR, two carriers at once). The radio's tuning error is the median carrier offset of the open channels.

use super::*;

impl AirbandRx {
    pub(super) fn estimate_tune(&mut self) {
        let mut v: Vec<f64> = self
            .ch
            .iter()
            .filter(|c| c.active)
            .map(|c| c.car_hz)
            .collect();
        if v.is_empty() {
            return;
        }
        let m = median(&v);
        v.clear();
        // the channels' own loops follow a few hundred Hz; a larger common offset moves every channel's mixer
        if m.abs() > 300.0 && (self.tune_err + m).abs() < 12_000.0 {
            self.tune_err += 0.7 * m;
            let fs = -TWO_PI * self.tune_err / MID;
            let shift = 0.7 * m;
            let kb = (shift / (FC / BLOCK as f64)).round() as i32;
            for c in self.ch.iter_mut() {
                c.fine_step = fs;
                c.car_hz -= shift;
                // an open channel keeps its carrier where it moves to
                c.car_k -= kb;
                c.prev_k -= kb;
                c.pll_f -= TWO_PI * shift / FC;
            }
        }
    }

    /// The band watch: an averaged 4096-point spectrum of the whole input; a carrier on the 25 kHz or 8.33 kHz raster
    /// that stands out opens a channel.
    pub(super) fn watch(&mut self, x: C64) {
        if !self.auto {
            return;
        }
        if self.n_in < self.watch_next {
            return;
        }
        self.watch_buf.push(x);
        if self.watch_buf.len() < WATCH_N {
            return;
        }
        let mut a = std::mem::take(&mut self.watch_buf);
        for (i, v) in a.iter_mut().enumerate() {
            *v *= 0.5 - 0.5 * (TWO_PI * i as f64 / WATCH_N as f64).cos();
        }
        fft(&mut a);
        for (acc, v) in self.watch_acc.iter_mut().zip(a.iter()) {
            *acc += v.norm_sqr();
        }
        self.watch_n += 1;
        self.watch_next = self.n_in + (0.05 * RATE) as i64;
        if self.watch_n < 20 {
            return;
        }
        let acc = std::mem::replace(&mut self.watch_acc, vec![0.0; WATCH_N]);
        self.watch_n = 0;
        let bin = RATE / WATCH_N as f64;
        let usable = (0.45 * RATE - 25_000.0) / bin;
        let med = median(&acc).max(1e-30);
        let at = |k: i64| acc[k.rem_euclid(WATCH_N as i64) as usize];
        let mut found = Vec::new();
        for k in -(usable as i64)..=(usable as i64) {
            let p = at(k);
            if p < 30.0 * med || p < at(k - 1) || p < at(k + 1) || p < at(k - 2) || p < at(k + 2) {
                continue;
            }
            let side: f64 = (6..=14).map(|d| at(k - d) + at(k + d)).sum::<f64>() / 18.0;
            if p < 10.0 * side {
                continue;
            }
            let f = self.dial + k as f64 * bin - self.tune_err;
            if (k as f64 * bin).abs() < 2000.0 {
                continue; // the radio's DC spike
            }
            found.push((p, f));
        }
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, f) in found.into_iter().take(MAX_AUTO) {
            let f25 = (f / 25_000.0).round() * 25_000.0;
            let f8 = (f / CH833).round() * CH833;
            let (freq, is833) = if (f - f25).abs() < 1200.0 {
                (f25, false)
            } else if (f - f8).abs() < 700.0 {
                (f8, true)
            } else {
                continue;
            };
            let name = channel_name(freq, is833);
            if parse_channel(&name).is_none() {
                continue;
            }
            if self.ch.iter().any(|c| (c.cfg.freq - freq).abs() < 600.0) {
                continue;
            }
            if self.ch.iter().filter(|c| c.auto).count() >= MAX_AUTO {
                break;
            }
            self.add(
                ChannelCfg {
                    freq,
                    is833,
                    label: String::new(),
                },
                true,
            );
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "airband".into(),
            title: format!(
                "Airband around {:.3} MHz (tuning error {:+.0} Hz)",
                self.dial / 1e6,
                self.tune_err
            ),
            columns: [
                "Channel",
                "Label",
                "State",
                "SNR dB",
                "Transmissions",
                "Source",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .ch
                .iter()
                .map(|c| {
                    vec![
                        c.name(),
                        c.cfg.label.clone(),
                        if !c.in_band {
                            "outside the band".into()
                        } else if c.active {
                            "open".into()
                        } else {
                            "closed".into()
                        },
                        format!("{:.0}", c.snr),
                        c.tx.to_string(),
                        if c.auto {
                            "band watch".into()
                        } else {
                            "list".into()
                        },
                    ]
                })
                .collect(),
        }
    }
}
