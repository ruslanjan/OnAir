// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tone signalling decoders on FM, SSB or AM voice channels (port of `core/src/tones/tones_rx.cpp`, `tones_proto.cpp`,
// `tones_gen.cpp` and `core/src/selcal/selcal_rx.cpp`): CTCSS (50 tones, the measured frequency), DCS (23 bit Golay word,
// all rotations, normal and inverted), DTMF keys, five-tone sequential calls (ZVEI1, ZVEI2, CCIR, EEA, EIA, DZVEI),
// aviation SELCAL pairs and two-tone pages, with a squelch gate that opens the audio for a chosen tone or code.
// Written from public descriptions of each system (EIA / TIA-603 tone lists, the Golay (23,12) DCS word, ZVEI / EEA / EIA
// tone plans, ARINC 714).
//
// The front end makes 8 kHz audio in Hz of FM deviation (5 kHz is 0 dB): FM discriminator, or the upper / lower sideband
// (300 - 3000 Hz) or the AM envelope with an AGC to the same level. The detectors run on hops of the audio: CTCSS on a
// 1 s Hann window of the 300 Hz low-passed audio at 1 kHz every 0.1 s, DCS by slicing 69 bits (three words) at 134.4 bit/s
// and voting, DTMF on 205-sample Goertzel windows every 10 ms, five-tone on 16 ms windows every 8 ms with a two-hop
// confirmation, SELCAL on 100 ms Hann windows every 50 ms (a pair of two tones held for 0.55 s or more, two different
// pairs less than 0.8 s apart make the code), two-tone pages from the strongest pure tone of a 512-point FFT.

use super::*;

impl TonesRx {
    // ---- long tones: the strongest pure tone and two-tone pages
    pub(super) fn long_hop(&mut self) {
        if self.n8 < LONG_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, LONG_N, &mut win);
        let mut a: Vec<C64> = win
            .iter()
            .zip(&self.hann512)
            .map(|(&v, &h)| C64::new(v as f64 * h, 0.0))
            .collect();
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        fft(&mut a);
        let pw: Vec<f64> = a[..LONG_N / 2].iter().map(|v| v.norm_sqr()).collect();
        let total: f64 = pw[8..].iter().sum();
        let loud = e / LONG_N as f64 >= 400.0;
        let mut pk = 20;
        for k in 21..225 {
            if pw[k] > pw[pk] {
                pk = k;
            }
        }
        let p3 = pw[pk - 1] + pw[pk] + pw[pk + 1];
        let mut f = 0.0;
        let pure = loud && total > 0.0 && p3 / total >= 0.5 && self.now() > self.dtmf_other_until;
        if pure {
            let (l0, l1, l2) = (
                (pw[pk - 1] + 1e-30).ln(),
                (pw[pk] + 1e-30).ln(),
                (pw[pk + 1] + 1e-30).ln(),
            );
            let den = l0 - 2.0 * l1 + l2;
            let d = if den < -1e-9 {
                0.5 * (l0 - l2) / den
            } else {
                0.0
            };
            f = (pk as f64 + d.clamp(-0.5, 0.5)) * K_RATE / LONG_N as f64;
            self.tone_hz = f;
            self.tone_db =
                db(16.0 * (p3 / 1.125) / ((LONG_N * LONG_N) as f64 * K_FULL * K_FULL)) as f32;
        } else {
            self.tone_hz = 0.0;
            self.tone_db = -200.0;
        }
        let hop_sec = LONG_HOP as f64 / K_RATE;
        let tnow = self.now();
        let tol = |x: f64| 0.015 * x + 6.0;
        if pure && self.lt_f > 0.0 && (f - self.lt_f).abs() <= tol(self.lt_f) {
            self.lt_f += (f - self.lt_f) / (self.lt_run + 1).min(8) as f64;
            self.lt_run += 1;
            self.lt_gone = 0;
            self.lt_pend_run = 0;
        } else if pure {
            if self.lt_pend_run > 0 && (f - self.lt_pend_f).abs() <= tol(self.lt_pend_f) {
                self.lt_pend_run += 1;
            } else {
                self.lt_pend_f = f;
                self.lt_pend_run = 1;
            }
            if self.lt_f <= 0.0 || self.lt_pend_run >= 2 {
                if self.lt_f > 0.0 {
                    self.end_long(tnow - hop_sec * self.lt_pend_run as f64);
                }
                self.lt_f = f;
                self.lt_run = self.lt_pend_run;
                self.lt_start = tnow - hop_sec * self.lt_pend_run as f64;
                self.lt_pend_run = 0;
                self.lt_emitted = false;
                self.lt_gone = 0;
            }
        } else {
            self.lt_pend_run = 0;
            if self.lt_f > 0.0 {
                self.lt_gone += 1;
                if self.lt_gone >= 2 {
                    self.end_long(tnow - hop_sec * 2.0);
                }
            }
        }
        if self.lt_f > 0.0 && self.lt_run >= 3 {
            let dur = tnow - self.lt_start;
            let l = self.lt_last;
            if !self.lt_emitted
                && dur >= 0.8
                && l.f > 0.0
                && self.lt_start - l.end < 0.3
                && (0.25..=2.0).contains(&l.dur)
                && (l.f - self.lt_f).abs() > 0.04 * self.lt_f
            {
                self.lt_emitted = true;
                let d = Decode::new(
                    self.id(),
                    format!("Two-tone page {:.1} + {:.1} Hz", l.f, self.lt_f),
                )
                .field("kind", "2-tone")
                .field("tone_a_hz", format!("{:.1}", l.f))
                .field("tone_b_hz", format!("{:.1}", self.lt_f))
                .field("tone_a_s", format!("{:.1}", l.dur));
                self.event(d);
            }
        }
    }

    pub(super) fn end_long(&mut self, end: f64) {
        if self.lt_f > 0.0 && self.lt_run >= 3 {
            self.lt_last = LSeg {
                f: self.lt_f,
                dur: (end - self.lt_start).max(0.0),
                end,
            };
        } else if self.lt_f > 0.0 {
            self.lt_last = LSeg {
                f: 0.0,
                dur: 0.0,
                end: -1e9,
            };
        }
        if self.lt_emitted {
            self.lt_last = LSeg {
                f: 0.0,
                dur: 0.0,
                end: -1e9,
            };
        }
        self.lt_emitted = false;
        self.lt_f = 0.0;
        self.lt_run = 0;
        self.lt_gone = 0;
    }

    pub(super) fn process8(&mut self, x: f32, out_text: &mut String) {
        self.sumsq += (x as f64) * (x as f64);
        self.cntsq += 1;
        self.ring[(self.n8 as usize) & (RING - 1)] = x;
        self.n8 += 1;
        let y = self.lp2.run(self.lp1.run(x as f64)) as f32;
        self.decim_cnt += 1;
        if self.decim_cnt == 8 {
            self.decim_cnt = 0;
            self.ring1k[(self.n1k as usize) & (RING1K - 1)] = y;
            self.n1k += 1;
            if !self.selcal_only && self.n1k % DCS_HOP == 0 {
                self.dcs_hop();
            }
            if !self.selcal_only && self.n1k % CTCSS_HOP == 0 {
                self.ctcss_hop();
            }
        }
        if !self.selcal_only && self.n8 % DTMF_HOP == 0 {
            self.dtmf_hop(out_text);
        }
        if !self.selcal_only && self.n8 % SEQ_HOP == 0 {
            self.seq_hop();
        }
        if self.n8 % SEL_HOP == 0 {
            self.selcal_hop();
        }
        if !self.selcal_only && self.n8 % LONG_HOP == 0 {
            self.long_hop();
        }
        if self.cntsq >= 2000 {
            self.audio_db = db(self.sumsq / self.cntsq as f64 / (K_FULL * K_FULL)) as f32;
            self.sumsq = 0.0;
            self.cntsq = 0;
        }
        if self.listen {
            let target = if self.gate_open || self.selcal_only {
                1.0
            } else {
                0.0
            };
            self.gate_gain += (target - self.gate_gain) * 0.01;
            let v = self.hp_listen.run(x as f64 / K_FULL) as f32 * self.gate_gain;
            self.aud.push(v);
        }
    }

    pub(super) fn table(&self) -> TableOut {
        let mut rows = vec![vec![
            "Demodulator".to_string(),
            self.eff_demod().name().to_string(),
        ]];
        if !self.selcal_only {
            rows.push(vec![
                "CTCSS".into(),
                match self.ctcss {
                    Some(i) => format!(
                        "{:.1} Hz (measured {:.2} Hz, {:.1} dB)",
                        CTCSS[i], self.ctcss_hz, self.ctcss_db
                    ),
                    None => "-".into(),
                },
            ]);
            rows.push(vec![
                "DCS".into(),
                self.dcs
                    .as_ref()
                    .map_or("-".into(), |d| dcs_name(d.code, d.inverted)),
            ]);
            rows.push(vec!["DTMF".into(), self.dtmf_string.clone()]);
            rows.push(vec![
                "Strongest tone".into(),
                if self.tone_hz > 0.0 {
                    format!("{:.1} Hz, {:.1} dB", self.tone_hz, self.tone_db)
                } else {
                    "-".into()
                },
            ]);
            rows.push(vec![
                "Gate".into(),
                format!(
                    "{} ({})",
                    GATE_NAMES[self.gate as usize],
                    if self.gate_open { "open" } else { "closed" }
                ),
            ]);
        }
        rows.push(vec!["Audio".into(), format!("{:.1} dB", self.audio_db)]);
        for h in self.history.iter().rev().take(20) {
            rows.push(vec!["Heard".into(), h.clone()]);
        }
        TableOut {
            key: self.id().as_str().into(),
            title: if self.selcal_only {
                "SELCAL".into()
            } else {
                "Tone decoders".into()
            },
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}
