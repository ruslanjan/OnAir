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
    // ---- CTCSS
    pub(super) fn ctcss_hop(&mut self) {
        if self.n1k < CTCSS_WIN as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring1k, self.n1k, CTCSS_WIN, &mut win);
        let mean = win.iter().map(|&v| v as f64).sum::<f64>() / CTCSS_WIN as f64;
        let mut ew = 0.0;
        let tmp: Vec<f32> = win
            .iter()
            .zip(&self.hann1000)
            .map(|(&v, &h)| {
                let t = ((v as f64 - mean) * h) as f32;
                ew += (t as f64) * (t as f64);
                t
            })
            .collect();
        let nf = 3.0 / CTCSS_WIN as f64;
        let p: Vec<f64> = CTCSS.iter().map(|&f| goertzel(&tmp, f, 1000.0)).collect();
        let mut top = 0;
        for k in 0..50 {
            if p[k] > p[top] {
                top = k;
            }
        }
        let second = (0..50)
            .filter(|&k| (CTCSS[k] - CTCSS[top]).abs() > 4.5)
            .map(|k| p[k])
            .fold(0.0, f64::max);
        let amp = 4.0 * p[top].sqrt() / CTCSS_WIN as f64;
        let good = self.dcs.is_none()
            && ew > 0.0
            && nf * p[top] / ew >= 0.12
            && p[top] >= 3.0 * second
            && amp >= 25.0;
        let cand = if good { Some(top) } else { None };
        if let Some(cur) = self.ctcss {
            if cand == Some(cur) {
                self.c_miss = 0;
            } else {
                self.c_miss += 1;
                if self.c_miss >= 8 || self.dcs.is_some() {
                    self.unlock_ctcss();
                }
            }
        } else if let Some(c) = cand {
            if Some(c) == self.c_pend {
                self.c_pend_run += 1;
            } else {
                self.c_pend = Some(c);
                self.c_pend_run = 1;
            }
            if self.c_pend_run >= 4 {
                self.lock_ctcss(c, &tmp, amp);
            }
        } else {
            self.c_pend = None;
            self.c_pend_run = 0;
        }
        if let Some(cur) = self.ctcss
            && cand == Some(cur)
        {
            self.measure_ctcss(cur, &tmp, amp);
        }
        self.update_gate();
    }

    pub(super) fn measure_ctcss(&mut self, idx: usize, tmp: &[f32], amp: f64) {
        let (mut bf, mut bp) = (CTCSS[idx], -1.0);
        let mut f = CTCSS[idx] - 3.0;
        while f <= CTCSS[idx] + 3.001 {
            let q = goertzel(tmp, f, 1000.0);
            if q > bp {
                bp = q;
                bf = f;
            }
            f += 0.25;
        }
        self.ctcss_hz = bf;
        self.ctcss_db = db(amp * amp / (K_FULL * K_FULL)) as f32;
    }

    pub(super) fn lock_ctcss(&mut self, idx: usize, tmp: &[f32], amp: f64) {
        self.ctcss = Some(idx);
        self.c_miss = 0;
        self.c_pend = None;
        self.c_pend_run = 0;
        self.measure_ctcss(idx, tmp, amp);
        let d = Decode::new(self.id(), format!("CTCSS {:.1} Hz", CTCSS[idx]))
            .field("kind", "CTCSS")
            .field("tone_hz", format!("{:.1}", CTCSS[idx]))
            .field("measured_hz", format!("{:.2}", self.ctcss_hz))
            .field("level_db", format!("{:.1}", self.ctcss_db))
            .field(
                "list",
                if ctcss_extended(idx) {
                    "extended tone"
                } else {
                    "standard tone"
                },
            );
        self.event(d);
    }

    pub(super) fn unlock_ctcss(&mut self) {
        self.ctcss = None;
        self.ctcss_hz = 0.0;
        self.ctcss_db = -200.0;
        self.c_miss = 0;
    }

    // ---- DCS
    pub(super) fn dcs_hop(&mut self) {
        const N: usize = 600;
        if self.n1k < N as i64 || self.ctcss.is_some() {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring1k, self.n1k, N, &mut win);
        let mut s = win.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let lo = s[..60].iter().map(|&v| v as f64).sum::<f64>() / 60.0;
        let hi = s[N - 60..].iter().map(|&v| v as f64).sum::<f64>() / 60.0;
        let swing = hi - lo;
        let thr = 0.5 * (lo + hi);
        let mut best: Option<DcsHit> = None;
        let mut best_dist = 99;
        if swing >= 80.0 {
            let mut ph = 0.0;
            while ph < DCS_SPS {
                let mut b = [0u8; DCS_BITS];
                let mut in_range = true;
                for k in 0..DCS_BITS {
                    let pos = (N - 1) as f64 - (DCS_BITS as f64 - 0.5 - k as f64) * DCS_SPS - ph;
                    if pos < 0.0 {
                        in_range = false;
                        break;
                    }
                    let i0 = pos as usize;
                    let fr = pos - i0 as f64;
                    let v = win[i0] as f64 * (1.0 - fr) + win[(i0 + 1).min(N - 1)] as f64 * fr;
                    b[k] = u8::from(v > thr);
                }
                ph += 0.62;
                if !in_range {
                    continue;
                }
                let mut w = [0u32; 3];
                for r in 0..3 {
                    for j in 0..23 {
                        w[r] |= (b[r * 23 + j] as u32) << j;
                    }
                }
                let mut m = 0u32;
                for j in 0..23 {
                    if ((w[0] >> j) & 1) + ((w[1] >> j) & 1) + ((w[2] >> j) & 1) >= 2 {
                        m |= 1 << j;
                    }
                }
                let (mut dist, mut near) = (0, 0);
                for r in 0..3 {
                    let d = (w[r] ^ m).count_ones();
                    dist += d;
                    if d <= 1 {
                        near += 1;
                    }
                }
                if near < 2 || dist > 3 {
                    continue;
                }
                if let Some(h) = dcs_decode(m)
                    && dist < best_dist
                {
                    best = Some(h);
                    best_dist = dist;
                }
            }
        }
        if let Some(h) = best {
            self.d_last_hit = self.n1k;
            if self.d_pend == Some((h.code, h.inverted)) {
                self.d_pend_run += 1;
            } else {
                self.d_pend = Some((h.code, h.inverted));
                self.d_pend_run = 1;
            }
            let same = self
                .dcs
                .as_ref()
                .is_some_and(|d| d.code == h.code && d.inverted == h.inverted);
            if self.d_pend_run >= 2 && !same {
                self.lock_dcs(h);
            }
        } else if self.dcs.is_some() && self.n1k - self.d_last_hit > 1500 {
            self.dcs = None;
            self.d_pend = None;
            self.d_pend_run = 0;
        } else if self.dcs.is_none() && self.n1k - self.d_last_hit > 1000 {
            self.d_pend = None;
            self.d_pend_run = 0;
        }
        self.update_gate();
    }

    pub(super) fn lock_dcs(&mut self, h: DcsHit) {
        let name = dcs_name(h.code, h.inverted);
        let mut d = Decode::new(self.id(), format!("DCS {name}"))
            .field("kind", "DCS")
            .field("code", &name)
            .field(
                "list",
                if h.standard {
                    "standard code"
                } else {
                    "not in the usual list of 83 codes"
                },
            );
        if let Some((c, i)) = h.alias {
            d = d.field("also_reads_as", dcs_name(c, i));
        }
        self.dcs = Some(h);
        if self.ctcss.is_some() {
            self.unlock_ctcss();
        }
        self.event(d);
    }
}
