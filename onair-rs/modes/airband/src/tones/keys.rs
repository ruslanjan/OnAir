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
    // ---- DTMF
    pub(super) fn dtmf_hop(&mut self, out_text: &mut String) {
        if self.n8 < DTMF_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, DTMF_N, &mut win);
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        let mut cand = None;
        if e / DTMF_N as f64 >= 900.0 {
            let nf = 2.0 / DTMF_N as f64;
            let pr: Vec<f64> = DTMF_ROWS
                .iter()
                .map(|&f| nf * goertzel(&win, f, K_RATE) / e)
                .collect();
            let pc: Vec<f64> = DTMF_COLS
                .iter()
                .map(|&f| nf * goertzel(&win, f, K_RATE) / e)
                .collect();
            let br = (0..4).fold(0, |b, i| if pr[i] > pr[b] { i } else { b });
            let bc = (0..4).fold(0, |b, i| if pc[i] > pc[b] { i } else { b });
            let sr = (0..4)
                .filter(|&i| i != br)
                .map(|i| pr[i])
                .fold(0.0, f64::max);
            let sc = (0..4)
                .filter(|&i| i != bc)
                .map(|i| pc[i])
                .fold(0.0, f64::max);
            let twist = pc[bc] / pr[br].max(1e-12);
            if pr[br] + pc[bc] >= 0.6
                && pr[br] >= 0.12
                && pc[bc] >= 0.12
                && pr[br] >= 4.0 * sr
                && pc[bc] >= 4.0 * sc
                && twist > 0.12
                && twist < 8.0
            {
                cand = Some(br * 4 + bc);
            }
        }
        if let Some(c) = cand {
            self.dtmf_other_until = self.now() + 0.15;
            self.dtmf_gone = 0;
            if Some(c) == self.dtmf_cand {
                self.dtmf_run += 1;
            } else {
                self.dtmf_cand = Some(c);
                self.dtmf_run = 1;
                self.dtmf_done = false;
            }
            if self.dtmf_run >= 3 && !self.dtmf_done {
                self.dtmf_done = true;
                let key = DTMF_KEYS[c];
                if self.dtmf_string.len() < 64 {
                    self.dtmf_string.push(key);
                }
                out_text.push(key);
                self.dtmf_last = self.now();
            }
        } else {
            if self.dtmf_cand.is_some() {
                self.dtmf_gone += 1;
                if self.dtmf_gone >= 2 {
                    self.dtmf_cand = None;
                    self.dtmf_run = 0;
                    self.dtmf_done = false;
                }
            }
            if !self.dtmf_string.is_empty() && self.now() - self.dtmf_last > 2.5 {
                let s = std::mem::take(&mut self.dtmf_string);
                out_text.push('\n');
                let d = Decode::new(self.id(), format!("DTMF {s}"))
                    .field("kind", "DTMF")
                    .field("keys", &s);
                self.event(d);
            }
        }
    }

    // ---- five-tone sequential
    pub(super) fn seq_hop(&mut self) {
        if self.n8 < SEQ_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, SEQ_N, &mut win);
        let mean = win.iter().map(|&v| v as f64).sum::<f64>() / SEQ_N as f64;
        for v in win.iter_mut() {
            *v -= mean as f32;
        }
        let e: f64 = win.iter().map(|&v| (v as f64) * (v as f64)).sum();
        let mut cand = None;
        if self.now() > self.dtmf_other_until && e / SEQ_N as f64 >= 900.0 {
            let nf = 2.0 / SEQ_N as f64;
            let mut bp = 0.0;
            for (i, &f) in self.pool.iter().enumerate() {
                let q = nf * goertzel(&win, f, K_RATE) / e;
                if q > bp {
                    bp = q;
                    cand = Some(i);
                }
            }
            if bp < 0.55 {
                cand = None;
            }
        }
        if cand == self.sq_cur {
            self.sq_run += 1;
            self.sq_pend = None;
            self.sq_pend_run = 0;
        } else if self.sq_pend == Some(cand) {
            self.sq_pend_run += 1;
            if self.sq_pend_run >= 2 {
                if let Some(cur) = self.sq_cur
                    && (2..=40).contains(&self.sq_run)
                {
                    self.segs.push(Seg {
                        pool: cur,
                        dwell_ms: self.sq_run * 1000 * SEQ_HOP / K_RATE as i64 + 8,
                    });
                }
                self.sq_cur = cand;
                self.sq_run = self.sq_pend_run;
                self.sq_pend = None;
                self.sq_pend_run = 0;
                self.sq_silent = 0;
            }
        } else {
            self.sq_pend = Some(cand);
            self.sq_pend_run = 1;
        }
        if self.sq_run > 40 {
            self.segs.clear();
        }
        if self.sq_cur.is_none() {
            self.sq_silent += 1;
        } else {
            self.sq_silent = 0;
        }
        if !self.segs.is_empty()
            && self.sq_cur.is_none()
            && self.sq_silent * SEQ_HOP * 1000 / K_RATE as i64 > 160
        {
            self.close_seq();
        } else if self.segs.len() > 12 {
            self.segs.clear();
        }
    }

    pub(super) fn close_seq(&mut self) {
        let s = std::mem::take(&mut self.segs);
        if s.len() < 3 {
            return;
        }
        let mut dw: Vec<i64> = s.iter().map(|g| g.dwell_ms).collect();
        dw.sort();
        let med = dw[dw.len() / 2];
        let mut c: Vec<(usize, String, String)> = Vec::new();
        for (si, st) in SEQ_SETS.iter().enumerate() {
            let (mut d, mut raw, mut prev) = (String::new(), String::new(), '?');
            let mut all = true;
            for g in &s {
                let f = self.pool[g.pool];
                let mut sym = None;
                for k in 0..10 {
                    if (st.digit[k] - f).abs() < 0.5 {
                        sym = Some(k);
                    }
                }
                if (st.rep - f).abs() < 0.5 {
                    sym = Some(10);
                }
                match sym {
                    None => {
                        all = false;
                        break;
                    }
                    Some(10) => {
                        d.push(prev);
                        raw.push('E');
                    }
                    Some(k) => {
                        prev = (b'0' + k as u8) as char;
                        d.push(prev);
                        raw.push(prev);
                    }
                }
            }
            if all {
                c.push((si, d, raw));
            }
        }
        if c.is_empty() {
            return;
        }
        let score = |k: usize| {
            (med as f64 - SEQ_SETS[k].tone_ms).abs() + if k == 0 { 0.0 } else { 0.01 * k as f64 }
        };
        c.sort_by(|a, b| score(a.0).total_cmp(&score(b.0)));
        let also: Vec<&str> = c[1..].iter().map(|x| SEQ_SETS[x.0].name).collect();
        let st = &SEQ_SETS[c[0].0];
        let mut d = Decode::new(self.id(), format!("{} {}", st.name, c[0].1))
            .field("kind", "Selcall")
            .field("standard", st.name)
            .field("digits", &c[0].1)
            .field("tones", s.len())
            .field("tone_ms", med);
        if c[0].2 != c[0].1 {
            d = d.field("sent_as", &c[0].2);
        }
        if !also.is_empty() {
            d = d.field("also_fits", also.join(", "));
        }
        self.event(d);
    }

    // ---- SELCAL
    pub(super) fn selcal_hop(&mut self) {
        if self.n8 < SEL_N as i64 {
            return;
        }
        let mut win = Vec::new();
        Self::tail(&self.ring, self.n8, SEL_N, &mut win);
        let mut ew = 0.0;
        let tmp: Vec<f32> = win
            .iter()
            .zip(&self.hann800)
            .map(|(&v, &h)| {
                let t = (v as f64 * h) as f32;
                ew += (t as f64) * (t as f64);
                t
            })
            .collect();
        let mut pair = None;
        if self.now() > self.dtmf_other_until && ew / SEL_N as f64 >= 144.0 {
            let nf = 3.0 / SEL_N as f64;
            let dm = self.eff_demod();
            let max_shift = if dm == Demod::Usb || dm == Demod::Lsb {
                25
            } else {
                0
            };
            let mut f = [0f64; 16];
            let mut best_top = -1.0;
            let mut d = -max_shift;
            while d <= max_shift {
                let mut g = [0f64; 16];
                let (mut t1, mut t2) = (0.0, 0.0);
                for k in 0..16 {
                    g[k] = nf * goertzel(&tmp, SELCAL_HZ[k] + d as f64, K_RATE) / ew;
                    if g[k] > t1 {
                        t2 = t1;
                        t1 = g[k];
                    } else if g[k] > t2 {
                        t2 = g[k];
                    }
                }
                if t1 + t2 > best_top {
                    best_top = t1 + t2;
                    f = g;
                }
                d += 5;
            }
            let i1 = (0..16).fold(0, |b, k| if f[k] > f[b] { k } else { b });
            let mut i2 = if i1 == 0 { 1 } else { 0 };
            for k in 0..16 {
                if k != i1 && f[k] > f[i2] {
                    i2 = k;
                }
            }
            let third = (0..16)
                .filter(|&k| k != i1 && k != i2)
                .map(|k| f[k])
                .fold(0.0, f64::max);
            if f[i1] + f[i2] >= 0.65
                && f[i2] >= 0.15
                && f[i2] >= 0.2 * f[i1]
                && third <= 0.25 * f[i2]
            {
                pair = Some(i1.min(i2) * 16 + i1.max(i2));
            }
        }
        if pair == self.sl_cur {
            self.sl_run += 1;
            self.sl_pend = None;
            self.sl_pend_run = 0;
        } else if self.sl_pend == Some(pair) {
            self.sl_pend_run += 1;
            if self.sl_pend_run >= 2 {
                if let Some(cur) = self.sl_cur
                    && self.sl_run >= 11
                {
                    let p: String = [
                        SELCAL_LETTERS[cur / 16] as char,
                        SELCAL_LETTERS[cur % 16] as char,
                    ]
                    .iter()
                    .collect();
                    let end = self.now() - 0.1;
                    if !self.sl_first.is_empty()
                        && end - self.sl_run as f64 * 0.05 - self.sl_first_end < 0.8
                        && p != self.sl_first
                    {
                        let code = format!("{}-{}", self.sl_first, p);
                        self.selcal_event(&code);
                        self.sl_first.clear();
                    } else {
                        self.sl_first = p;
                        self.sl_first_end = end;
                    }
                }
                self.sl_cur = pair;
                self.sl_run = self.sl_pend_run;
                self.sl_pend = None;
                self.sl_pend_run = 0;
            }
        } else {
            self.sl_pend = Some(pair);
            self.sl_pend_run = 1;
        }
        if !self.sl_first.is_empty() && self.now() - self.sl_first_end > 3.0 {
            self.sl_first.clear();
        }
    }

    pub(super) fn selcal_event(&mut self, code: &str) {
        let hz = selcal_code_tones(code).unwrap_or_default();
        let ac = self
            .aircraft
            .iter()
            .find(|a| a.0 == code)
            .map(|a| a.1.clone());
        let mut d = Decode::new(
            self.id(),
            match &ac {
                Some(a) => format!("SELCAL {code} ({a})"),
                None => format!("SELCAL {code}"),
            },
        )
        .field("kind", "SELCAL")
        .field("code", code)
        .field(
            "tones_hz",
            format!("{:.1} / {:.1} / {:.1} / {:.1}", hz[0], hz[1], hz[2], hz[3]),
        )
        .field("level_db", format!("{:.1}", self.audio_db));
        if self.dial > 0.0 {
            d = d.field("dial_khz", format!("{:.1}", self.dial / 1e3));
        }
        if let Some(a) = ac {
            d = d.field("aircraft", a);
        }
        self.event(d);
    }
}
