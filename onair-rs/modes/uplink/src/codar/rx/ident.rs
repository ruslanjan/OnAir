// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CODAR / HF ocean radar monitor (C++ `codar_rx.cpp`): receive only, broadcast radar sweeps.
//
// Detector: a Hann FFT of about 1 ms (N = rate / 1000 rounded up to a power of two, 512 .. 8192) every N/2 samples.
// Each bin is compared with a slow per-bin noise floor; the strongest narrow peaks of a frame are linked from frame
// to frame into tracks. A track that ends is fitted with a line: its slope is the sweep rate (and direction), its
// extent the sweep width and its centre the sweep centre. Tracks that are not linear, too narrow, too slow or wider
// than 500 kHz are not counted (carriers, ionosondes). Sweeps with the same centre and width are one station; the
// interval between their starts is the repetition.
// ID: the power inside a station's sweep width is followed over time; on / off runs go through the CW timing decoder
// and a word of 4 or more characters seen at least twice is reported, always labelled unverified.

use super::*;

impl CodarRx {
    pub(super) fn heard(&mut self, s: &Station) {
        let what = format!(
            "radar {} heard: {} kHz sweeps, {}, {}",
            s.id,
            s.bw_khz.round(),
            if s.dir > 0 { "rising" } else { "falling" },
            if s.centre_mhz > 0.0 {
                format!("{:.3} MHz", s.centre_mhz)
            } else {
                format!("{:+.1} kHz", s.offset_khz)
            }
        );
        self.out_log
            .push_str(&format!("{:.2} {what}\n", self.sig_sec()));
        let mut d = Decode::new(super::super::ID, what)
            .field("station", s.id)
            .field("offset_khz", format!("{:.1}", s.offset_khz))
            .field("sweep_khz", format!("{:.1}", s.bw_khz))
            .field("rate_khz_s", format!("{:.1}", s.rate_khz_s))
            .field("direction", if s.dir > 0 { "up" } else { "down" })
            .field("snr_db", format!("{:.1}", s.snr_db))
            .field("hint", &s.hint);
        if s.centre_mhz > 0.0 {
            d = d
                .field("centre_mhz", format!("{:.4}", s.centre_mhz))
                .field("band", &s.band);
        }
        self.out_decodes.push(d);
    }

    // ---- the keyed energy of each radar's sweep width
    pub(super) fn envelope(&mut self, t: f64) {
        let mut done = 0;
        let sig = self.sig_sec();
        let ch = self.centre_hz;
        let n2 = (self.n / 2) as f64;
        for si in 0..self.st.len() {
            let s = &self.st[si];
            if s.s.sweeps < 2 || (sig - s.s.last_sec > 600.0 && s.env.is_empty()) {
                continue;
            }
            done += 1;
            if done > 16 {
                break;
            }
            let c = if ch > 0.0 { s.abs_hz - ch } else { s.off_hz };
            let half = 0.5 * s.s.bw_khz * 1e3 + 2e3;
            let a = ((c - half) / self.bin_hz + n2).floor().max(self.jlo as f64);
            let b = ((c + half) / self.bin_hz + n2).ceil().min(self.jhi as f64);
            if !(b > a) {
                continue;
            }
            let (a, b) = (a as usize, b as usize);
            let sp: f64 = self.p[a..=b].iter().sum();
            let fl: f64 = self.floor_p[a..=b].iter().sum();
            let s = &mut self.st[si];
            s.env_acc += sp / fl.max(1e-30);
            s.env_n += 1;
            if t >= s.env_next {
                if s.env_n > 0 {
                    s.env
                        .push_back((10.0 * (s.env_acc / s.env_n as f64).max(1e-6).log10()) as f32);
                    if s.env.len() > ENV_MAX {
                        s.env.pop_front();
                    }
                }
                s.env_acc = 0.0;
                s.env_n = 0;
                s.env_next = t + ENV_STEP;
                if s.env.len() > 2400 && t >= s.next_id {
                    s.next_id = t + ID_EVERY;
                    self.try_id(si);
                }
            }
        }
    }

    pub(super) fn try_id(&mut self, si: usize) {
        let s = &self.st[si];
        let n = s.env.len().min((ID_WINDOW / ENV_STEP) as usize);
        let v: Vec<f32> = s.env.iter().skip(s.env.len() - n).copied().collect();
        if v.is_empty() {
            return;
        }
        let (lo, hi) = (pct(&v, 0.10), pct(&v, 0.90));
        if hi - lo < 2.5 {
            return;
        }
        let on = lo + 0.6 * (hi - lo);
        let off = lo + 0.4 * (hi - lo);
        let step_ms = ENV_STEP * 1000.0;
        let mut runs: Vec<(bool, f64)> = Vec::new();
        let mut key = v[0] > on;
        for &x in &v {
            if !key && x > on {
                key = true;
            } else if key && x < off {
                key = false;
            }
            match runs.last_mut() {
                Some(r) if r.0 == key => r.1 += step_ms,
                _ => runs.push((key, step_ms)),
            }
        }
        // specks shorter than 3 points join their neighbours
        let mut i = 1;
        while i + 1 < runs.len() {
            if runs[i].1 < 3.0 * step_ms {
                runs[i - 1].1 += runs[i].1 + runs[i + 1].1;
                runs.drain(i..i + 2);
            } else {
                i += 1;
            }
        }
        if runs.len() < 2 {
            return;
        }
        // the runs between long silences (0.9 s and more) are decoded one by one: a sweep train is not keying
        let mut cuts = vec![1usize];
        for i in 1..runs.len() - 1 {
            if !runs[i].0 && runs[i].1 >= 900.0 {
                cuts.push(i + 1);
            }
        }
        cuts.push(runs.len() - 1);
        let mut text = String::new();
        let mut wpm = 0.0;
        for c in cuts.windows(2) {
            if c[1] < c[0] || c[1] - c[0] < 12 {
                continue;
            }
            let mut tm = Timing::default();
            for r in &runs[c[0]..c[1]] {
                if r.0 {
                    tm.mark(r.1);
                } else if r.1 < 900.0 {
                    tm.space(r.1);
                }
            }
            tm.idle(2000.0);
            let tx = tm.take();
            if !tm.locked() || tm.dot_ms() < 30.0 || tm.dot_ms() > 300.0 {
                continue;
            }
            text.push_str(&tx);
            text.push(' ');
            wpm = tm.wpm();
        }
        let s = &mut self.st[si];
        for w in text.split(' ') {
            if w.len() < 4 || w.len() > 10 || !w.chars().all(|c| c.is_ascii_alphanumeric()) {
                continue;
            }
            let mut dist: Vec<char> = w.chars().collect();
            dist.sort_unstable();
            dist.dedup();
            if dist.len() < 3 {
                continue;
            }
            if s.id_word == w {
                s.s.id_seen += 1;
            } else {
                s.id_word = w.to_owned();
                s.s.id_seen = 1;
            }
            if s.s.id_seen >= 2 {
                let new = s.s.callsign != w;
                s.s.callsign = w.to_owned();
                s.s.id_wpm = wpm;
                if new {
                    let st = s.s.clone();
                    let line = format!("radar {} ID {} (unverified)", st.id, st.callsign);
                    self.out_log
                        .push_str(&format!("{:.2} {line}\n", self.sig_sec()));
                    self.out_decodes.push(
                        Decode::new(super::super::ID, line)
                            .field("station", st.id)
                            .field("callsign", &st.callsign)
                            .field("verified", "no")
                            .field("wpm", format!("{wpm:.0}"))
                            .field("sweep_khz", format!("{:.1}", st.bw_khz)),
                    );
                }
            }
            break;
        }
    }

    // ---- the waterfall: one row per 25 ms, the maximum of each column
    pub(super) fn waterfall(&mut self, t: f64) {
        let span = self.jhi - self.jlo + 1;
        for j in self.jlo..=self.jhi {
            let c = (j - self.jlo) * WF_COLS / span;
            let db = 10.0 * self.e[j].max(1e-3).log10();
            let v = (db * (255.0 / 30.0)).clamp(0.0, 255.0) as u8;
            if v > self.row_max[c] {
                self.row_max[c] = v;
            }
        }
        if t >= self.row_end {
            self.wf.copy_within(WF_COLS.., 0);
            let last = WF_COLS * (WF_ROWS - 1);
            self.wf[last..].copy_from_slice(&self.row_max);
            self.row_max.iter_mut().for_each(|v| *v = 0);
            self.row_end += WF_ROW_SEC;
            if self.row_end < t {
                self.row_end = t + WF_ROW_SEC;
            }
        }
    }

    /// The waterfall as RGBA, oldest row on top, the sweeps marked.
    pub fn waterfall_image(&self) -> ImageOut {
        let mut rgba = Vec::with_capacity(WF_COLS * WF_ROWS * 4);
        for &v in &self.wf {
            let x = v as f32 / 255.0;
            rgba.extend_from_slice(&[
                (255.0 * (x * 1.6 - 0.6).clamp(0.0, 1.0)) as u8,
                (255.0 * (x * 1.3 - 0.2).clamp(0.0, 1.0)) as u8,
                (255.0 * (0.15 + x).min(1.0)) as u8,
                255,
            ]);
        }
        // marks: the fitted line of each sweep, in orange
        let span_hz = (self.jhi - self.jlo + 1) as f64 * self.bin_hz;
        let lo_hz = (self.jlo as f64 - (self.n / 2) as f64) * self.bin_hz;
        let end = self.row_end - WF_ROW_SEC;
        for m in &self.marks {
            for s in 0..=20 {
                let u = s as f64 / 20.0;
                let t = m.sec + u * m.dur;
                let f = (m.f0_khz as f64 + u * (m.f1_khz - m.f0_khz) as f64) * 1e3;
                let row = WF_ROWS as f64 - 1.0 - (end - t) / WF_ROW_SEC;
                let col = (f - lo_hz) / span_hz * WF_COLS as f64;
                if row >= 0.0 && row < WF_ROWS as f64 && col >= 0.0 && col < WF_COLS as f64 {
                    let i = (row as usize * WF_COLS + col as usize) * 4;
                    rgba[i..i + 4].copy_from_slice(&[255, 140, 0, 255]);
                }
            }
        }
        ImageOut {
            key: "codar_waterfall".into(),
            title: format!(
                "Chirp waterfall, {:.0} kHz wide, {:.0} s",
                span_hz / 1e3,
                WF_ROWS as f64 * WF_ROW_SEC
            ),
            width: WF_COLS as u32,
            height: WF_ROWS as u32,
            rgba,
            partial: true,
        }
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        let now = self.sig_sec();
        let rows = self
            .stations()
            .iter()
            .map(|s| {
                vec![
                    s.id.to_string(),
                    if s.centre_mhz > 0.0 {
                        format!("{:.4}", s.centre_mhz)
                    } else {
                        "-".into()
                    },
                    format!("{:+.1}", s.offset_khz),
                    format!("{:.1}", s.bw_khz),
                    format!("{:.0}", s.rate_khz_s),
                    if s.dir > 0 { "up" } else { "down" }.into(),
                    if s.period_sec > 0.0 {
                        format!("{:.3}", s.period_sec)
                    } else {
                        "-".into()
                    },
                    s.sweeps.to_string(),
                    format!("{:.1}", s.snr_db),
                    format!("{:.1}", s.snr_max),
                    format!("{:.1}", s.level_db),
                    format!("{:.1}", s.first_sec),
                    format!("{:.1}", now - s.last_sec),
                    s.band.clone(),
                    if s.callsign.is_empty() {
                        String::new()
                    } else {
                        format!("{} (unverified)", s.callsign)
                    },
                    s.hint.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Ocean radars heard".into(),
            columns: [
                "Radar",
                "Centre MHz",
                "Offset kHz",
                "Sweep kHz",
                "Rate kHz/s",
                "Direction",
                "Period s",
                "Sweeps",
                "SNR dB",
                "Best SNR dB",
                "Level dBFS",
                "First s",
                "Age s",
                "Band",
                "ID",
                "Hint",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .events
            .iter()
            .take(100)
            .map(|e| {
                vec![
                    format!("{:.1}", e.sec),
                    e.station.to_string(),
                    e.band.clone(),
                    if e.centre_mhz > 0.0 {
                        format!("{:.4}", e.centre_mhz)
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", e.snr_db),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "events".into(),
            title: "Heard (propagation history)".into(),
            columns: ["Time s", "Radar", "Band", "Centre MHz", "SNR dB"]
                .map(String::from)
                .to_vec(),
            rows,
        });
        out.images.push(self.waterfall_image());
    }
}
