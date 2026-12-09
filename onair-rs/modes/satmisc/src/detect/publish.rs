// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Four methods, one per kind of system (see [`crate::systems`]):
// * carriers: a [`LineTracker`] follows narrow lines; each is named from the system's channel list and, with orbital
//   elements and a location loaded, matched to a satellite by its Doppler curve ([`crate::orbit::identify`]);
// * channels: averaged spectra every 20 ms, the bins grouped into channels, a channel is active after two hits in a row;
// * frame gap: the spectrum of the power envelope has lines at the frame rate and its harmonics (Starlink, 750 Hz);
// * repeated sequence: the product of the signal and itself one frame earlier, folded over the frame (OneWeb, 1 ms).

use super::*;

impl SatDetectRx {
    pub(super) fn channel_frame(&mut self, out: &mut RxOutput) {
        let n = self.ch_n;
        for i in 0..n {
            self.ch_work[i] = self.ch_buf[i] * self.ch_win[i];
        }
        if let Some(f) = self.ch_fft.as_mut() {
            f.run(&mut self.ch_work);
        }
        for i in 0..n {
            self.ch_acc[i] += self.ch_work[(i + n / 2) % n].norm_sqr();
        }
        self.ch_count += 1;
        if self.ch_count < self.ch_m {
            return;
        }
        self.ch_count = 0;
        let m = self.ch_m as f32;
        let avg: Vec<f32> = self.ch_acc.iter().map(|v| v / m).collect();
        self.ch_acc.iter_mut().for_each(|v| *v = 0.0);
        let t = self.now_sec();
        let mut s = avg.clone();
        let k = s.len() * 2 / 5;
        let (_, fl, _) = s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        let floor_p = fl.max(1e-20);
        let bin_hz = self.rate / n as f64;
        let log_n = (100.0 * n as f64).ln();
        let chm = self.ch_m as f64;
        let on = (10f64.powf(self.thr() / 10.0))
            .max(1.5 * (1.0 + (2.0 * log_n / chm).sqrt() + log_n / chm)) as f32;
        let dt = (n * self.ch_m) as f64 / self.rate;
        for c in 0..self.chans.len() {
            let b0 = c * self.ch_per_bin;
            let b1 = (b0 + self.ch_per_bin).min(n);
            let mut mx = 0f32;
            let mut n_on = 0;
            for &v in avg.get(b0..b1).unwrap_or(&[]) {
                mx = mx.max(v);
                if v > on * floor_p {
                    n_on += 1;
                }
            }
            let offset = (b0 as f64 + self.ch_per_bin as f64 / 2.0) * bin_hz - self.rate / 2.0;
            let st = &mut self.chans[c];
            let hit = mx > on * floor_p;
            st.run = if hit { (st.run + 1).min(100) } else { 0 };
            let active = st.run >= 2;
            st.duty =
                (st.duty + if active { 1.0 } else { -1.0 } * dt as f32 / 20.0).clamp(0.0, 1.0);
            let mut first = false;
            if active {
                if !st.on {
                    st.bursts += 1;
                    first = st.bursts == 1;
                    self.ok += 1;
                }
                st.last = t;
                st.snr = 10.0 * (mx / floor_p).log10();
                st.width = (n_on as f64 * bin_hz) as f32;
            }
            st.on = active;
            if first {
                let (snr, width) = (st.snr, st.width);
                let mhz = self.mhz_of(offset);
                let name = self.channel_name(offset);
                let place = if mhz > 0.0 {
                    format!("{mhz:.4} MHz")
                } else {
                    format!("{offset:+.0} Hz")
                };
                let nm = if name.is_empty() {
                    String::new()
                } else {
                    format!(" ({name})")
                };
                out.decodes.push(
                    Decode::new(
                        ModeId(self.sys.id),
                        format!(
                            "Active channel at {place}{nm}, {width:.0} Hz wide, SNR {snr:.0} dB"
                        ),
                    )
                    .field("offset_hz", format!("{offset:.0}"))
                    .field("mhz", format!("{mhz:.5}"))
                    .field("width_hz", format!("{width:.0}"))
                    .field("snr_db", format!("{snr:.1}"))
                    .field("channel", name),
                );
            }
        }
    }

    pub(super) fn channels(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for &v in x {
            self.ch_buf[self.ch_fill] = v;
            self.ch_fill += 1;
            if self.ch_fill == self.ch_n {
                self.channel_frame(out);
                self.ch_fill = 0;
            }
        }
    }

    pub(super) fn frame_gap(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for v in x {
            self.env_sum += v.norm_sqr();
            self.env_acc += 1;
            if self.env_acc < self.env_decim {
                continue;
            }
            self.env[self.env_fill] = self.env_sum / self.env_decim as f32;
            self.env_fill += 1;
            self.env_acc = 0;
            self.env_sum = 0.0;
            if self.env_fill == self.env.len() {
                self.env_fill = 0;
                self.env_block(out);
            }
        }
    }

    /// A power envelope block: its spectrum is added to the running average, and the frame rate's harmonics are
    /// compared with their neighbourhood over a small range of clock errors.
    pub(super) fn env_block(&mut self, out: &mut RxOutput) {
        let n = self.env.len();
        let mean = self.env.iter().map(|&v| f64::from(v)).sum::<f64>() / n as f64;
        for i in 0..n {
            self.env_work[i] = Complex32::new(
                ((f64::from(self.env[i]) - mean) * f64::from(self.env_win[i])) as f32,
                0.0,
            );
        }
        if let Some(f) = self.env_fft.as_mut() {
            f.run(&mut self.env_work);
        }
        for i in 0..n {
            self.env_avg[i] += self.env_work[i].norm_sqr();
        }
        self.env_count += 1;
        let bin_h = self.env_rate / n as f64;
        let mut best_ratio = 0.0;
        let mut best_rate = 0.0;
        let mut nb: Vec<f32> = Vec::with_capacity(62);
        let mut ppm = -60.0;
        while ppm <= 60.0 {
            let fr = self.sys.frame_hz * (1.0 + ppm * 1e-6);
            let (mut sum, mut rf) = (0.0f64, 0.0f64);
            for h in 1..=8 {
                let bi = (fr * f64::from(h) / bin_h).round() as usize;
                if bi + 40 >= n / 2 || bi < 45 {
                    continue;
                }
                let pk = self.env_avg[bi - 1..=bi + 1]
                    .iter()
                    .fold(0f32, |a, &b| a.max(b));
                nb.clear();
                for j in 10..=40 {
                    nb.push(self.env_avg[bi + j]);
                    nb.push(self.env_avg[bi - j]);
                }
                let k = nb.len() / 2;
                let (_, med, _) = nb.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
                sum += f64::from(pk);
                rf += f64::from(*med);
            }
            if rf > 0.0 && sum / rf > best_ratio {
                best_ratio = sum / rf;
                best_rate = fr;
            }
            ppm += 4.0;
        }
        let lv = db(best_ratio.max(1e-6)) as f32;
        self.frame.level_db = lv;
        self.frame.measured_hz = best_rate;
        let need = self.thr() - 3.0;
        if self.env_count >= 4 {
            let det = f64::from(lv) > need;
            self.frame_edge(det, out);
        }
    }

    pub(super) fn frame_edge(&mut self, det: bool, out: &mut RxOutput) {
        if det && !self.frame.detected {
            self.ok += 1;
            out.decodes.push(
                Decode::new(
                    ModeId(self.sys.id),
                    format!(
                        "{}: frame structure detected, {:.2} Hz, {:.1} dB",
                        self.sys.name, self.frame.measured_hz, self.frame.level_db
                    ),
                )
                .field("frame_hz", format!("{:.3}", self.frame.measured_hz))
                .field("level_db", format!("{:.1}", self.frame.level_db)),
            );
        }
        self.frame.detected = det;
    }

    pub(super) fn repeat_seq(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let d = self.dly_len + 1;
        for &v in x {
            let p = self.dly_pos;
            let p0 = self.dly[p];
            let p1 = self.dly[if p + 1 < d { p + 1 } else { 0 }];
            let p2 = self.dly[if p + 2 < d { p + 2 } else { p + 2 - d }];
            self.dly[p] = v;
            self.dly_pos = if p + 1 == d { 0 } else { p + 1 };
            self.fold_acc[0] += v * p0.conj();
            self.fold_acc[1] += v * p1.conj();
            self.fold_acc[2] += v * p2.conj();
            self.fold_pow += v.norm_sqr();
            let pos = ((self.fold_n % self.dly_len as u64) * self.fold_bins as u64
                / self.dly_len as u64) as usize;
            self.fold_n += 1;
            if pos != self.fold_pos {
                let pw = self.fold_pow.max(1e-20);
                for k in 0..LAGS {
                    self.fold[k][self.fold_pos] += self.fold_acc[k].norm() / pw;
                    self.fold_acc[k] = Complex32::new(0.0, 0.0);
                }
                self.fold_pow = 0.0;
                if pos == 0 {
                    self.fold_count += 1;
                    if self.fold_count.is_multiple_of(400) {
                        self.fold_eval(out);
                    }
                }
                self.fold_pos = pos;
            }
        }
    }

    pub(super) fn fold_eval(&mut self, out: &mut RxOutput) {
        let mut z = 0f32;
        for f in &self.fold {
            let mut s = f.clone();
            let k = s.len() / 2;
            let (_, med, _) = s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
            let med = med.max(1e-12);
            let pk = f.iter().fold(0f32, |a, &b| a.max(b));
            let dev = (f.iter().map(|v| (v - med).abs()).sum::<f32>() / f.len() as f32).max(1e-12);
            z = z.max((pk - med) / dev);
        }
        self.frame.level_db = 10.0 * z.max(1e-3).log10();
        self.frame.measured_hz = self.sys.frame_hz;
        let det = f64::from(self.frame.level_db) > self.thr() + 3.0;
        self.frame_edge(det, out);
        self.fold_count = 0;
        for f in self.fold.iter_mut() {
            f.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    /// The carriers shown now: active ones (2.5 s or more), then the ended ones.
    pub fn current_lines(&self) -> Vec<SdLine> {
        let mut v: Vec<SdLine> = self
            .lines
            .active()
            .iter()
            .filter(|t| t.duration_sec() >= 2.5)
            .take(MAX_LINES / 2)
            .map(|t| self.line_of(t, true))
            .collect();
        v.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
        v.extend(self.ended.iter().cloned());
        v
    }

    /// The channels heard so far, active first.
    pub fn current_channels(&self) -> Vec<SdChan> {
        let bin = self.rate / self.ch_n.max(1) as f64;
        let mut v: Vec<SdChan> = self
            .chans
            .iter()
            .enumerate()
            .filter(|(_, s)| s.bursts > 0)
            .map(|(c, s)| {
                let off = (c * self.ch_per_bin) as f64 * bin + self.ch_per_bin as f64 / 2.0 * bin
                    - self.rate / 2.0;
                SdChan {
                    offset_hz: off,
                    mhz: self.mhz_of(off),
                    width_hz: f64::from(s.width),
                    snr_db: s.snr,
                    duty: s.duty,
                    bursts: s.bursts,
                    last_sec: s.last,
                    active: s.on,
                    channel: self.channel_name(off),
                }
            })
            .collect();
        v.sort_by(|a, b| b.active.cmp(&a.active).then(b.snr_db.total_cmp(&a.snr_db)));
        v.truncate(MAX_CHANS);
        v
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        let f1 = |v: f64| format!("{v:.1}");
        match self.sys.method {
            Method::Carrier => {
                let rows = self
                    .current_lines()
                    .iter()
                    .map(|l| {
                        vec![
                            if l.mhz > 0.0 {
                                format!("{:.5}", l.mhz)
                            } else {
                                String::new()
                            },
                            f1(l.offset_hz),
                            format!("{:+.2}", l.drift_hz_s),
                            f1(f64::from(l.snr_db)),
                            format!("{:.0}", l.dur_sec),
                            l.channel.clone(),
                            l.sat.clone(),
                            if l.norad > 0 {
                                l.norad.to_string()
                            } else {
                                String::new()
                            },
                            if l.sat.is_empty() {
                                String::new()
                            } else {
                                f1(l.rms_hz)
                            },
                            if l.active { "on" } else { "ended" }.to_owned(),
                        ]
                    })
                    .collect();
                out.tables.push(TableOut {
                    key: "carriers".into(),
                    title: format!("{}: carriers", self.sys.name),
                    columns: [
                        "MHz",
                        "Offset Hz",
                        "Drift Hz/s",
                        "SNR dB",
                        "Seconds",
                        "Channel",
                        "Satellite",
                        "NORAD",
                        "Fit rms Hz",
                        "State",
                    ]
                    .map(String::from)
                    .to_vec(),
                    rows,
                });
            }
            Method::Channel => {
                let rows = self
                    .current_channels()
                    .iter()
                    .map(|c| {
                        vec![
                            if c.mhz > 0.0 {
                                format!("{:.4}", c.mhz)
                            } else {
                                String::new()
                            },
                            format!("{:.0}", c.offset_hz),
                            format!("{:.0}", c.width_hz),
                            f1(f64::from(c.snr_db)),
                            format!("{:.0}", c.duty * 100.0),
                            c.bursts.to_string(),
                            f1(c.last_sec),
                            c.channel.clone(),
                            if c.active { "on" } else { "" }.to_owned(),
                        ]
                    })
                    .collect();
                out.tables.push(TableOut {
                    key: "channels".into(),
                    title: format!("{}: channels", self.sys.name),
                    columns: [
                        "MHz",
                        "Offset Hz",
                        "Width Hz",
                        "SNR dB",
                        "Duty %",
                        "Bursts",
                        "Last s",
                        "Channel",
                        "Active",
                    ]
                    .map(String::from)
                    .to_vec(),
                    rows,
                });
            }
            Method::FrameGap | Method::RepeatSeq => {
                out.tables.push(TableOut {
                    key: "frames".into(),
                    title: format!("{}: frame detector", self.sys.name),
                    columns: ["System", "Frame Hz", "Measured Hz", "Level dB", "Detected"]
                        .map(String::from)
                        .to_vec(),
                    rows: vec![vec![
                        self.sys.name.to_owned(),
                        format!("{:.1}", self.sys.frame_hz),
                        format!("{:.3}", self.frame.measured_hz),
                        f1(f64::from(self.frame.level_db)),
                        if self.frame.detected { "yes" } else { "no" }.to_owned(),
                    ]],
                });
            }
        }
    }
}
