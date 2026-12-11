// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Burst finder: the input is averaged down to 128 kHz and cut into blocks of 4096 samples (32 ms); a Hann-windowed FFT of each
// block is searched for one line that stands out from the median bin (the 160 ms unmodulated preamble) and that was not already
// there a moment ago. A weaker line is found on the sum of the last 4 spectra, and near the carrier of a beacon heard before (its
// next burst is expected) a lower threshold applies. A burst runs at least 0.62 s from its first line. Its carrier is the median
// of the first lines; the burst is mixed to 0 Hz, averaged to 32 kHz and demodulated (`demod.rs`). Bursts that fail are kept and
// summed with the next bursts of the same beacon (repeat combining, 47.5 - 52.5 s apart); a message that needed more than one
// repaired bit is held until a later burst confirms its identification. Second-generation bursts are found by the SGB detector on
// a 153.6 kHz stream mixed from 406.050 MHz.

use super::*;

impl SarsatReceiver {
    pub(super) fn block(&mut self, out: &mut RxOutput) {
        let base = self.n32 - BLOCK as u64;
        let mut pw = 0.0f64;
        for i in 0..BLOCK {
            let v = self.ring[((base + i as u64) % RING as u64) as usize];
            pw += v.norm_sqr() as f64;
            self.buf[i] = v * self.win[i];
        }
        self.fft.forward(&mut self.buf);
        let p: Vec<f32> = self.buf.iter().map(|v| v.norm_sqr()).collect();
        let kmax = (46_000.0 / DET * BLOCK as f64) as usize;
        let allowed = |k: usize| k <= kmax || k >= BLOCK - kmax;
        let mut sel: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| p[k]).collect();
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-20);
        let level = 10.0 * ((pw / BLOCK as f64) as f32 + 1e-12).log10();
        let mut pk = 0;
        let mut pmax = 0.0f32;
        for k in 0..BLOCK {
            if allowed(k) && p[k] > pmax && p[k] > 6.0 * self.bg[k] {
                pmax = p[k];
                pk = k;
            }
        }
        let det = self.warm >= 12 && pmax >= 30.0 * med && pmax.is_finite();
        let bin_of = |k: usize| {
            if k < BLOCK / 2 {
                k as f64
            } else {
                k as f64 - BLOCK as f64
            }
        };
        // the sum of the last 4 spectra finds a line about 4 dB weaker
        let mut weak_det = false;
        let (mut f_w, mut q_w, mut snr_w) = (0.0f64, 0.0f32, -200.0f32);
        if self.last4.is_empty() {
            self.last4 = vec![vec![0.0; BLOCK]; 4];
        }
        self.last4[self.last4i].copy_from_slice(&p);
        self.last4i = (self.last4i + 1) % 4;
        if self.last4n < 4 {
            self.last4n += 1;
        }
        // (fix) a single noisy block over the strong threshold used to start a burst that then ended with too few lines and kept
        // the 4-block search from seeing the weak burst: the 4-block search now also runs while such a start has under 4 lines
        let open = !self.active || (self.dets < 4 && !self.weak_burst);
        if open && !det && self.warm >= 12 && self.last4n == 4 {
            let q: Vec<f32> = (0..BLOCK)
                .map(|k| self.last4[0][k] + self.last4[1][k] + self.last4[2][k] + self.last4[3][k])
                .collect();
            let mut sq: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| q[k]).collect();
            let sl = sq.len() / 2;
            let med4 = nth(&mut sq, sl).max(1e-20);
            let mut qk = 0;
            for k in 0..BLOCK {
                if allowed(k) && q[k] > q_w && q[k] > 24.0 * self.bg[k] {
                    q_w = q[k];
                    qk = k;
                }
            }
            let mut hit = q_w >= 8.5 * med4;
            if !hit && self.combine_on {
                for e in &self.expect {
                    let c0 = (e.0 / DET * BLOCK as f64).round() as i64;
                    for dk in -3..=3 {
                        let k = (c0 + dk).rem_euclid(BLOCK as i64) as usize;
                        if allowed(k)
                            && q[k] >= 5.5 * med4
                            && q[k] > 24.0 * self.bg[k]
                            && q[k] > if hit { q[qk] } else { 0.0 }
                        {
                            qk = k;
                            hit = true;
                        }
                    }
                }
            }
            if hit {
                q_w = q[qk];
                weak_det = true;
                let a = (qk + BLOCK - 1) % BLOCK;
                let c = (qk + 1) % BLOCK;
                let delta = parabolic(q[a] as f64, q[qk] as f64, q[c] as f64, 1.0);
                f_w = (bin_of(qk) + delta) * DET / BLOCK as f64;
                let nm = med4 / 3.672;
                snr_w = 10.0
                    * ((q[a] + q[qk] + q[c] - 3.0 * nm) / (1.5 * nm))
                        .max(1e-3)
                        .log10();
            }
        }
        let mut snr = -200.0f32;
        let mut f = 0.0;
        if det {
            let a = (pk + BLOCK - 1) % BLOCK;
            let c = (pk + 1) % BLOCK;
            f = (bin_of(pk) + parabolic(p[a] as f64, p[pk] as f64, p[c] as f64, 1.0)) * DET
                / BLOCK as f64;
            let nm = med / std::f32::consts::LN_2;
            snr = 10.0
                * ((p[a] + p[pk] + p[c] - 3.0 * nm) / (1.5 * nm))
                    .max(1e-3)
                    .log10();
        }
        if det {
            if !self.active {
                self.active = true;
                self.first_block_start = base;
                self.miss = 0;
                self.clear_burst();
            }
            self.miss = 0;
            self.dets += 1;
            self.last_det_end = self.n32;
            self.line_pow.push(pmax);
            self.peaks.push(f);
            self.peak_snr = self.peak_snr.max(snr);
            self.peak_level = self.peak_level.max(level);
        } else if weak_det {
            self.active = true;
            self.weak_burst = true;
            self.first_block_start = base.saturating_sub(3 * BLOCK as u64);
            self.miss = 0;
            self.dets = 4;
            self.last_det_end = self.n32;
            self.peaks = vec![f_w];
            self.line_pow = vec![q_w / 4.0];
            self.peak_snr = snr_w;
            self.peak_level = level;
            self.last4n = 0;
        } else if self.active {
            self.miss += 1;
        }
        let long_enough = self.n32 - self.first_block_start >= (0.62 * DET) as u64;
        if self.active
            && ((self.miss >= 6 && long_enough)
                || self.n32 - self.first_block_start > (0.9 * DET) as u64)
        {
            self.finish_burst(out);
        }
        if !self.active && !det {
            let cap = 4.0 * med;
            for k in 0..BLOCK {
                let v = p[k].min(cap);
                self.bg[k] = if self.warm == 0 {
                    v
                } else {
                    self.bg[k] * 0.98 + v * 0.02
                };
                if !self.bg[k].is_finite() {
                    self.bg[k] = 0.0;
                }
            }
            if self.warm < 1000 {
                self.warm += 1;
            }
        }
        if !self.active {
            self.level_db = level;
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "sarsat_beacons".into(),
            title: "COSPAS-SARSAT beacons".into(),
            columns: [
                "Time s",
                "Hex ID",
                "Type",
                "Country",
                "Protocol",
                "Position",
                "Carrier Hz",
                "SNR dB",
                "Repaired",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .log
                .iter()
                .take(50)
                .map(|e| {
                    vec![
                        format!("{:.1}", e.time_sec),
                        e.b.hex_id.clone(),
                        e.b.beacon_type.clone(),
                        e.b.country.clone(),
                        e.b.proto_name.clone(),
                        if e.b.has_pos {
                            format!("{:.4}, {:.4}", e.b.lat, e.b.lon)
                        } else {
                            "-".into()
                        },
                        format!("{:+.0}", e.cfo_hz),
                        format!("{:.1}", e.snr_db),
                        e.b.corrected.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for SarsatReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            if let Some(v) = self.front.push(x) {
                self.ring[(self.n32 % RING as u64) as usize] = v;
                self.n32 += 1;
                if self.n32.is_multiple_of(BLOCK as u64) {
                    self.block(out);
                }
            }
            if self.sgb_on {
                if let Some(v) = self.sgb_mix.push(x) {
                    self.sgb.push(v);
                }
            }
        }
        if self.sgb_on {
            for h in self.sgb.take() {
                let e = Entry {
                    time_sec: self.time_sec(),
                    b: h.b,
                    snr_db: h.snr_db,
                    level_db: self.level_db,
                    cfo_hz: (h.cfo_hz + OFFSET_HZ) as f32,
                    confirmed_by_repeat: false,
                    combined: 0,
                };
                self.cfo_hz = e.cfo_hz as f64;
                self.bursts += 1;
                self.report(e, out);
            }
        }
        if self.table_dirty {
            self.table_dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let text = if let Some(e) = self.log.first() {
            let mut s = format!("Beacon {} {}", e.b.hex_id, e.b.beacon_type);
            if !e.b.country.is_empty() {
                s += &format!(", {}", e.b.country);
            }
            s
        } else if self.bursts > 0 {
            format!("COSPAS-SARSAT: {} bursts heard, none decoded", self.bursts)
        } else {
            format!("COSPAS-SARSAT: listening ({:.0} dBFS)", self.level_db)
        };
        RxStatus {
            locked: self.time_sec() - self.last_decode_sec < 300.0,
            level_db: self.level_db,
            snr_db: if self.bursts > 0 {
                Some(self.snr_db)
            } else {
                None
            },
            text,
            decodes: self.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "repeat_combining",
                "Combine repeated bursts",
                self.combine_on,
            ),
            Param::bool("coherent", "Coherent bit detection", self.coherent_on),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = match value {
            "true" => true,
            "false" => false,
            _ => {
                return Err(rusty_air_sdr_core::Error::Format(format!(
                    "\"{value}\": not true or false"
                )));
            }
        };
        match key {
            "repeat_combining" => {
                self.combine_on = v;
                if !v {
                    self.kept.clear();
                }
            }
            "coherent" => self.coherent_on = v,
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
