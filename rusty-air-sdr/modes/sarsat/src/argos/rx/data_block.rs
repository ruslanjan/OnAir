// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ArgosReceiver {
    pub(super) fn data_block(&mut self, out: &mut RxOutput) {
        let n = self.blk.len() as f64;
        let m: Cd = self.blk.iter().sum::<Cd>() / n;
        let s2: Cd = self.blk.iter().map(|v| (v - m) * (v - m)).sum();
        let mut alpha = 0.5 * s2.arg();
        if self.have_alpha && (alpha - self.alpha_prev).cos() < 0.0 {
            alpha += PI;
        }
        self.alpha_prev = alpha;
        self.have_alpha = true;
        let rot = Cd::from_polar(1.0, -alpha);
        for v in self.blk.drain(..) {
            self.sb.push_back(((v - m) * rot).re as f32);
        }
        let nn = self.sb.len();
        if nn < SPB * 20 {
            return;
        }
        let mut p = vec![0.0f64; nn + 1];
        for (i, v) in self.sb.iter().enumerate() {
            p[i + 1] = p[i] + *v as f64;
        }
        let look = nn.min(SPB * 40);
        let o = nn - look;
        let mut mm = vec![0.0f64; SPB];
        let (mut best_m, mut best_tau) = (-1.0, 0usize);
        for tau in 0..SPB {
            let mut s = 0.0;
            let mut k = o + tau;
            while k + SPB <= nn {
                s += ((p[k + SPB / 2] - p[k]) - (p[k + SPB] - p[k + SPB / 2])).abs();
                k += SPB;
            }
            mm[tau] = s;
            if s > best_m {
                best_m = s;
                best_tau = tau;
            }
        }
        let second_m = mm[(best_tau + SPB / 2) % SPB];
        let target = (self.sb_base + (o + best_tau) as u64) as f64;
        if self.bit_pos < 0.0 {
            self.bit_pos = target;
            while self.bit_pos - SPB as f64 >= self.sb_base as f64 {
                self.bit_pos -= SPB as f64;
            }
        } else if best_m > 1.2 * second_m {
            let mut e = (target - self.bit_pos) % SPB as f64;
            if e > (SPB / 2) as f64 {
                e -= SPB as f64;
            } else if e < -((SPB / 2) as f64) {
                e += SPB as f64;
            }
            self.bit_pos += 0.3 * e;
        }
        while self.bit_pos + SPB as f64 <= (self.sb_base + nn as u64) as f64 {
            let Some(i0) = (self.bit_pos.round() as i64 - self.sb_base as i64)
                .try_into()
                .ok()
            else {
                self.bit_pos += SPB as f64;
                continue;
            };
            let i0: usize = i0;
            if i0 + SPB > nn {
                break;
            }
            let d = (p[i0 + SPB / 2] - p[i0]) - (p[i0 + SPB] - p[i0 + SPB / 2]);
            let bit = (d > 0.0) as u8;
            self.bit_pos += SPB as f64;
            self.dl_bits += 1;
            let inp = [bit, bit ^ 1, (bit == self.prev_bit) as u8];
            self.prev_bit = bit;
            for c in 0..3 {
                if !self.dfr[c].push(inp[c]) {
                    continue;
                }
                let f = self.dfr[c].frame().clone();
                let others = self.dfr[(c + 1) % 3].flags.max(self.dfr[(c + 2) % 3].flags);
                let steady = self.dfr[c].flags > 20 && self.dfr[c].flags > 4 * others;
                if !f.fcs_ok {
                    continue;
                }
                let _ = steady;
                const CODING: [&str; 3] = ["NRZ", "NRZ inverted", "NRZI"];
                self.blocks_ok += 1;
                self.last_text = format!("Argos downlink frame, {} bytes", f.bytes.len());
                out.decodes.push(
                    Decode::new(
                        self.mode,
                        format!(
                            "Argos downlink frame, {} bytes: {}",
                            f.bytes.len(),
                            hex(&f.bytes)
                        ),
                    )
                    .field("link", "downlink")
                    .field("coding", CODING[c])
                    .field("bytes", f.bytes.len())
                    .field("hex", hex(&f.bytes))
                    .field("fcs", "good")
                    .field("carrier_hz", format!("{:+.1}", self.om * DL / (2.0 * PI))),
                );
            }
        }
        let (mut bc, mut bf) = (-1i32, 0u64);
        for c in 0..3 {
            if self.dfr[c].flags > bf {
                bf = self.dfr[c].flags;
                bc = c as i32;
            }
        }
        let other = (0..3)
            .filter(|&c| c as i32 != bc)
            .map(|c| self.dfr[c].flags)
            .max()
            .unwrap_or(0);

        self.dl_coding = if bf > 10 && bf > 3 * other { bc } else { -1 };
        let keep_from = self.bit_pos - SPB as f64;
        while !self.sb.is_empty() && (self.sb_base as f64) < keep_from {
            self.sb.pop_front();
            self.sb_base += 1;
        }
    }

    pub(super) fn sample64(&mut self, v: Complex32, out: &mut RxOutput) {
        self.n64 += 1;
        if !self.locked {
            self.acquire(v);
            return;
        }
        let y = Cd::new(v.re as f64, v.im as f64);
        let r = y * Cd::from_polar(1.0, -self.th);
        let q = r * r;
        let a = q.norm();
        let e = if a > 1e-30 { q.im / a } else { 0.0 };
        let wn = 2.0 * LOOP_HZ / (0.707 + 1.0 / (4.0 * 0.707));
        let t = 1.0 / DL;
        let k1 = 2.0 * 0.707 * wn * t;
        let k2 = (wn * t) * (wn * t);
        self.th += self.om + 0.5 * k1 * e;
        self.om += 0.5 * k2 * e;
        if self.th > PI {
            self.th -= 2.0 * PI;
        } else if self.th < -PI {
            self.th += 2.0 * PI;
        }
        if !self.th.is_finite() || !self.om.is_finite() {
            self.unlock();
            return;
        }
        self.coh_sum += q;
        self.coh_mag += a;
        self.coh_n += 1;
        if self.coh_n >= (0.25 * DL) as u32 {
            let coh = if self.coh_mag > 0.0 {
                self.coh_sum.norm() / self.coh_mag
            } else {
                0.0
            };
            self.bad_win = if coh < COH_MIN { self.bad_win + 1 } else { 0 };
            self.coh_sum = Cd::new(0.0, 0.0);
            self.coh_mag = 0.0;
            self.coh_n = 0;
            if self.bad_win >= 4 {
                self.unlock();
                return;
            }
        }
        self.cfo_hz = self.om * DL / (2.0 * PI);
        self.blk.push(r);
        if self.blk.len() >= (0.1 * DL) as usize {
            self.data_block(out);
        }
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "argos_platforms".into(),
            title: "Argos platforms".into(),
            columns: [
                "ID",
                "Bursts",
                "Last data",
                "Last carrier Hz",
                "Drift Hz/min",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .ptts
                .iter()
                .map(|p| {
                    vec![
                        p.id_hex.clone(),
                        p.count.to_string(),
                        p.last_data.clone(),
                        p.freq.last().map_or("-".into(), |f| format!("{:+.0}", f.1)),
                        format!("{:.1}", p.drift_hz_per_min),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for ArgosReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            if self.link == 0 {
                self.ring[(self.n128 % RING as u64) as usize] = x;
                self.n128 += 1;
                if self.n128.is_multiple_of(BLOCK as u64) {
                    self.block(out);
                }
            } else if let Some(h) = self.half.take() {
                self.sample64((h + x) * 0.5, out);
            } else {
                self.half = Some(x);
            }
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.link == 1 {
            if self.locked {
                format!(
                    "Argos downlink: carrier {:+.0} Hz, {} frames",
                    self.cfo_hz, self.blocks_ok
                )
            } else {
                format!(
                    "Argos downlink: searching for the carrier ({:.0} dB)",
                    self.dl_cnr_db
                )
            }
        } else if self.last_text.is_empty() {
            format!(
                "Argos: listening ({:.0} dBFS), {} bursts",
                self.level_db, self.bursts
            )
        } else {
            self.last_text.clone()
        };
        RxStatus {
            locked: if self.link == 1 {
                self.locked
            } else {
                self.blocks_ok > 0
            },
            level_db: self.level_db,
            snr_db: if self.link == 1 {
                Some(self.dl_cnr_db)
            } else if self.bursts > 0 {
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
        let v = ["auto", "uplink", "downlink"][self.link_set as usize];
        vec![Param::choice(
            "link",
            "Link",
            v,
            &["auto", "uplink", "downlink"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "link" {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let l = match value {
            "auto" => 0,
            "uplink" => 1,
            "downlink" => 2,
            _ => {
                return Err(rusty_air_sdr_core::Error::Format(format!(
                    "\"{value}\": not auto, uplink or downlink"
                )));
            }
        };
        self.set_link(l);
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.dial = center + offset;
        self.choose_link();
    }
}
