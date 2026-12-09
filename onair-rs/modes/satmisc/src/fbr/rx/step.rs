// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn hex64(col: &[u8]) -> String {
    let n = col.len();
    let k = n.min(64);
    let pad = (4 - k % 4) % 4;
    let mut s = String::new();
    let (mut v, mut nb) = (0u32, pad);
    for &b in &col[n - k..] {
        v = (v << 1) | u32::from(b);
        nb += 1;
        if nb == 4 {
            s.push(char::from_digit(v & 15, 16).unwrap_or('0'));
            v = 0;
            nb = 0;
        }
    }
    s
}

impl Default for FbrRx {
    fn default() -> Self {
        Self::new(76_800.0)
    }
}

impl FbrRx {
    pub fn new(rate: f64) -> FbrRx {
        let rate = if rate.is_finite() && rate >= 38_400.0 {
            rate
        } else {
            76_800.0
        };
        let d = ((rate / FS_TARGET).round() as usize).max(1);
        let fs = rate / d as f64;
        let sps = fs / BAUD;
        FbrRx {
            rate,
            center: 250.45e6,
            invert: false,
            d,
            fs,
            sps,
            box_count: 0,
            box_acc: Complex64::new(0.0, 0.0),
            mix_ph: Complex64::new(1.0, 0.0),
            mix_rot: Complex64::new(1.0, 0.0),
            mix_n: 0,
            cfo: 0.0,
            level: 0.0,
            acq: Vec::with_capacity(ACQ_N),
            fft: FwdFft::new(ACQ_N),
            bring: [Complex64::new(0.0, 0.0); RS],
            yring: [Complex64::new(0.0, 0.0); RS],
            n_cur: 0,
            x_acc: Complex64::new(0.0, 0.0),
            x_ph: Complex64::new(1.0, 0.0),
            x_rot: Complex64::from_polar(1.0, -2.0 * PI / sps),
            s0: 0.0,
            x_decay: 1.0 - 1.0 / (0.5 * fs),
            t_strobe: -1.0,
            strobe_on: false,
            ppm_acc: 0.0,
            prev_s: Complex64::new(0.0, 0.0),
            have_prev: false,
            abs_re: 0.0,
            im_sq: 0.0,
            since_acq: 0,
            bad_timing: 0,
            bits: VecDeque::new(),
            bit_count: 0,
            since_analysis: 0,
            frame_base: 0,
            sync_col: None,
            lost_count: 0,
            n_in: 0,
            next_pub: 0,
            state: 0,
            tone_db: 0.0,
            symbols: 0,
            framed: false,
            ambiguous: false,
            sync_period: 0,
            sync_quality: 0,
            frames: 0,
            blocks_bad: 0,
            status: String::new(),
            ch: vec![
                FbrChannel {
                    cls: '-',
                    ..FbrChannel::default()
                };
                CHANNELS
            ],
            frame_log: Vec::new(),
            events: String::new(),
            decodes: Vec::new(),
        }
    }

    pub fn channels(&self) -> &[FbrChannel] {
        &self.ch
    }

    pub fn framed(&self) -> bool {
        self.framed
    }

    pub fn sync_period(&self) -> usize {
        self.sync_period
    }

    pub fn offset_hz(&self) -> f64 {
        self.cfo
    }

    pub fn clock_ppm(&self) -> f64 {
        -self.ppm_acc
    }

    pub fn status_line(&self) -> String {
        self.status.clone()
    }

    pub fn snr_db(&self) -> f32 {
        if self.state >= 2 && self.im_sq > 0.0 {
            db(self.abs_re * self.abs_re / self.im_sq) as f32
        } else {
            0.0
        }
    }

    pub(super) fn time(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn say(&mut self, s: &str) {
        if self.events.len() < 32 * 1024 {
            self.events += &format!("{:8.1} s  {s}\n", self.time());
        }
    }

    pub(super) fn set_mix(&mut self, f: f64) {
        self.mix_rot = Complex64::from_polar(1.0, -2.0 * PI * f / self.rate);
    }

    pub(super) fn clear_bits(&mut self) {
        self.bits.clear();
        self.bit_count = 0;
        self.since_analysis = 0;
    }

    pub(super) fn drop_to_acquire(&mut self, why: &str) {
        if self.state > 0 {
            self.say(why);
        }
        if self.framed {
            self.blocks_bad += 1;
        }
        self.state = 0;
        self.framed = false;
        self.ambiguous = false;
        self.sync_period = 0;
        self.sync_quality = 0;
        self.status.clear();
        self.ch = vec![
            FbrChannel {
                cls: '-',
                ..FbrChannel::default()
            };
            CHANNELS
        ];
        self.cfo = 0.0;
        self.set_mix(0.0);
        self.acq.clear();
        self.strobe_on = false;
        self.t_strobe = -1.0;
        self.x_acc = Complex64::new(0.0, 0.0);
        self.s0 = 0.0;
        self.have_prev = false;
        self.ppm_acc = 0.0;
        self.since_acq = 0;
        self.bad_timing = 0;
        self.clear_bits();
        self.sync_col = None;
        self.lost_count = 0;
    }

    pub(super) fn acquire(&mut self) {
        let mut a: Vec<Complex32> = (0..ACQ_N)
            .map(|i| {
                self.acq[i]
                    * (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / ACQ_N as f64).cos()) as f32
            })
            .collect();
        self.acq.clear();
        self.fft.run(&mut a);
        let pw: Vec<f64> = a.iter().map(|v| f64::from(v.norm_sqr())).collect();
        let bin = self.fs / ACQ_N as f64;
        let n = ACQ_N as i64;
        let mut best: Option<usize> = None;
        let mut best_p = 0.0;
        for (i, &p) in pw.iter().enumerate() {
            let k = if (i as i64) < n / 2 {
                i as i64
            } else {
                i as i64 - n
            };
            if (k as f64 * bin / 2.0).abs() > MAX_CARRIER_HZ {
                continue;
            }
            if p > best_p {
                best_p = p;
                best = Some(i);
            }
        }
        let Some(best) = best else { return };
        let mut sorted = pw.clone();
        let mid = sorted.len() / 2;
        let (_, med, _) = sorted.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let med = med.max(1e-30);
        let ratio = db(best_p / (med * 1.443));
        if ratio < 17.0 {
            return;
        }
        let pm = pw[(best + ACQ_N - 1) % ACQ_N];
        let p0 = pw[best];
        let pp = pw[(best + 1) % ACQ_N];
        let den = pm - 2.0 * p0 + pp;
        let delta = if den < 0.0 {
            0.5 * (pm - pp) / den
        } else {
            0.0
        };
        let k = if (best as i64) < n / 2 {
            best as i64
        } else {
            best as i64 - n
        };
        self.cfo = (k as f64 + delta) * bin / 2.0;
        self.set_mix(self.cfo);
        self.tone_db = ratio as f32;
        self.state = 1;
        let msg = format!(
            "BPSK carrier at {:+.1} Hz, {ratio:.0} dB over the floor",
            self.cfo
        );
        self.say(&msg);
        self.since_acq = 0;
        self.bad_timing = 0;
        self.x_acc = Complex64::new(0.0, 0.0);
        self.s0 = 0.0;
        self.strobe_on = false;
        self.t_strobe = -1.0;
        self.have_prev = false;
        self.ppm_acc = 0.0;
        self.clear_bits();
    }

    pub(super) fn on_base(&mut self, b: Complex64) {
        self.step(b);
        self.n_cur += 1;
        self.x_ph *= self.x_rot;
        self.x_ph *= 1.5 - 0.5 * self.x_ph.norm_sqr();
    }

    pub(super) fn step(&mut self, b: Complex64) {
        let n_cur = self.n_cur;
        let idx = (n_cur % RS as u64) as usize;
        self.bring[idx] = b;
        let sps = self.sps;
        let l = sps.floor() as usize;
        let frac = sps - l as f64;
        let mut y = Complex64::new(0.0, 0.0);
        for k in 0..l.min(RS - 1) {
            y += self.bring[((n_cur + RS as u64 - k as u64) % RS as u64) as usize];
        }
        y += self.bring[((n_cur + RS as u64 - l.min(RS - 1) as u64) % RS as u64) as usize] * frac;
        self.yring[idx] = y / sps;

        if self.state == 0 {
            let s = b * b;
            self.acq.push(Complex32::new(s.re as f32, s.im as f32));
            if self.acq.len() >= ACQ_N {
                self.acquire();
                if self.state == 0 {
                    self.acq.clear();
                }
            }
            return;
        }
        self.since_acq += 1;
        let e2 = b.norm_sqr();
        self.x_acc = self.x_acc * self.x_decay + self.x_ph * e2;
        self.s0 = self.s0 * self.x_decay + e2;
        let ratio = if self.s0 > 0.0 {
            self.x_acc.norm() / self.s0
        } else {
            0.0
        };
        let nmax = -self.x_acc.arg() * sps / (2.0 * PI);
        let wrap = |v: f64| {
            let mut v = v % sps;
            if v > sps / 2.0 {
                v -= sps;
            }
            if v < -sps / 2.0 {
                v += sps;
            }
            v
        };
        let nc = n_cur as f64;
        if !self.strobe_on {
            if self.since_acq > (0.4 * self.fs) as u64 && ratio > TIMING_THRESH {
                let target = nmax + (sps - 1.0) / 2.0;
                let dt = (target - nc).rem_euclid(sps);
                self.t_strobe = nc + dt + sps;
                self.strobe_on = true;
                self.have_prev = false;
            } else if self.since_acq > (6.0 * self.fs) as u64 {
                self.drop_to_acquire(
                    "no 1200 Bd clock found: not a Fleet Broadcast signal, or too weak",
                );
            }
            return;
        }
        let mut guard = 0;
        while self.strobe_on && self.t_strobe <= nc && guard < 4 {
            guard += 1;
            let ft = self.t_strobe.floor();
            let w = self.t_strobe - ft;
            let fi = ft.max(0.0) as u64;
            let y0 = self.yring[(fi % RS as u64) as usize];
            let y1 = self.yring[((fi + 1) % RS as u64) as usize];
            let s_now = y0 * (1.0 - w) + if ft + 1.0 <= nc { y1 } else { y0 } * w;
            if ratio > TIMING_THRESH {
                let err = wrap(nmax + (sps - 1.0) / 2.0 - self.t_strobe);
                self.t_strobe += sps + 0.05 * err;
                self.ppm_acc = self.ppm_acc * 0.999 + 0.001 * (0.05 * err) / sps * 1e6;
                self.bad_timing = 0;
            } else {
                self.t_strobe += sps;
                self.bad_timing += 1;
            }
            if self.t_strobe < nc - (RS / 2) as f64 {
                self.t_strobe = nc + 1.0;
            }
            if self.have_prev {
                let d = s_now * self.prev_s.conj();
                let mut bit = u8::from(d.re < 0.0);
                if self.invert {
                    bit ^= 1;
                }
                if d.norm() > 0.0 {
                    let th = (d * d).arg() / 2.0;
                    self.cfo = (self.cfo + 0.01 * th * BAUD / (2.0 * PI))
                        .clamp(-MAX_CARRIER_HZ, MAX_CARRIER_HZ);
                    self.set_mix(self.cfo);
                }
                self.abs_re = self.abs_re * 0.995 + 0.005 * d.re.abs();
                self.im_sq = self.im_sq * 0.995 + 0.005 * d.im * d.im;
                self.on_bit(bit);
            }
            self.prev_s = s_now;
            self.have_prev = true;
        }
        if self.bad_timing > (3.0 * BAUD) as u64 {
            self.drop_to_acquire("lost the 1200 Bd clock");
        }
    }

    pub(super) fn on_bit(&mut self, bit: u8) {
        self.symbols += 1;
        self.bit_count += 1;
        self.bits.push_back(bit);
        if self.bits.len() > BIT_WINDOW + 64 {
            self.bits.pop_front();
        }
        if self.state == 1 {
            self.state = 2;
            self.say("1200 Bd clock locked, bits flowing");
            self.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "Fleet Broadcast: 1200 Bd BPSK carrier at {:+.0} Hz, clock locked",
                        self.cfo
                    ),
                )
                .field("offset_hz", format!("{:.1}", self.cfo))
                .field("tone_db", format!("{:.0}", self.tone_db)),
            );
        }
        self.since_analysis += 1;
        if self.since_analysis >= ANALYSE_EVERY {
            self.since_analysis = 0;
            self.analyse();
        }
    }
}
