// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Qo100Receiver {
    pub fn new(rate: f64) -> Self {
        Self::with_settings(rate, Settings::default())
    }

    pub(super) fn with_settings(rate: f64, set: Settings) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            10e6
        };
        let lo = set.lo;
        let inv = inverted_lo(lo);
        let centre_if = if set.centre_if > 0.0 {
            set.centre_if
        } else {
            if_of(
                if rate >= 9e6 {
                    WHOLE_CENTRE_HZ
                } else {
                    NARROW_CENTRE_HZ
                },
                lo,
            )
        };
        let rc = rf_of(centre_if, lo);
        let nb_off = NB_CENTRE_HZ - rc;
        let nb_ok = nb_off.abs() + 260e3 < 0.48 * rate;
        let nb_dec = Decimator::new(rate, (0.4 * rate).min(1.0e6), 1.8e6);
        let nb_rate = nb_dec.out_rate;
        let nb_use = (if nb_dec.factor() > 1 {
            (0.4 * rate).min(1.0e6)
        } else {
            0.45 * nb_rate
        })
        .min(0.48 * rate - nb_off.abs());
        let dm = set.detail.clamp(1, 4);
        let nb_spec = Spec::new(pow2_at_least(
            nb_rate / 100.0 * dm as f64,
            4096 * dm,
            65536 * dm,
        ));
        let fine_dec = [
            Decimator::new(nb_rate, 1200.0, 3500.0),
            Decimator::new(nb_rate, 1200.0, 3500.0),
        ];
        let fine_rate = fine_dec[0].out_rate;
        let wb_n = pow2_at_least(rate / 1500.0, 1024, 16384);
        let ssb = Ssb::new(nb_rate);
        Qo100Receiver {
            rate,
            lo,
            inv,
            centre_if,
            rc,
            nb_ok,
            nb_rate,
            nb_use,
            nb_nco: Nco::new(rate, -nb_off),
            nb_dec,
            nb_spec,
            nb_acc: Vec::new(),
            nb_avg: Vec::new(),
            sr_acc: Vec::new(),
            nb_acc_n: 0,
            sr_n: 0,
            fine_on: false,
            fine_nco: [Nco::new(nb_rate, 0.0), Nco::new(nb_rate, 0.0)],
            fine_dec,
            fine_buf: [Vec::new(), Vec::new()],
            fine_rate,
            fine_spec: Spec::new(FINE_N),
            fine_pw: vec![0.0; FINE_N],
            last_pk: [Peak::default(); 2],
            epoch_ready: [false; 2],
            miss: 0,
            tr: BeaconTracker::default(),
            state: if nb_ok { 1 } else { 0 },
            corr_valid: false,
            lnb_err: 0.0,
            lock_start: 0.0,
            meas: 0,
            hist: Vec::new(),
            wb_n,
            wb_hop: (wb_n as u64).max((rate / 40.0) as u64),
            wb_skip: 0,
            wb_spec: Spec::new(wb_n),
            wb_acc: Vec::new(),
            wb_avg: Vec::new(),
            wb_acc_n: 0,
            ssb,
            aud: Vec::new(),
            aud_pow: 0.0,
            aud_n: 0,
            audio_db: -200.0,
            sq_floor: 0.0,
            sq_acc: 0.0,
            sq_n: 0,
            sq_open: false,
            sq_hold: 0,
            tmp: Vec::new(),
            mixed: Vec::new(),
            nb_s: Vec::new(),
            fine_s: Vec::new(),
            in_samples: 0,
            nb_count: 0,
            next_pub: 0,
            next_tab: 0.0,
            power: 0.0,
            n_power: 0,
            power_db: -200.0,
            beacons: Default::default(),
            signals: Vec::new(),
            datv: Vec::new(),
            nb_floor_db: -200.0,
            wb_ok: false,
            drift: None,
            events: Vec::new(),
            set,
        }
    }

    pub(super) fn restart(&mut self) {
        let set = self.set.clone();
        *self = Self::with_settings(self.rate, set);
    }

    pub(super) fn t_sec(&self) -> f64 {
        self.in_samples as f64 / self.rate
    }

    /// The correction applied now (Hz).
    pub fn corr(&self) -> f64 {
        if !self.set.auto_corr {
            0.0
        } else if self.corr_valid {
            self.lnb_err
        } else {
            self.set.seed
        }
    }

    /// The measured LNB error (actual LO - nominal), when there is one.
    pub fn lnb_error(&self) -> Option<f64> {
        self.corr_valid.then_some(self.lnb_err)
    }

    pub fn state(&self) -> u8 {
        self.state
    }

    pub fn signals(&self) -> &[Signal] {
        &self.signals
    }

    pub fn datv(&self) -> &[Datv] {
        &self.datv
    }

    pub fn beacons(&self) -> &[Beacon; 3] {
        &self.beacons
    }

    pub fn drift_hz_per_min(&self) -> Option<f64> {
        self.drift
    }

    pub(super) fn start_fine(&mut self, shift: f64) {
        let c = [
            LOW_BEACON_HZ + shift - NB_CENTRE_HZ,
            HIGH_BEACON_HZ + shift - NB_CENTRE_HZ,
        ];
        for i in 0..2 {
            self.fine_nco[i] = Nco::new(self.nb_rate, -c[i]);
            self.fine_dec[i].reset();
            self.fine_buf[i].clear();
            self.epoch_ready[i] = false;
        }
        self.fine_on = true;
        self.miss = 0;
    }

    pub(super) fn fine_centre(&self, i: usize) -> f64 {
        -self.fine_nco[i].frequency()
    }

    pub(super) fn epoch(&mut self, now: f64) {
        self.epoch_ready = [false; 2];
        let mut bm = [BeaconMeas::default(); 2];
        for i in 0..2 {
            bm[i].ok = self.last_pk[i].ok && self.last_pk[i].snr_db >= FINE_SNR_DB;
            bm[i].snr_db = self.last_pk[i].snr_db;
            let nom = if i == 1 {
                HIGH_BEACON_HZ
            } else {
                LOW_BEACON_HZ
            };
            bm[i].err_hz = nom - (NB_CENTRE_HZ + self.fine_centre(i) + self.last_pk[i].hz);
        }
        let took = self.tr.update(now, &bm);
        if took && self.tr.locked() {
            if self.state != 2 {
                if !self.corr_valid {
                    self.lock_start = now;
                }
                let e = self.tr.estimate();
                self.events.push(
                    Decode::new(
                        ModeId(ID),
                        format!(
                            "Beacons locked: LNB error {:+.3} kHz ({:+.3} ppm)",
                            e / 1e3,
                            e / self.lo * 1e6
                        ),
                    )
                    .field("event", "lock")
                    .field("lnb_error_hz", format!("{e:.1}"))
                    .field("lnb_error_ppm", format!("{:.4}", e / self.lo * 1e6)),
                );
            }
            self.state = 2;
            self.corr_valid = true;
            self.meas += 1;
            self.miss = 0;
            self.lnb_err = self.tr.value(now);
            self.hist.push((now, self.lnb_err));
            if self.hist.len() > 1500 {
                self.hist.drain(..300);
            }
            // keep each beacon near the middle of its fine channel
            if (0..2).any(|i| bm[i].ok && self.last_pk[i].hz.abs() > 300.0) {
                let e = self.tr.estimate();
                self.start_fine(-e);
            }
        } else {
            self.miss += 1;
            if self.miss >= MISS_MAX && self.state == 2 {
                self.state = 3;
                self.events.push(
                    Decode::new(ModeId(ID), "Beacons lost: keeping the last correction")
                        .field("event", "lost"),
                );
            }
            if self.miss >= if self.tr.locked() { DROP_MAX } else { MISS_MAX } {
                self.fine_on = false;
                self.sr_acc.clear();
                self.sr_n = 0;
            }
        }
    }

    pub(super) fn search(&mut self) {
        let bin = self.nb_rate / self.nb_spec.n as f64;
        let m: Vec<f64> = self
            .sr_acc
            .iter()
            .map(|v| v / self.sr_n.max(1) as f64)
            .collect();
        let max_shift = self.set.search.min(self.nb_use - 252e3).max(0.0);
        let f = find_beacons(
            &m,
            NB_CENTRE_HZ - (self.nb_spec.n / 2) as f64 * bin,
            bin,
            max_shift,
            12.0,
        );
        self.sr_acc.clear();
        self.sr_n = 0;
        if f.ok {
            log::debug!(
                "QO-100: beacons found {:+.1} kHz from nominal",
                f.shift_hz / 1e3
            );
            self.start_fine(f.shift_hz);
        }
    }

    /// One narrowband sample: the spectrum, the search, the fine channels.
    pub(super) fn nb_sample(&mut self, x: Complex32) {
        let n = self.nb_spec.n;
        self.nb_spec.buf.push(x);
        if self.nb_spec.buf.len() == n {
            let buf = std::mem::take(&mut self.nb_spec.buf);
            let mut acc = std::mem::take(&mut self.nb_acc);
            self.nb_spec.power(&buf, &mut acc);
            self.nb_acc = acc;
            self.nb_acc_n += 1;
            if !self.fine_on {
                if self.sr_acc.len() != n {
                    self.sr_acc = vec![0.0; n];
                }
                for i in 0..n {
                    self.sr_acc[i] +=
                        self.nb_spec.tmp[(i + n / 2) % n].norm_sqr() as f64 / self.nb_spec.wsum2;
                }
                self.sr_n += 1;
                if (self.sr_n * n) as f64 / self.nb_rate >= 0.5 {
                    self.search();
                }
            }
            self.nb_spec.buf = buf;
            self.nb_spec.buf.clear();
        }
        if self.fine_on {
            for i in 0..2 {
                if !self.fine_on {
                    break;
                }
                let v = x * self.fine_nco[i].next_sample();
                self.fine_s.clear();
                let one = [v];
                let mut fs = std::mem::take(&mut self.fine_s);
                self.fine_dec[i].process(&one, &mut fs);
                for &y in &fs {
                    self.fine_buf[i].push(y);
                    if self.fine_buf[i].len() < FINE_N {
                        continue;
                    }
                    self.fine_pw.iter_mut().for_each(|p| *p = 0.0);
                    let mut pw = std::mem::take(&mut self.fine_pw);
                    let b = std::mem::take(&mut self.fine_buf[i]);
                    self.fine_spec.power(&b, &mut pw);
                    self.fine_buf[i] = b;
                    self.fine_buf[i].drain(..FINE_N / 2);
                    self.last_pk[i] = strongest(
                        &pw,
                        self.fine_rate,
                        if self.state == 2 { 400.0 } else { 1000.0 },
                    );
                    self.fine_pw = pw;
                    self.epoch_ready[i] = true;
                    if self.epoch_ready[0] && self.epoch_ready[1] {
                        self.epoch(self.nb_count as f64 / self.nb_rate);
                    }
                }
                self.fine_s = fs;
            }
        }
    }

    pub(super) fn nb_feed(&mut self, x: &[Complex32], out_audio: &mut Vec<f32>) {
        if self.corr_valid && self.tr.locked() {
            self.lnb_err = self.tr.value(self.t_sec());
        }
        for &v in x {
            self.nb_count += 1;
            self.nb_sample(v);
        }
        if self.set.listen {
            let off = self.set.dial - self.corr() - NB_CENTRE_HZ;
            self.aud.clear();
            let mut aud = std::mem::take(&mut self.aud);
            self.ssb.feed(x, off, &mut aud);
            self.aud_pow += self.ssb.pow;
            self.aud_n += self.ssb.cnt;
            self.ssb.pow = 0.0;
            self.ssb.cnt = 0;
            if self.set.squelch {
                for v in aud.iter_mut() {
                    self.sq_acc += (*v as f64) * (*v as f64);
                    self.sq_n += 1;
                    if self.sq_n >= 4800 {
                        let bp = self.sq_acc / self.sq_n as f64;
                        self.sq_acc = 0.0;
                        self.sq_n = 0;
                        self.sq_floor = if self.sq_floor <= 0.0 {
                            bp
                        } else {
                            bp.min(self.sq_floor * 1.0003)
                        };
                        if bp > self.sq_floor * 4.0 + 1e-9 {
                            self.sq_open = true;
                            self.sq_hold = 4;
                        } else if self.sq_hold > 0 && bp > self.sq_floor * 2.5 {
                            self.sq_hold = 4;
                        } else if self.sq_hold > 0 {
                            self.sq_hold -= 1;
                        }
                        if self.sq_hold == 0 {
                            self.sq_open = false;
                        }
                    }
                    if !self.sq_open {
                        *v = 0.0;
                    }
                }
            }
            out_audio.extend_from_slice(&aud);
            self.aud = aud;
        }
    }

    pub(super) fn chunk(&mut self, x: &[Complex32], audio: &mut Vec<f32>) {
        let c = x.len();
        self.tmp.clear();
        self.mixed.clear();
        for &v0 in x {
            let mut v = if v0.re.is_finite() && v0.im.is_finite() {
                v0
            } else {
                Complex32::default()
            };
            if self.inv {
                v = v.conj();
            }
            self.power += v.norm_sqr() as f64;
            self.n_power += 1;
            self.tmp.push(v);
            if self.nb_ok {
                self.mixed.push(v * self.nb_nco.next_sample());
            }
        }
        // wideband: one block of wb_n every wb_hop samples
        let mut k = 0;
        while k < c {
            if self.wb_skip > 0 {
                let s = (self.wb_skip as usize).min(c - k);
                self.wb_skip -= s as u64;
                k += s;
                continue;
            }
            let take = (c - k).min(self.wb_n - self.wb_spec.buf.len());
            self.wb_spec.buf.extend_from_slice(&self.tmp[k..k + take]);
            k += take;
            if self.wb_spec.buf.len() == self.wb_n {
                let buf = std::mem::take(&mut self.wb_spec.buf);
                let mut acc = std::mem::take(&mut self.wb_acc);
                self.wb_spec.power(&buf, &mut acc);
                self.wb_acc = acc;
                self.wb_acc_n += 1;
                self.wb_spec.buf = buf;
                self.wb_spec.buf.clear();
                self.wb_skip = self.wb_hop - self.wb_n as u64;
            }
        }
        if self.nb_ok {
            self.nb_s.clear();
            let mixed = std::mem::take(&mut self.mixed);
            let mut nb = std::mem::take(&mut self.nb_s);
            self.nb_dec.process(&mixed, &mut nb);
            self.mixed = mixed;
            self.nb_feed(&nb, audio);
            self.nb_s = nb;
        }
        self.in_samples += c as u64;
        if self.in_samples >= self.next_pub {
            self.next_pub = self.in_samples + (self.rate / 10.0) as u64;
            self.publish();
        }
    }
}
