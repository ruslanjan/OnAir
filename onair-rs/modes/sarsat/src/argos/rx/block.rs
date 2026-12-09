// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ArgosReceiver {
    pub fn new(mode: ModeId) -> Self {
        let hann = |n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
                .collect()
        };
        ArgosReceiver {
            mode,
            link_set: 0,
            link: 0,
            dial: 0.0,
            ring: vec![Complex32::default(); RING],
            n128: 0,
            win: hann(BLOCK),
            fft: FftBox::new(BLOCK),
            buf: vec![Complex32::default(); BLOCK],
            bg: vec![0.0; BLOCK],
            warm: 0,
            active: false,
            miss: 0,
            dets: 0,
            cand_run: 0,
            cand_pk: 0,
            cand_start: 0,
            first_block_start: 0,
            peaks: Vec::new(),
            peak_snr: -200.0,
            peak_level: -200.0,
            half: None,
            n64: 0,
            locked: false,
            acq_buf: Vec::with_capacity(ACQ_N),
            acq_mag: vec![0.0; ACQ_N],
            acq_half: vec![0.0; ACQ_N],
            acq_count: 0,
            acq_fft: FftBox::new(ACQ_N),
            acq_win: hann(ACQ_N),
            th: 0.0,
            om: 0.0,
            coh_sum: Cd::new(0.0, 0.0),
            coh_mag: 0.0,
            coh_n: 0,
            bad_win: 0,
            blk: Vec::new(),
            alpha_prev: 0.0,
            have_alpha: false,
            sb: VecDeque::new(),
            sb_base: 0,
            bit_pos: -1.0,
            prev_bit: 0,
            dfr: Default::default(),
            dl_cnr_db: 0.0,
            dl_bits: 0,
            dl_coding: -1,
            ptts: Vec::new(),
            bursts: 0,
            other_bursts: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            level_db: -200.0,
            last_text: String::new(),
            dirty: false,
        }
    }

    /// 0 automatic (from the tuning), 1 uplink, 2 downlink.
    pub fn set_link(&mut self, l: u8) {
        self.link_set = l.min(2);
        self.choose_link();
    }

    pub(super) fn choose_link(&mut self) {
        let l = match self.link_set {
            1 => 0,
            2 => 1,
            _ => (self.dial > 430e6) as u8,
        };
        if l != self.link {
            self.link = l;
            self.reset_state();
        }
    }

    pub(super) fn reset_state(&mut self) {
        self.n128 = 0;
        self.bg.fill(0.0);
        self.warm = 0;
        self.active = false;
        self.miss = 0;
        self.dets = 0;
        self.peaks.clear();
        self.cand_run = 0;
        self.half = None;
        self.n64 = 0;
        self.unlock();
        self.dfr = Default::default();
    }

    pub(super) fn unlock(&mut self) {
        self.locked = false;
        self.acq_buf.clear();
        self.acq_mag.fill(0.0);
        self.acq_half.fill(0.0);
        self.acq_count = 0;
        self.blk.clear();
        self.sb.clear();
        self.sb_base = self.n64;
        self.bit_pos = -1.0;
        self.have_alpha = false;
        self.coh_sum = Cd::new(0.0, 0.0);
        self.coh_mag = 0.0;
        self.coh_n = 0;
        self.bad_win = 0;
    }

    pub(super) fn add_ptt(&mut self, m: &A2Message, t: f64, f: f64) {
        let mut p = match self.ptts.iter().position(|p| p.id == m.id) {
            Some(i) => self.ptts.remove(i),
            None => Ptt {
                id: m.id,
                id_hex: m.id_hex.clone(),
                count: 0,
                last_data: String::new(),
                freq: Vec::new(),
                drift_hz_per_min: 0.0,
            },
        };
        p.count += 1;
        p.last_data = hex(&m.data);
        p.freq.push((t, f));
        if p.freq.len() > FREQ_MAX {
            p.freq.remove(0);
        }
        p.drift_hz_per_min = 0.0;
        if p.freq.len() >= 2 {
            let k = p.freq.len() as f64;
            let (mut st, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
            for &(t, f) in &p.freq {
                st += t;
                sf += f;
                stt += t * t;
                stf += t * f;
            }
            let den = k * stt - st * st;
            if den > 1e-9 {
                p.drift_hz_per_min = 60.0 * (k * stf - st * sf) / den;
            }
        }
        self.ptts.insert(0, p);
        self.ptts.truncate(PTT_MAX);
        self.dirty = true;
    }

    pub(super) fn finish_burst(&mut self, out: &mut RxOutput) {
        self.active = false;
        if self.dets >= 4 && self.peak_snr >= 10.0 && !self.peaks.is_empty() {
            self.bursts += 1;
            let start = self.first_block_start.saturating_sub(16_384);
            let from =
                if self.n128 > (RING - 4096) as u64 && start < self.n128 - (RING - 4096) as u64 {
                    self.n128 - (RING - 4096) as u64
                } else {
                    start
                };
            let mut pk: Vec<f64> = self.peaks.iter().take(4).copied().collect();
            pk.sort_by(|a, b| a.total_cmp(b));
            let carrier = pk[pk.len() / 2];
            let mut y = Vec::with_capacity(((self.n128 - from) / 4 + 1) as usize);
            {
                let st = Cd::from_polar(1.0, -2.0 * PI * carrier / RATE);
                let mut lo = Cd::new(1.0, 0.0);
                let mut acc = Cd::new(0.0, 0.0);
                for (j, i) in (from..self.n128).enumerate() {
                    let v = self.ring[(i % RING as u64) as usize];
                    acc += Cd::new(v.re as f64, v.im as f64) * lo;
                    lo *= st;
                    if j & 1023 == 1023 {
                        lo /= lo.norm();
                    }
                    if j & 3 == 3 {
                        y.push(Complex32::new(
                            (acc.re * 0.25) as f32,
                            (acc.im * 0.25) as f32,
                        ));
                        acc = Cd::new(0.0, 0.0);
                    }
                }
            }
            let hint = ((self.first_block_start - from) / 4) as usize;
            let (got, r) = demod_uplink_burst(&y, Some(hint));
            let t = from as f64 / RATE;
            let msg = if got { parse_a2(&r.bits) } else { None };
            if let Some(m) = msg {
                self.blocks_ok += 1;
                self.add_ptt(&m, t, carrier);
                let drift = self.ptts.first().map_or(0.0, |p| p.drift_hz_per_min);
                self.last_text = format!("Argos PTT {}, {} data bits", m.id_hex, m.data_bits);
                out.decodes.push(
                    Decode::new(
                        self.mode,
                        format!(
                            "Argos PTT {}: {} data bits {}",
                            m.id_hex,
                            m.data_bits,
                            hex(&m.data)
                        ),
                    )
                    .field("link", "uplink PTT-A2")
                    .field("platform_id", &m.id_hex)
                    .field("id20", format!("{:05X}", m.id20))
                    .field("length_field", m.len_field)
                    .field("sync", &m.sync_hex)
                    .field("data_bits", m.data_bits)
                    .field("data_hex", hex(&m.data))
                    .field("carrier_hz", format!("{carrier:+.0}"))
                    .field("snr_db", format!("{:.1}", self.peak_snr))
                    .field("carrier_ms", format!("{:.0}", r.carrier_ms))
                    .field("quality", format!("{:.2}", r.quality))
                    .field("drift_hz_per_min", format!("{drift:.1}"))
                    .field("raw_hex", &m.raw_hex),
                );
            } else if r.kind == 2 {
                self.other_bursts += 1;
                self.blocks_bad += 1;
                self.last_text = format!("Argos burst {carrier:+.0} Hz (not A2)");
                self.dirty = true;
            } else {
                self.blocks_bad += 1;
            }
            self.cfo_hz = carrier;
            self.snr_db = self.peak_snr;
        }
        self.peaks.clear();
        self.dets = 0;
        self.peak_snr = -200.0;
        self.peak_level = -200.0;
    }

    pub(super) fn block(&mut self, out: &mut RxOutput) {
        let base = self.n128 - BLOCK as u64;
        let mut pw = 0.0f64;
        for i in 0..BLOCK {
            let v = self.ring[((base + i as u64) % RING as u64) as usize];
            pw += v.norm_sqr() as f64;
            self.buf[i] = v * self.win[i];
        }
        self.fft.forward(&mut self.buf);
        let p: Vec<f32> = self.buf.iter().map(|v| v.norm_sqr()).collect();
        let kmax = (46_000.0 / RATE * BLOCK as f64) as usize;
        let allowed = |k: usize| k <= kmax || k >= BLOCK - kmax;
        let mut sel: Vec<f32> = (0..BLOCK).filter(|&k| allowed(k)).map(|k| p[k]).collect();
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-20);
        let level = 10.0 * ((pw / BLOCK as f64) as f32 + 1e-12).log10();
        let (mut pk, mut pmax) = (0usize, 0.0f32);
        for k in 0..BLOCK {
            if allowed(k) && p[k] > pmax && p[k] > 6.0 * self.bg[k] {
                pmax = p[k];
                pk = k;
            }
        }
        let bin_of = |k: usize| {
            if k < BLOCK / 2 {
                k as f64
            } else {
                k as f64 - BLOCK as f64
            }
        };
        let strong = self.warm >= 12 && pmax >= 30.0 * med && pmax.is_finite();
        let mut det = strong;
        if !strong && self.warm >= 12 && pmax >= WEAK_LINE * med && pmax.is_finite() {
            let dk = pk.abs_diff(self.cand_pk);
            let near = dk.min(BLOCK - dk) <= 2;
            if self.cand_run > 0 && near {
                self.cand_run += 1;
            } else {
                self.cand_run = 1;
                self.cand_start = base;
            }
            self.cand_pk = pk;
            let near_burst = self.active
                && self
                    .peaks
                    .last()
                    .is_some_and(|&f| (bin_of(pk) - f / RATE * BLOCK as f64).abs() <= 3.0);
            if self.cand_run >= 3 || near_burst {
                det = true;
            }
        } else if !strong {
            self.cand_run = 0;
        }
        let mut snr = -200.0f32;
        let mut f = 0.0;
        if det {
            let a = (pk + BLOCK - 1) % BLOCK;
            let c = (pk + 1) % BLOCK;
            f = (bin_of(pk) + parabolic(p[a] as f64, p[pk] as f64, p[c] as f64, 1.0)) * RATE
                / BLOCK as f64;
            let nm = med / std::f32::consts::LN_2;
            snr = 10.0
                * ((p[a] + p[pk] + p[c] - 3.0 * nm) / (1.5 * nm))
                    .max(1e-3)
                    .log10();
        }
        if det && !strong && self.cand_run >= 3 && !self.active {
            self.active = true;
            self.first_block_start = self.cand_start;
            self.miss = 0;
            self.dets = self.cand_run - 1;
            self.peak_snr = -200.0;
            self.peak_level = -200.0;
            self.peaks = vec![f; (self.cand_run - 1) as usize];
        }
        if det {
            if !self.active {
                self.active = true;
                self.first_block_start = base;
                self.miss = 0;
                self.dets = 0;
                self.peak_snr = -200.0;
                self.peak_level = -200.0;
                self.peaks.clear();
            }
            self.miss = 0;
            self.dets += 1;
            self.peaks.push(f);
            self.peak_snr = self.peak_snr.max(snr);
            self.peak_level = self.peak_level.max(level);
        } else if self.active {
            self.miss += 1;
        }
        if self.active
            && (self.miss >= 6 || self.n128 - self.first_block_start > (1.3 * RATE) as u64)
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

    // ------------------------------------------------------------ downlink
    pub(super) fn acquire(&mut self, v: Complex32) {
        self.acq_buf.push(v);
        if self.acq_buf.len() < ACQ_N {
            return;
        }
        let mut z: Vec<Complex32> = (0..ACQ_N)
            .map(|i| self.acq_buf[i] * self.acq_buf[i] * self.acq_win[i])
            .collect();
        self.acq_fft.forward(&mut z);
        for k in 0..ACQ_N {
            self.acq_mag[k] += z[k].norm_sqr();
        }
        self.acq_buf.clear();
        self.acq_count += 1;
        if self.acq_count == ACQ_AVG / 2 {
            self.acq_half.copy_from_slice(&self.acq_mag);
        }
        if self.acq_count < ACQ_AVG {
            return;
        }
        self.acq_count = 0;
        let kmax = (28_000.0 / DL * ACQ_N as f64) as i64;
        let mut sel = Vec::new();
        let (mut best, mut bm) = (0i64, 0.0f32);
        for d in -kmax..=kmax {
            let m = self.acq_mag[d.rem_euclid(ACQ_N as i64) as usize];
            sel.push(m);
            if m > bm {
                bm = m;
                best = d;
            }
        }
        let sl = sel.len() / 2;
        let med = nth(&mut sel, sl).max(1e-30);
        self.dl_cnr_db = 10.0 * (bm / med).max(1e-30).log10();
        if bm >= ACQ_THRESHOLD * med && bm.is_finite() {
            let a = self.acq_mag[(best - 1).rem_euclid(ACQ_N as i64) as usize];
            let c = self.acq_mag[(best + 1).rem_euclid(ACQ_N as i64) as usize];
            let mut f2 =
                (best as f64 + parabolic(a as f64, bm as f64, c as f64, 1.0)) * DL / ACQ_N as f64;
            // Not in the C++: the line of the first and of the second half of the average give the Doppler rate, and the
            // frequency is carried forward to now (the average is centred half a window back). Without this the loop does not
            // pull in when the Doppler moves by more than about 20 Hz/s.
            let at = |m: &dyn Fn(usize) -> f32| -> f64 {
                let (mut bk, mut bv) = (best, 0.0f32);
                for d in best - 3..=best + 3 {
                    let v = m(d.rem_euclid(ACQ_N as i64) as usize);
                    if v > bv {
                        bv = v;
                        bk = d;
                    }
                }
                let g = |d: i64| m(d.rem_euclid(ACQ_N as i64) as usize) as f64;
                (bk as f64 + parabolic(g(bk - 1), g(bk), g(bk + 1), 1.0)) * DL / ACQ_N as f64
            };
            let fa = at(&|k| self.acq_half[k]);
            let fb = at(&|k| self.acq_mag[k] - self.acq_half[k]);
            let half_sec = (ACQ_N as u32 * ACQ_AVG / 2) as f64 / DL;
            let rate2 = (fb - fa) / half_sec;
            if rate2.abs() < 2.0 * 400.0 && (fb - f2).abs() < 100.0 {
                f2 = fb + rate2 * half_sec / 2.0;
            }
            self.om = 2.0 * PI * (f2 / 2.0) / DL;
            self.th = 0.0;
            self.locked = true;
            self.blk.clear();
            self.sb.clear();
            self.sb_base = self.n64;
            self.bit_pos = -1.0;
            self.have_alpha = false;
            self.coh_sum = Cd::new(0.0, 0.0);
            self.coh_mag = 0.0;
            self.coh_n = 0;
            self.bad_win = 0;
        }
        self.acq_mag.fill(0.0);
        self.acq_half.fill(0.0);
    }
}
