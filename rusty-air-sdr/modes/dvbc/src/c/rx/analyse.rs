// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DvbcDemod {
    pub fn new(fs: f64) -> Self {
        DvbcDemod {
            fs: if fs.is_finite() && fs > 0.0 { fs } else { 10e6 },
            manual_rs: 0.0,
            qam_set: None,
            annex_c: false,
            stage: Stage::Acq,
            processed: 0,
            acq: Vec::new(),
            cfo_coarse: 0.0,
            rs: 0.0,
            rs_measured: 0.0,
            width: 0.0,
            rs_nominal: 0.0,
            used_manual: false,
            fail_cycles: 0,
            note: String::new(),
            psd: Vec::new(),
            nco_ph: 0.0,
            nco_step: 0.0,
            dc: (0.0, 0.0),
            hb: Vec::new(),
            tau: 0.0,
            sps: 1.44,
            k: 12,
            taps: Vec::new(),
            tnu: 0.0,
            strobe: true,
            prev_strobe: Complex32::new(0.0, 0.0),
            mid: Complex32::new(0.0, 0.0),
            agc_p: 0.0,
            agc_n: 0,
            u: [Complex32::new(0.0, 0.0); 2 * TAPS],
            upos: 0,
            adapt_tick: false,
            w: [Complex32::new(0.0, 0.0); TAPS],
            w_cma: [Complex32::new(0.0, 0.0); TAPS],
            stage_syms: 0,
            theta: 0.0,
            nu: 0.0,
            nu0: 0.0,
            theta0: 0.0,
            zbuf: Vec::new(),
            qam: 2,
            trial_orders: Vec::new(),
            trial_idx: 0,
            inv: false,
            dm: [Demapper::new(2), Demapper::new(2)],
            tb: [Vec::new(), Vec::new()],
            err_p: 0.0,
            sig_p: 1.0,
            cells: Vec::new(),
            cell_pos: 0,
            ph_buf: Vec::new(),
            epoch: 0,
            bits: Vec::new(),
            after: Vec::new(),
            deint: ConvInterleaver::new(true),
            warm: 0,
            group_idx: 0,
            consec_bad: 0,
            resync: false,
            bad_resyncs: 0,
            rs_bits: Vec::new(),
            have_group: false,
            rs_clean: 0,
            rs_corr: 0,
            rs_fail: 0,
            packets: 0,
            packets_bad: 0,
            reacq: 0,
            byte_err: 0.0,
            lost: false,
            log: Vec::new(),
        }
    }

    /// The symbol rate to use (0 = measure it; a manual rate that does not lock gives way to the measured one).
    pub fn set_symbol_rate(&mut self, hz: f64) {
        let hz = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
        if hz != self.manual_rs {
            self.manual_rs = hz;
            self.reset();
        }
    }
    pub fn set_qam(&mut self, q: Option<usize>) {
        let q = q.map(|v| v.min(4));
        if q != self.qam_set {
            self.qam_set = q;
            self.reset();
        }
    }
    pub fn set_annex_c(&mut self, c: bool) {
        if c != self.annex_c {
            self.annex_c = c;
            self.reset();
        }
    }

    pub fn reset(&mut self) {
        let (fs, m, q, c) = (self.fs, self.manual_rs, self.qam_set, self.annex_c);
        let reacq = self.reacq;
        *self = DvbcDemod::new(fs);
        self.manual_rs = m;
        self.qam_set = q;
        self.annex_c = c;
        self.reacq = reacq;
    }

    pub fn locked(&self) -> bool {
        self.stage == Stage::Locked
    }

    pub(super) fn mer(&self) -> f32 {
        if self.err_p > 0.0 {
            (10.0 * (self.sig_p / self.err_p).log10()) as f32
        } else {
            0.0
        }
    }

    pub(super) fn log(&mut self, s: String) {
        if self.log.len() < 64 {
            self.log.push(s);
        }
    }

    pub(super) fn cn(&self) -> &'static Constellation {
        constellation(self.qam)
    }

    // ---------------------------------------------------------------- acquisition
    pub(super) fn analyse(&mut self) {
        const N: usize = 4096;
        let mut f = Fft::new(N);
        let mut p = vec![0f64; N];
        let mut b = vec![Complex32::new(0.0, 0.0); N];
        let nb = self.acq.len() / N;
        for k in 0..nb {
            for i in 0..N {
                let wnd = 0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos();
                b[i] = self.acq[k * N + i] * wnd as f32;
            }
            f.forward(&mut b);
            for i in 0..N {
                p[(i + N / 2) % N] += b[i].norm_sqr() as f64;
            }
        }
        {
            // bridge the radio's DC spike
            let mut side = 0.0;
            for j in 4..=8 {
                side += p[N / 2 - j] + p[N / 2 + j];
            }
            side /= 10.0;
            if p[N / 2] > 4.0 * side {
                for j in N / 2 - 3..=N / 2 + 3 {
                    p[j] = side;
                }
            }
        }
        let mut sm = vec![0f64; N];
        for i in 0..N {
            let (mut s, mut c) = (0.0, 0);
            for j in i.saturating_sub(16)..(i + 17).min(N) {
                s += p[j];
                c += 1;
            }
            sm[i] = 10.0 * (s / c as f64 + 1e-30).log10();
        }
        let mx = sm[N / 20..N - N / 20]
            .iter()
            .cloned()
            .fold(f64::MIN, f64::max);
        let mn = sm.iter().cloned().fold(f64::MAX, f64::min);
        self.psd = vec![f32::MIN; N / 4];
        for i in 0..N {
            let v = (sm[i] - mx) as f32;
            self.psd[i / 4] = self.psd[i / 4].max(v);
        }
        if !(mx - mn >= 6.0) {
            self.note = "no carrier in the spectrum".into();
            self.fail_cycles += 1;
            return;
        }
        // width and centre from the area of the carrier over the floor
        let floor_lin = 10f64.powf(mn / 10.0);
        let mut top = Vec::new();
        let (mut area, mut mom) = (0.0, 0.0);
        for i in 0..N {
            if sm[i] < mn + 6.0 {
                continue;
            }
            let ex = 10f64.powf(sm[i] / 10.0) - floor_lin;
            area += ex;
            mom += ex * i as f64;
            if sm[i] > mx - 10.0 {
                top.push(ex);
            }
        }
        top.sort_by(|a, b| a.total_cmp(b));
        let (a0, a1) = (top.len() / 4, top.len() * 3 / 4);
        let plateau = top[a0..a1].iter().sum::<f64>() / (a1 - a0).max(1) as f64;
        let bin_hz = self.fs / N as f64;
        self.width = area / (plateau + 1e-30) * bin_hz;
        self.cfo_coarse = (mom / (area + 1e-30) - (N / 2) as f64) * bin_hz;
        {
            // neighbouring channels: the -10 dB edges of the carrier itself
            let roll_off = if self.annex_c { 0.13 } else { 0.15 };
            let k10 = 1.0 - roll_off + 2.0 * roll_off * (-0.8f64).acos() / PI;
            let half = 10.0 * (plateau + floor_lin).log10() - 10.0;
            let c0 = ((N / 2) as f64 + self.cfo_coarse / bin_hz).round();
            let c0 = if c0.is_finite() {
                c0.clamp(1.0, (N - 2) as f64) as usize
            } else {
                N / 2
            };
            if sm[c0] > half {
                let edge = |dir: isize| -> f64 {
                    let (mut i, mut below, mut last) = (c0 as isize, 0, c0 as isize);
                    while i + dir > 0 && i + dir < N as isize - 1 && below < 24 {
                        i += dir;
                        if sm[i as usize] > half {
                            below = 0;
                            last = i;
                        } else {
                            below += 1;
                        }
                    }
                    let a = sm[last as usize];
                    let b = sm[(last + dir) as usize];
                    last as f64 + dir as f64 * (a - half) / (a - b).max(1e-9)
                };
                let lo = edge(-1);
                let hi = edge(1);
                let w10 = (hi - lo) * bin_hz / k10;
                if w10 > 0.3e6 && w10 < 0.92 * self.width {
                    self.width = w10;
                    self.cfo_coarse = ((lo + hi) / 2.0 - (N / 2) as f64) * bin_hz;
                }
            }
        }
        // the symbol rate line of the squared envelope
        let mut g = Fft::new(ACQ_N);
        let mut pe = vec![0f64; ACQ_N];
        let mut e = vec![Complex32::new(0.0, 0.0); ACQ_N];
        for k in 0..ACQ_BLOCKS {
            let blk = &self.acq[k * ACQ_N..(k + 1) * ACQ_N];
            let mean = blk.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / ACQ_N as f64;
            for (o, v) in e.iter_mut().zip(blk) {
                *o = Complex32::new((v.norm_sqr() as f64 - mean) as f32, 0.0);
            }
            g.forward(&mut e);
            for (a, v) in pe.iter_mut().zip(&e) {
                *a += v.norm_sqr() as f64;
            }
        }
        let bin_e = self.fs / ACQ_N as f64;
        let mut cands: Vec<f64> = Vec::new();
        {
            let b0 = (0.3e6 / bin_e) as usize;
            let b1 = ACQ_N / 2 - 2;
            let mut cs = vec![0f64; ACQ_N / 2 + 1];
            for i in 0..ACQ_N / 2 {
                cs[i + 1] = cs[i] + pe[i];
            }
            const R: usize = 256;
            let mut ratio = vec![0f64; ACQ_N / 2];
            for i in b0..b1 {
                let l = i.saturating_sub(R);
                let h = (i + R).min(ACQ_N / 2);
                let bg = (cs[h] - cs[l] - pe[i]) / (h - l - 1) as f64;
                ratio[i] = pe[i] / (bg + 1e-30);
            }
            let mut fit: Vec<(f64, f64)> = Vec::new();
            for i in b0 + 1..b1 - 1 {
                if ratio[i] < 30.0 || pe[i] < pe[i - 1] || pe[i] < pe[i + 1] {
                    continue;
                }
                let (a, m, c) = (pe[i - 1].sqrt(), pe[i].sqrt(), pe[i + 1].sqrt());
                let den = a - 2.0 * m + c;
                let d = if den.abs() > 1e-30 {
                    0.5 * (a - c) / den
                } else {
                    0.0
                };
                let fl = (i as f64 + d) * bin_e;
                for c in [fl, self.fs - fl, self.fs + fl] {
                    if (c - self.width).abs() < 0.2 * self.width && c < self.fs * 0.95 {
                        let mut r = ratio[i];
                        if STD_RATES.iter().any(|s| (c / s - 1.0).abs() < 3e-4) {
                            r *= 1000.0;
                        }
                        fit.push((r, c));
                    }
                }
            }
            fit.sort_by(|a, b| b.0.total_cmp(&a.0));
            cands.extend(fit.iter().take(8).map(|f| f.1));
            let mut near: Vec<f64> = STD_RATES
                .iter()
                .cloned()
                .filter(|r| (r - self.width).abs() < 0.15 * self.width && *r < self.fs * 0.95)
                .collect();
            near.sort_by(|x, y| (x - self.width).abs().total_cmp(&(y - self.width).abs()));
            for r in near {
                if !cands.iter().any(|c| (c / r - 1.0).abs() < 3e-4) {
                    cands.push(r);
                }
            }
            if cands.is_empty() {
                cands.push(self.width);
            }
        }
        let man = self.manual_rs;
        if man > 0.0 && (self.fail_cycles < 2 || self.fail_cycles.is_multiple_of(2)) {
            self.rs = man;
            self.used_manual = true;
            self.rs_measured = cands[0];
            if self.fail_cycles >= 2 {
                self.note = if (self.rs_measured / man - 1.0).abs() > 0.01 {
                    "no lock at the manual symbol rate (the measured one differs: check it)".into()
                } else {
                    "no lock at the manual symbol rate: the signal may be too weak or noisy for this QAM order".into()
                };
            }
        } else {
            self.used_manual = false;
            let idx = if man > 0.0 {
                (self.fail_cycles.saturating_sub(2)) / 2
            } else {
                self.fail_cycles
            };
            self.rs = cands[idx % cands.len()];
            self.rs_measured = self.rs;
        }
        self.rs_nominal = self.rs;
        if !(self.rs >= 0.5e6 && self.rs <= self.fs * 0.95) {
            self.note = "symbol rate not usable for this input rate".into();
            self.fail_cycles += 1;
            return;
        }
        self.start_front();
        let m = format!(
            "carrier {:+.1} kHz, width {:.3} MHz, symbol rate line {:.4} Msym/s, using {:.4} Msym/s{}",
            self.cfo_coarse / 1e3,
            self.width / 1e6,
            self.rs_measured / 1e6,
            self.rs / 1e6,
            if self.used_manual { " (manual)" } else { "" }
        );
        self.log(m);
        self.stage = Stage::Cma;
        self.stage_syms = 0;
    }

    pub(super) fn start_front(&mut self) {
        let beta = if self.annex_c { 0.13 } else { 0.15 };
        self.sps = self.fs / self.rs;
        self.k = (8.0f64 * self.sps).ceil() as usize;
        let l = 2 * self.k;
        self.taps = vec![0f32; PHASES * l];
        for p in 0..PHASES {
            for j in 0..l {
                self.taps[p * l + j] = rrc(
                    (p as f64 / PHASES as f64 + self.k as f64 - 1.0 - j as f64) / self.sps,
                    beta,
                ) as f32;
            }
        }
        self.nco_step = -2.0 * PI * self.cfo_coarse / self.fs;
        self.hb.clear();
        self.tau = self.k as f64;
        self.tnu = 0.0;
        self.strobe = true;
        self.agc_p = 0.0;
        self.agc_n = 0;
        self.u = [Complex32::new(0.0, 0.0); 2 * TAPS];
        self.upos = 0;
        self.w = [Complex32::new(0.0, 0.0); TAPS];
        self.w[MAIN] = Complex32::new(1.0, 0.0);
        self.zbuf.clear();
        self.ph_buf.clear();
        self.theta = 0.0;
        self.nu = 0.0;
    }

    pub(super) fn back_to_acq(&mut self) {
        self.fail_cycles += 1;
        self.reacq += 1;
        self.stage = Stage::Acq;
        self.acq.clear();
        self.ph_buf.clear();
        self.zbuf.clear();
        self.epoch += 1;
    }
}
