// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DvbcDemod {
    // ---------------------------------------------------------------- per symbol
    pub(super) fn on_symbol(&mut self, out: &mut Vec<RxOut>) {
        let win = &self.u[self.upos..self.upos + TAPS];
        let mut z = Complex32::new(0.0, 0.0);
        for (a, b) in self.w.iter().zip(win) {
            z += a * b;
        }
        self.stage_syms += 1;
        let mu = if self.stage_syms < 120_000 {
            4e-4f32
        } else if self.stage_syms < 250_000 {
            1e-4
        } else {
            3e-5
        };
        if self.stage == Stage::Cma || self.stage == Stage::Freq {
            if self.stage == Stage::Cma {
                let e = z * (z.norm_sqr() - 1.36) * mu;
                for (w, x) in self.w.iter_mut().zip(win) {
                    *w -= e * x.conj();
                }
                if self.stage_syms >= CMA_SYMS {
                    self.stage = Stage::Freq;
                    self.stage_syms = 0;
                    self.zbuf.clear();
                }
            } else {
                self.zbuf.push(z);
                if self.zbuf.len() == FREQ_B * FREQ_N {
                    self.estimate_freq();
                }
            }
            return;
        }
        // decision directed
        let rot = Complex32::new(self.theta.cos() as f32, -(self.theta.sin() as f32));
        let zr = z * rot;
        let c = self.cn();
        let d = c.pts[c.decide(zr)];
        let err = zr - d;
        let locked = self.stage == Stage::Locked;
        let mud = if locked { 1.5e-4f32 } else { 3e-4 };
        let eb = err * rot.conj();
        self.adapt_tick = !self.adapt_tick;
        if !locked || self.adapt_tick {
            let step = eb * if locked { 2.0 * mud } else { mud };
            for (w, x) in self.w.iter_mut().zip(win) {
                *w -= step * x.conj();
            }
        }
        let ph = (zr * d.conj()).im as f64 / (d.norm_sqr() as f64 + 1e-9);
        self.theta = wrap(self.theta + self.nu + 0.01 * ph);
        self.nu += 1e-5 * ph;
        self.ph_buf.push(zr);
        if self.ph_buf.len() >= PH_BLOCK + 2 * PH_MARGIN {
            self.smooth_phase(out);
        }
    }

    /// The phase of every symbol measured again from its neighbours' decisions (both sides, itself left out), three
    /// times over, before the symbols are decided for the outer decoder (phase noise of real tuners).
    pub(super) fn smooth_phase(&mut self, out: &mut Vec<RxOut>) {
        let c = self.cn();
        let n = self.ph_buf.len();
        let p = std::mem::take(&mut self.ph_buf);
        let mut o = p.clone();
        let mut g = vec![Complex32::new(0.0, 0.0); n];
        let h = PH_KW.len();
        for _ in 0..3 {
            for i in 0..n {
                let d = c.pts[c.decide(o[i])];
                g[i] = p[i] * d.conj();
            }
            for i in 0..n {
                let mut a = Complex32::new(0.0, 0.0);
                for k in 1..=h {
                    if i >= k {
                        a += g[i - k] * PH_KW[k - 1];
                    }
                    if i + k < n {
                        a += g[i + k] * PH_KW[k - 1];
                    }
                }
                let a2 = a.norm_sqr();
                o[i] = if a2 > 0.0 {
                    p[i] * a.conj() / a2.sqrt()
                } else {
                    p[i]
                };
            }
        }
        let epoch = self.epoch;
        for &zr in &o[PH_MARGIN..PH_MARGIN + PH_BLOCK] {
            self.decided(zr, out);
            if self.epoch != epoch {
                return; // a stage change dropped the block
            }
        }
        self.ph_buf = p;
        self.ph_buf.drain(..PH_BLOCK);
    }

    pub(super) fn decided(&mut self, zr: Complex32, out: &mut Vec<RxOut>) {
        let c = self.cn();
        let sym = c.decide(zr);
        let d = c.pts[sym];
        self.err_p = 0.999 * self.err_p + 0.001 * (zr - d).norm_sqr() as f64;
        self.sig_p = 0.999 * self.sig_p + 0.001 * d.norm_sqr() as f64;
        if self.cells.len() < 2048 {
            self.cells.push(zr);
        } else {
            self.cells[self.cell_pos] = zr;
            self.cell_pos = (self.cell_pos + 1) % 2048;
        }
        match self.stage {
            Stage::Trial => {
                if self.stage_syms > DD_SYMS {
                    self.dm[0].push(sym, &mut self.tb[0]);
                    self.dm[1].push(c.decide(zr.conj()), &mut self.tb[1]);
                    if self.tb[0].len() >= 8 * 204 * (SYNC_BLOCKS + 2) {
                        self.trial_check();
                    }
                }
            }
            Stage::Locked => {
                let s = if self.inv { c.decide(zr.conj()) } else { sym };
                self.dm[0].push(s, &mut self.bits);
                if self.bits.len() >= 8 * 204 * 12 {
                    self.outer(out);
                }
            }
            _ => {}
        }
    }

    pub(super) fn estimate_freq(&mut self) {
        let mut f = Fft::new(FREQ_N);
        let mut v = vec![Complex32::new(0.0, 0.0); FREQ_N];
        let mut pw = vec![0f32; FREQ_N];
        for b in 0..FREQ_B {
            for i in 0..FREQ_N {
                let a = self.zbuf[b * FREQ_N + i] * self.zbuf[b * FREQ_N + i];
                v[i] = a * a;
            }
            f.forward(&mut v);
            for i in 0..FREQ_N {
                pw[i] += v[i].norm_sqr();
            }
        }
        let mut bi = 0;
        let mut bv = 0f32;
        for (i, &p) in pw.iter().enumerate() {
            if p > bv {
                bv = p;
                bi = i;
            }
        }
        let a = pw[(bi + FREQ_N - 1) % FREQ_N].sqrt() as f64;
        let m = pw[bi].sqrt() as f64;
        let cc = pw[(bi + 1) % FREQ_N].sqrt() as f64;
        let dd = 0.5 * (a - cc) / (a - 2.0 * m + cc);
        let k = if bi > FREQ_N / 2 {
            bi as f64 - FREQ_N as f64
        } else {
            bi as f64
        } + dd;
        self.nu0 = 2.0 * PI * k / FREQ_N as f64 / 4.0;
        let mut acc = Complex32::new(0.0, 0.0);
        let o = (FREQ_B - 1) * FREQ_N;
        for i in 0..FREQ_N {
            let a2 = self.zbuf[o + i] * self.zbuf[o + i];
            acc += a2 * a2 * Complex32::from_polar(1.0, (-4.0 * self.nu0 * i as f64) as f32);
        }
        self.theta0 = (acc.arg() as f64 - PI) / 4.0 + self.nu0 * FREQ_N as f64;
        if !self.nu0.is_finite() || !self.theta0.is_finite() {
            self.back_to_acq();
            return;
        }
        // move the frequency into the mixer
        {
            let dhz = self.nu0 * self.rs / (1.0 + self.tnu) / (2.0 * PI);
            let dw = -2.0 * PI * dhz / self.fs;
            let n0 = self.tau.floor().max(0.0) as usize;
            for k in n0..self.hb.len() {
                self.hb[k] *= Complex32::from_polar(1.0, (dw * (k - n0) as f64) as f32);
            }
            self.nco_ph =
                (self.nco_ph + dw * (self.hb.len().saturating_sub(n0)) as f64).rem_euclid(2.0 * PI);
            self.cfo_coarse += dhz;
            self.nco_step = -2.0 * PI * self.cfo_coarse / self.fs;
            self.nu0 = 0.0;
        }
        self.w_cma = self.w;
        self.zbuf.clear();
        self.trial_orders = match self.qam_set {
            Some(q) => vec![q],
            None => vec![4, 2, 0, 3, 1],
        };
        self.trial_idx = 0;
        self.start_trial();
    }

    pub(super) fn start_trial(&mut self) {
        self.qam = self.trial_orders[self.trial_idx];
        self.w = self.w_cma;
        self.theta = self.theta0;
        self.nu = self.nu0;
        self.dm = [Demapper::new(self.qam), Demapper::new(self.qam)];
        self.tb[0].clear();
        self.tb[1].clear();
        self.err_p = 0.0;
        self.sig_p = 1.0;
        self.ph_buf.clear();
        self.epoch += 1;
        self.stage = Stage::Trial;
        self.stage_syms = 0;
    }

    pub(super) fn trial_check(&mut self) {
        for v in 0..2 {
            let Some(off) = find_sync(&self.tb[v]) else {
                continue;
            };
            self.inv = v == 1;
            self.bits = self.tb[v][off..].to_vec();
            self.tb[0].clear();
            self.tb[1].clear();
            self.dm[0] = self.dm[v].clone();
            self.restart_outer();
            self.stage = Stage::Locked;
            self.fail_cycles = 0;
            self.note.clear();
            let m = format!(
                "{} locked{}, {:.4} Msym/s, MER {:.1} dB",
                qam_name(self.qam),
                if self.inv { " (spectrum inverted)" } else { "" },
                self.rs / (1.0 + self.tnu) / 1e6,
                self.mer()
            );
            self.log(m);
            return;
        }
        let m = format!(
            "no sync as {}: MER {:.1} dB, clock {:+.0} ppm, carrier {:+.0} Hz",
            qam_name(self.qam),
            self.mer(),
            -self.tnu * 1e6,
            self.nu * self.rs / (2.0 * PI)
        );
        self.log(m);
        self.trial_idx += 1;
        if self.trial_idx < self.trial_orders.len() {
            self.start_trial();
            return;
        }
        self.back_to_acq();
    }

    pub(super) fn restart_outer(&mut self) {
        self.deint = ConvInterleaver::new(true);
        self.warm = 12;
        self.have_group = false;
        self.after.clear();
        self.consec_bad = 0;
        self.resync = false;
        self.rs_bits.clear();
    }

    pub(super) fn outer(&mut self, out: &mut Vec<RxOut>) {
        if self.resync {
            self.rs_bits.append(&mut self.bits);
            if self.rs_bits.len() < 8 * 204 * (SYNC_BLOCKS + 4) {
                return;
            }
            self.resync = false;
            let Some(off) = find_sync(&self.rs_bits) else {
                self.rs_bits.clear();
                self.lost = true;
                return;
            };
            self.bits = self.rs_bits[off..].to_vec();
            self.rs_bits.clear();
            self.restart_outer();
            self.bad_resyncs += 1;
            if self.bad_resyncs > 3 {
                self.lost = true;
                return;
            }
            self.log("bytes re-aligned without losing the lock".into());
            out.push(RxOut::Loss);
        }
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let mut by = vec![0u8; nb];
        for (i, b) in by.iter_mut().enumerate() {
            let mut v = 0u8;
            for k in 0..8 {
                v = (v << 1) | self.bits[8 * i + k];
            }
            *b = v;
        }
        self.bits.drain(..nb * 8);
        self.deint.process(&mut by);
        self.after.extend_from_slice(&by);
        let ks = dispersal();
        let mut pos = 0;
        let (mut fixed, mut blocks_now) = (0u64, 0u64);
        while self.after.len() - pos >= 204 {
            let mut blk = [0u8; 204];
            blk.copy_from_slice(&self.after[pos..pos + 204]);
            pos += 204;
            if self.warm > 0 {
                self.warm -= 1;
                continue;
            }
            let r = RS.decode(&mut blk, true);
            blocks_now += 1;
            let mut pkt = [0u8; 188];
            pkt.copy_from_slice(&blk[..188]);
            if r < 0 {
                self.rs_fail += 1;
                self.consec_bad += 1;
            } else {
                self.consec_bad = 0;
                self.bad_resyncs = 0;
                if r == 0 {
                    self.rs_clean += 1;
                } else {
                    self.rs_corr += 1;
                    fixed += r as u64;
                }
            }
            if r >= 0 && pkt[0] == 0xB8 {
                self.group_idx = 0;
                self.have_group = true;
            } else if self.have_group {
                self.group_idx = (self.group_idx + 1) % 8;
            }
            if self.have_group && self.consec_bad < 8 {
                let key = &ks[self.group_idx];
                pkt[0] = 0x47;
                for j in 1..188 {
                    pkt[j] ^= key[j];
                }
                if r < 0 {
                    pkt[1] |= 0x80;
                    self.packets_bad += 1;
                }
                self.packets += 1;
                out.push(RxOut::Packet(pkt));
            }
            if self.consec_bad >= RESYNC_BAD && !self.resync {
                // the frame position has probably moved: look for it before giving the lock up
                self.resync = true;
                self.rs_bits.clear();
                self.bits.clear();
                self.after.clear();
                self.have_group = false;
                return;
            }
        }
        self.after.drain(..pos);
        if blocks_now > 0 {
            self.byte_err = 0.9 * self.byte_err + 0.1 * (fixed as f64 / (blocks_now * 204) as f64);
        }
    }

    pub(super) fn handle_lost(&mut self, out: &mut Vec<RxOut>) {
        self.lost = false;
        self.log("lost the stream, searching again".into());
        self.reacq += 1;
        self.bits.clear();
        self.after.clear();
        self.have_group = false;
        self.resync = false;
        self.bad_resyncs = 0;
        self.rs_bits.clear();
        self.stage = Stage::Cma;
        self.stage_syms = 0;
        self.ph_buf.clear();
        self.epoch += 1;
        out.push(RxOut::Loss);
    }
}
