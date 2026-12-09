// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One block of 10 ms: carrier, demodulator choice, squelch and tones.

use super::*;

impl ChannelRx {
    pub(super) fn block(&mut self) {
        let nb = BLOCK as f64;
        let lvl = db(self.pw / nb);
        self.level_db = lvl;
        let (lo, hi) = (self.plo / nb, self.phi / nb);
        if !self.init {
            self.qlo = lo;
            self.qhi = hi;
            self.init = true;
        } else {
            self.qlo += 0.4 * (lo - self.qlo);
            self.qhi += 0.4 * (hi - self.qhi);
        }
        let dead = self.pw / nb < 1e-12;
        let q_smooth = if dead {
            -30.0
        } else {
            10.0 * ((self.qlo + 1e-12) / (self.qhi + 1e-12)).log10()
        };
        let q_inst = 10.0 * ((lo + 1e-12) / (hi + 1e-12)).log10();
        let q_fast = q_inst.min(self.q_inst_prev) - 3.0;
        self.q_inst_prev = q_inst;
        let quiet = q_smooth.max(if dead { -30.0 } else { q_fast });
        let thr = 1.0 + 0.08 * self.squelch.clamp(0, 100) as f64;
        let m1 = self.sum_abs / nb;
        let m2 = self.pw / nb;
        let cv = if m1 > 1e-9 {
            (m2 - m1 * m1).max(0.0).sqrt() / m1
        } else {
            0.0
        };
        self.cv_s += 0.1 * (cv - self.cv_s);
        let auto_on =
            self.plan == Demod::Auto && matches!(self.demod_override, None | Some(Demod::Auto));
        if self.open && self.plan == Demod::Auto {
            self.carrier_s += 0.2 * (self.carrier_share() - self.carrier_s);
        }
        let want = self.decide();
        let env_allowed = auto_on || matches!(want, Demod::Am | Demod::Usb | Demod::Lsb);
        let fm_open = !self.env_only && quiet > thr;
        let mut rose = false;
        let env_sig = env_allowed
            && self.finder_active
            && (self.env_only || self.plan == Demod::Auto || want != Demod::Nfm);
        let sig = if self.open && self.cur == Demod::Nfm && !self.env_only {
            fm_open
        } else {
            fm_open || env_sig
        };
        if !self.open {
            if sig {
                self.above += 1;
                if self.above >= if fm_open { 2 } else { 1 } {
                    self.open = true;
                    rose = true;
                    self.hang = if fm_open { HANG_FM } else { HANG_ENV };
                    self.votes = 0;
                    self.centroid_acc = 0;
                    self.carrier_s = 1.0;
                    if self.plan == Demod::Auto {
                        self.auto_demod = if fm_open { Demod::Nfm } else { Demod::Am };
                    }
                    self.cur = self.decide();
                }
            } else {
                self.above = 0;
            }
        } else if sig {
            self.hang = if fm_open { HANG_FM } else { HANG_ENV };
        } else {
            self.hang -= 1;
            if self.hang <= 0 {
                self.open = false;
                self.above = 0;
            }
        }
        if auto_on && self.open {
            let vote = if quiet > 6.0 && self.cv_s < 0.35 {
                Demod::Nfm
            } else if self.carrier_s < 0.45 {
                if self.centroid_acc >= 0 {
                    Demod::Usb
                } else {
                    Demod::Lsb
                }
            } else {
                Demod::Am
            };
            self.centroid_acc += if self.centroid / self.pw.max(1e-12) > 0.0 {
                1
            } else {
                -1
            };
            self.centroid_acc = self.centroid_acc.clamp(-1000, 1000);
            let ssb = |d: Demod| matches!(d, Demod::Usb | Demod::Lsb);
            if vote == self.auto_demod || (ssb(vote) && ssb(self.auto_demod)) {
                self.votes = 0;
                self.auto_demod = vote;
            } else {
                self.votes += 1;
                if self.votes >= if rose || self.first_open { 1 } else { 6 } {
                    self.auto_demod = vote;
                    self.votes = 0;
                }
            }
            self.first_open = false;
            if ssb(self.auto_demod) {
                self.side = if self.auto_demod == Demod::Usb { 1 } else { -1 };
            }
        }
        if rose {
            self.first_open = true;
        }
        self.cur = self.decide();
        match self.cur {
            Demod::Usb => self.side = 1,
            Demod::Lsb => self.side = -1,
            _ => {}
        }
        self.blocks += 1;
        let now = self.time_s();
        // the call log
        let tn = self.tone.tone();
        if self.open {
            if self.call.is_none() {
                self.call = Some((now - nb / RATE, now, lvl, 0.0, 0));
                self.call_tone = SubTone::default();
                self.demod_votes = [0; 6];
            }
            if let Some(c) = &mut self.call {
                c.1 = now;
                c.2 = c.2.max(lvl);
                c.3 += lvl;
                c.4 += 1;
            }
            self.demod_votes[demod_idx(self.cur)] += 1;
            if tn.any() {
                self.call_tone = tn;
            }
        } else if let Some(c) = self.call
            && now - c.1 >= CALL_HANG_S
        {
            self.finish_call();
        }
        // the audio of the block
        let src = match self.cur {
            Demod::Am => &self.am_b,
            Demod::Usb | Demod::Lsb => &self.ssb_b,
            _ => &self.fm_b,
        };
        let mut g = 1.0;
        if self.cur != Demod::Nfm {
            let pk = src.iter().fold(0f64, |m, v| m.max(v.abs() as f64));
            if pk * self.agc_gain > 0.5 {
                self.agc_gain = 0.5 / pk.max(1e-9);
            } else {
                self.agc_gain =
                    (self.agc_gain * 1.003).min(if self.cur == Demod::Am { 3.0 } else { 4000.0 });
            }
            g = self.agc_gain;
        }
        let mut b = Blk {
            a: [0.0; BLOCK],
            raw: self.raw_b,
            gate: self.open,
        };
        for (o, &v) in b.a.iter_mut().zip(src.iter()) {
            *o = (v as f64 * g).clamp(-1.0, 1.0) as f32;
        }
        if rose {
            for q in &mut self.q {
                q.gate = true;
            }
        }
        self.q.push_back(b);
        if self.q.len() > LOOK_BLOCKS
            && let Some(b) = self.q.pop_front()
        {
            self.emit(&b);
        }
    }
}
