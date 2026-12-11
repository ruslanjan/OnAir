// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frame routing and detection, frame sync, symbol timing and the front end.

use super::*;

impl TetrapolRx {
    pub(super) fn route(&self, f: Option<&Frame>) -> Chan {
        if self.sfn >= 0 {
            let m = self.sfn % 100;
            if m <= 3 {
                return Chan::Bch;
            }
            if m == 98 || m == 99 || (self.mux_type == 1 && (m == 48 || m == 49)) {
                return Chan::Pch;
            }
            if m % 25 == 14 {
                return Chan::Rch;
            }
            return Chan::Sdch;
        }
        if self.saw_voice && f.is_some_and(|f| f.data.asb[0] == 1) {
            return Chan::Vch;
        }
        Chan::Sdch
    }

    pub(super) fn assembler(&mut self, ch: Chan) -> &mut BlockAssembler {
        match ch {
            Chan::Bch => &mut self.asm_bch,
            Chan::Pch => &mut self.asm_pch,
            Chan::Rch => &mut self.asm_rch,
            Chan::Vch => &mut self.asm_vch,
            Chan::Sdch => &mut self.asm_main,
        }
    }

    pub(super) fn dispatch(&mut self, f: Option<Frame>) {
        if self.sfn >= 0 {
            self.sfn = (self.sfn + 1) % 200;
        }
        if let Some(f) = f.filter(|f| frame_good(f, false)) {
            self.lost_run = 0;
            self.frames_ok += 1;
            if f.typ == VOICE && self.sfn >= 0 {
                // a control channel carries no voice: a voice frame here is a false CRC-3 match
                self.frames_bad += 1;
                return;
            }
            if f.typ == VOICE {
                if !self.saw_voice {
                    self.saw_voice = true;
                    if self.sfn < 0 {
                        self.traffic = true;
                    }
                }
                self.on_voice(false);
                return;
            }
            let ch = self.route(Some(&f));
            if let Some(bytes) = self.assembler(ch).push(&f.data, true) {
                self.on_block(&bytes, ch);
            }
            return;
        }
        self.frames_bad += 1;
        self.lost_run += 1;
        let ch = self.route(None);
        let _ = self.assembler(ch).push(&DataFrame::default(), false);
        if self.gate.active {
            self.on_voice(true);
        }
    }

    pub(super) fn detect(&mut self, bits: &[u8; DATA_BITS], rel: &[f32; DATA_BITS]) {
        for b in 0..2 {
            let bd = if b == 0 { UHF } else { VHF };
            if self.band_mode != 0 && self.band_mode != bd {
                continue;
            }
            for s in 0..128 {
                let good = decode_frame(bits, bd, s as i32, -1, Some(rel))
                    .is_some_and(|f| frame_good(&f, true));
                if good {
                    self.stat[b][s] += 2;
                } else if self.stat[b][s] > 0 {
                    self.stat[b][s] -= 1;
                }
            }
        }
        let (mut bb, mut bs, mut best, mut second) = (0, 0, -1, -1);
        for b in 0..2 {
            for s in 0..128 {
                let v = self.stat[b][s];
                if v > best {
                    second = best;
                    best = v;
                    bb = b;
                    bs = s;
                } else if v > second {
                    second = v;
                }
            }
        }
        if best >= 4 && best >= second + 4 {
            self.band = if bb == 0 { UHF } else { VHF };
            self.scr = bs as i32;
            self.stat = [[0; 128]; 2];
        }
    }

    pub(super) fn on_frame(&mut self, at: usize) {
        let mut raw = [0u8; FRAME_BITS];
        raw.copy_from_slice(&self.raw[at..at + FRAME_BITS]);
        let mut rel = [0f32; DATA_BITS];
        rel.copy_from_slice(&self.rel[at + HDR_BITS..at + FRAME_BITS]);
        // the decisions through the intersymbol interference, with a few symbols on each side for the search to start
        let (lo, hi) = (
            at.saturating_sub(4),
            (at + FRAME_BITS + 4).min(self.soft.len()),
        );
        if let Some((b, r)) = mlse::equalise(&self.soft[lo..hi]) {
            // the same convention as `raw`: 1 for a space; `frame_bits152` applies the polarity
            raw.copy_from_slice(&b[at - lo..at - lo + FRAME_BITS]);
            rel.copy_from_slice(&r[at - lo + HDR_BITS..at - lo + FRAME_BITS]);
        }
        let bits = frame_bits152(&raw, self.invert);
        if self.sync == 1 {
            self.cand_frames += 1;
            self.detect(&bits, &rel);
            if self.scr >= 0 {
                self.sync = 2;
            } else if self.cand_frames >= CANDIDATE_FRAMES {
                self.lose_sync();
                return;
            }
        } else if self.scr < 0 {
            self.detect(&bits, &rel);
        }
        if self.scr < 0 {
            self.pending.push_back((bits, rel));
            if self.pending.len() > PENDING_MAX {
                self.pending.pop_front();
            }
            return;
        }
        while let Some((b, r)) = self.pending.pop_front() {
            let f = decode_frame(&b, self.band, self.scr, -1, Some(&r));
            self.dispatch(f);
        }
        let f = decode_frame(&bits, self.band, self.scr, -1, Some(&rel));
        self.dispatch(f);
        if self.lost_run >= LOST_FRAMES {
            self.scr = -1;
            self.lost_run = 0;
            self.sfn = -1;
            self.saw_voice = false;
            self.stat = [[0; 128]; 2];
        }
    }

    pub(super) fn lose_sync(&mut self) {
        self.sync = 0;
        self.scan = self.frame_at + 1;
        self.scr = -1;
        self.pending.clear();
        self.asm_main.reset();
        self.asm_vch.reset();
        self.asm_bch.reset();
        self.asm_pch.reset();
        self.asm_rch.reset();
        self.sfn = -1;
        self.saw_voice = false;
        self.stat = [[0; 128]; 2];
    }

    pub(super) fn frames(&mut self) {
        const F: usize = FRAME_BITS;
        loop {
            if self.sync == 0 {
                if self.raw.len() < self.scan + 3 * F + 8 {
                    break;
                }
                let mut found = false;
                for k in 0..2 {
                    let inv = k == 1;
                    if (self.pol_mode == 1 && inv) || (self.pol_mode == 2 && !inv) {
                        continue;
                    }
                    let s = self.scan;
                    let e = sync_errors(&self.raw[s..], inv)
                        + sync_errors(&self.raw[s + F..], inv)
                        + sync_errors(&self.raw[s + 2 * F..], inv);
                    if e <= 1 {
                        found = true;
                        self.invert = inv;
                        break;
                    }
                }
                if !found {
                    self.scan += 1;
                    continue;
                }
                self.sync = 1;
                self.frame_at = self.scan;
                self.cand_frames = 0;
                self.misses = 0;
                self.scr = -1;
                self.stat = [[0; 128]; 2];
                continue;
            }
            if self.raw.len() < self.frame_at + F + 8 {
                break;
            }
            let mut e = sync_errors(&self.raw[self.frame_at..], self.invert);
            if e > 1 {
                'look: for d in 1..=2usize {
                    for at in [self.frame_at.checked_sub(d), Some(self.frame_at + d)]
                        .into_iter()
                        .flatten()
                    {
                        if sync_errors(&self.raw[at..], self.invert) == 0 {
                            self.frame_at = at;
                            e = 0;
                            break 'look;
                        }
                    }
                }
            }
            if e > 1 {
                self.misses += 1;
                if self.misses >= 6 {
                    self.lose_sync();
                    continue;
                }
            } else if self.misses > 0 {
                self.misses -= 1;
            }
            self.on_frame(self.frame_at);
            if self.sync == 0 {
                continue;
            }
            self.frame_at += F;
        }
        let keep = if self.sync == 0 {
            self.scan
        } else {
            self.frame_at.saturating_sub(4)
        };
        if keep > 4096 {
            self.raw.drain(..keep);
            self.rel.drain(..keep);
            self.soft.drain(..keep);
            if self.sync == 0 {
                self.scan -= keep;
                self.frame_at = 0;
            } else {
                self.frame_at -= keep;
            }
        }
    }

    pub(super) fn symbols(&mut self) {
        let soft = |dq: &[f32], c: f64| -> f32 {
            let i0 = (c.round() as i64 - (SPS / 2) as i64).max(0) as usize;
            dq[i0..(i0 + SPS).min(dq.len())].iter().sum()
        };
        let mut new_bits = false;
        while self.tsym + (SPS / 2) as f64 + 3.0 < self.dq.len() as f64 {
            if self.tsym < (SPS / 2) as f64 + 3.0 {
                self.tsym += SPS as f64;
                continue;
            }
            let s = soft(&self.dq, self.tsym);
            let (ae, al) = (
                soft(&self.dq, self.tsym - 2.0).abs(),
                soft(&self.dq, self.tsym + 2.0).abs(),
            );
            let mut err = (al - ae) / (ae + al + 1e-9);
            if !err.is_finite() {
                err = 0.0;
            }
            self.raw.push(u8::from(s < 0.0));
            self.soft.push(if s.is_finite() { s } else { 0.0 });
            let a = if s.is_finite() { s.abs() } else { 0.0 };
            self.rel.push(a);
            self.soft_abs += 0.002 * (a - self.soft_abs);
            self.soft_var += 0.002 * ((a - self.soft_abs) * (a - self.soft_abs) - self.soft_var);
            self.tsym += SPS as f64 + 0.4 * f64::from(err);
            new_bits = true;
        }
        let drop = self.tsym as i64 - (SPS * 2) as i64;
        if drop > 4096 {
            self.dq.drain(..drop as usize);
            self.tsym -= drop as f64;
        }
        if new_bits {
            self.frames();
        }
    }

    pub(super) fn front(&mut self, x: Complex32) {
        let x = clean(x);
        self.pow_acc += f64::from(x.norm_sqr());
        self.pow_n += 1;
        let w = -self.afc_w;
        let y = x * self.rot;
        self.rot *= Complex32::new(w.cos() as f32, w.sin() as f32);
        self.fir_buf[self.fir_pos] = y;
        self.fir_pos = (self.fir_pos + 1) % FIR_TAPS;
        let mut z = Complex32::new(0.0, 0.0);
        for k in 0..FIR_TAPS {
            z += self.fir_buf[(self.fir_pos + k) % FIR_TAPS] * self.fir[k];
        }
        let first = self.prev == Complex32::new(0.0, 0.0);
        let p = z * self.prev.conj();
        self.prev = z;
        if first {
            return;
        }
        let d = if p.norm_sqr() > 0.0 && p.re.is_finite() && p.im.is_finite() {
            f64::from(p.im.atan2(p.re))
        } else {
            0.0
        };
        if self.dc_n < 8000 {
            self.dc_n += 1;
        }
        self.dc += (d - self.dc) / f64::from(self.dc_n);
        self.dq.push((d - self.dc) as f32);
        self.afc_acc += 0.002 * (d - self.afc_acc);
        self.afc_cnt += 1;
        if self.afc_cnt >= 64 {
            self.afc_cnt = 0;
            let db = 2.0 * PI * 1000.0 / RATE;
            let e = if self.afc_acc > db {
                self.afc_acc - db
            } else if self.afc_acc < -db {
                self.afc_acc + db
            } else {
                0.0
            };
            let lim = 2.0 * PI * 7000.0 / RATE;
            self.afc_w = (self.afc_w + 0.02 * e).clamp(-lim, lim);
            let r = self.rot.norm();
            if r > 0.0 && r.is_finite() {
                self.rot /= r;
            } else {
                self.rot = Complex32::new(1.0, 0.0);
            }
        }
    }
}
