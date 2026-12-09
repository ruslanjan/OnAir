// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HxvDecoder {
    pub fn new() -> HxvDecoder {
        HxvDecoder {
            win: 0,
            old: 0,
            search_until: -1,
            last_h: 0,
            have_h: false,
            n_bits: 0,
            cnt: [[0; 64]; 2],
            locked: false,
            inv: false,
            phase: 0,
            bad_run: 0,
            vectors: 0,
            clean: 0,
            repaired: 0,
            lost: 0,
            blocks: 0,
            pos: -1,
            block_no: -1,
            cur: [0; 4],
            cur_ok: [false; 4],
            recent: Vec::new(),
            sys: HxvSystem::default(),
            spec: [HxvSpecPoint::default(); 64],
            block_good: 0,
            block_spec: Vec::new(),
            block_sys: None,
            done: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        *self = Self::new();
    }
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn inverted(&self) -> bool {
        self.inv
    }
    /// Oldest first, the last 128 good vectors.
    pub fn recent(&self) -> &[HxvVector] {
        &self.recent
    }
    pub fn system(&self) -> &HxvSystem {
        &self.sys
    }
    pub fn spectrum(&self) -> &[HxvSpecPoint; 64] {
        &self.spec
    }
    pub fn last_block(&self) -> i32 {
        self.block_no
    }
    /// The blocks that ended since the last call.
    pub fn take_done(&mut self) -> Vec<BlockDone> {
        std::mem::take(&mut self.done)
    }

    pub fn push_bit(&mut self, bit: u8) {
        self.old = (self.old << 1) | (self.win >> 63);
        self.win = (self.win << 1) | (bit & 1) as u64;
        self.n_bits += 1;
        if self.n_bits < 64 {
            return;
        }
        let ph = (self.n_bits % 64) as usize;
        if !self.locked {
            // look for the alignment: three clean vectors in a row, in either polarity (a random 64 bits pass with chance 1 / 4096)
            for inv in 0..2 {
                let v = if inv == 1 { !self.win } else { self.win };
                if syndrome(v) == 0 {
                    self.cnt[inv][ph] += 1;
                } else {
                    self.cnt[inv][ph] = 0;
                }
                if self.cnt[inv][ph] >= 3 {
                    // a code word and its complement are both code words: the polarity is told by the displacements (small in the
                    // right one, near +-2000 cm in the inverted one) and later by the sync word
                    let a = decode_vector(self.win, 0);
                    let b = decode_vector(!self.win, 0);
                    let ma = a.h.abs().max(a.n.abs());
                    let mb = b.h.abs().max(b.n.abs());
                    self.locked = true;
                    self.inv = mb < ma;
                    self.phase = ph;
                    self.bad_run = 0;
                    self.pos = -1;
                    self.search_until = -1;
                    self.have_h = false;
                    break;
                }
            }
            return;
        }
        let v = if self.inv { !self.win } else { self.win };
        if ph == self.phase {
            self.vector(v);
        } else if self.search_until >= self.n_bits as i64 && syndrome(v) == 0 {
            // a bit slip: the vectors went on at another phase
            self.phase = ph;
            self.search_until = -1;
            self.vector(v);
        }
    }

    pub(super) fn accept(&mut self, v: u64, fx: u32) -> bool {
        let d = decode_vector(v, fx);
        // a repaired vector from a window with three or more errors is repaired to something wrong half of the time: a jump
        // of more than 2 m in 0.78 s is not a wave
        if fx > 0 && self.have_h && (d.h - self.last_h).abs() > 200 {
            return false;
        }
        self.last_h = d.h;
        self.have_h = true;
        self.bad_run = 0;
        if fx == 0 {
            self.clean += 1;
        } else {
            self.repaired += 1;
        }
        self.recent.push(d);
        if self.recent.len() > 128 {
            self.recent.remove(0);
        }
        self.word(&d, true);
        true
    }

    pub(super) fn vector(&mut self, v: u64) {
        self.vectors += 1;
        let mut u = v;
        let fx = correct(&mut u);
        if fx == Some(0) && self.accept(u, 0) {
            self.search_until = -1;
            return;
        }
        // not clean: did the bits slip? look for a clean vector ending a few bits earlier; later ones: the next bits
        for k in 1..=12u32 {
            let mut w = (self.old << (64 - k)) | (self.win >> k);
            if self.inv {
                w = !w;
            }
            if syndrome(w) == 0 {
                self.phase = ((self.n_bits - k as u64) % 64) as usize;
                self.search_until = -1;
                self.accept(w, 0);
                return;
            }
        }
        self.search_until = self.n_bits as i64 + 12;
        if let Some(f) = fx
            && f > 0
            && self.accept(u, f)
        {
            return;
        }
        self.lost += 1;
        self.bad_run += 1;
        if self.bad_run > 8 {
            // lost the signal: look for the alignment again
            self.locked = false;
            self.cnt = [[0; 64]; 2];
            self.pos = -1;
        }
        self.word(&HxvVector::default(), false);
    }

    pub(super) fn start_block(&mut self) {
        self.pos = 0;
        self.blocks += 1;
        self.cur_ok = [false; 4];
        self.block_good = 1;
        self.block_spec.clear();
        self.block_sys = None;
    }

    pub(super) fn word(&mut self, vec: &HxvVector, ok: bool) {
        if ok && self.pos < 0 && vec.cyc == 0x8000 {
            // the sync word upside down: the tones are the other way round
            self.inv = !self.inv;
            self.recent.clear();
            self.start_block();
            return;
        }
        if ok && vec.cyc == 0x7FFF {
            self.start_block();
            return;
        }
        if self.pos < 0 {
            return;
        }
        self.pos += 1;
        if ok {
            self.block_good += 1;
        }
        if self.pos >= 18 {
            // a missing sync vector: carry on counting; a wrong one: wait for the next sync
            if ok {
                self.pos = -1;
            } else {
                self.start_block();
            }
            return;
        }
        if self.pos == 1 {
            if ok {
                let num = (vec.cyc >> 12) as usize;
                self.sys.have[num] = true;
                self.sys.word[num] = (vec.cyc & 0xFFF) as u32;
                self.block_no = num as i32;
                self.block_sys = Some((num, (vec.cyc & 0xFFF) as u32));
                self.sys = self.sys.decoded();
                if num == 3 {
                    let pm = self.sys.psd_max;
                    for p in self.spec.iter_mut().filter(|p| p.valid) {
                        p.psd = p.rpsd * pm;
                    }
                }
            } else {
                self.block_no = if self.block_no >= 0 {
                    (self.block_no + 1) & 15
                } else {
                    -1
                };
            }
            return;
        }
        let idx = (self.pos - 2) as usize;
        let (g, k) = (idx / 4, idx % 4);
        self.cur[k] = vec.cyc as u32;
        self.cur_ok[k] = ok;
        if k != 3 {
            return;
        }
        if self.cur_ok.iter().all(|&o| o) && self.block_no >= 0 {
            let [w0, w1, w2, w3] = self.cur;
            let n = ((w0 >> 8) & 0x3F) as usize;
            // the frequency index must follow the block number: anything else is a damaged word
            if n as i32 == 4 * self.block_no + g as i32 {
                let slsb = (w0 >> 14) & 3;
                let m2lsb = (w1 >> 14) & 3;
                let n2lsb = (w1 >> 12) & 3;
                let p = &mut self.spec[n];
                p.valid = true;
                p.n = n;
                p.hz = if n < 16 {
                    0.025 + 0.005 * n as f64
                } else {
                    0.11 + 0.01 * (n - 16) as f64
                };
                p.dir_deg = (w0 & 0xFF) as f64 * 360.0 / 256.0;
                p.rpsd = (-((w1 & 0xFFF) as f64) / 200.0).exp();
                p.spread_deg = 0.4476 * ((w2 >> 8) as f64 + slsb as f64 / 4.0);
                p.m2 = ((w2 & 0xFF) as f64 + m2lsb as f64 / 4.0 - 128.0) / 128.0;
                p.n2 = ((w3 >> 8) as f64 + n2lsb as f64 / 4.0 - 128.0) / 128.0;
                p.k = (w3 & 0xFF) as f64 / 100.0;
                if self.sys.have[3] {
                    p.psd = p.rpsd * self.sys.psd_max;
                }
                self.block_spec.push(n);
            }
        }
        if g == 3 && self.done.len() < 64 {
            self.done.push(BlockDone {
                block: self.block_no,
                sys_word: self.block_sys,
                spec: self.block_spec.clone(),
                good: self.block_good,
            });
        }
    }
}
