// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl S1Decoder {
    pub fn new() -> Self {
        S1Decoder {
            h: S1Hypothesis::default(),
            started: false,
            sync_locked: false,
            inverted: false,
            llr: Vec::new(),
            skip: 0,
            phase: 0,
            carry: Vec::new(),
            bits: Vec::new(),
            after: Vec::new(),
            held: VecDeque::new(),
            out: Vec::new(),
            deint: ConvInterleaver::new(true),
            warm: 0,
            group: 0,
            have_group: false,
            consec_bad: 0,
            sync_misses: 0,
            ber: 0.0,
            soft: Vec::new(),
            dec: Vec::new(),
            vbits: Vec::new(),
            packets: 0,
            rs_clean: 0,
            rs_corrected: 0,
            rs_failed: 0,
            sync_losses: 0,
        }
    }

    /// `skipped`: symbols between the first symbol of the window the hypothesis was found in and the first one pushed.
    pub fn start(&mut self, h: S1Hypothesis, skipped: u64) {
        let losses = self.sync_losses;
        *self = S1Decoder::new();
        self.sync_losses = losses;
        self.h = h;
        self.h.offset = ((h.offset as u64 + skipped) % SYM_PER[h.rate] as u64) as usize;
        self.started = true;
        let (d, p) = align_start(h.rate, (2 * self.h.offset) % BITS[h.rate]);
        self.skip = d;
        self.phase = p;
    }

    pub fn reset(&mut self) {
        let losses = self.sync_losses;
        *self = S1Decoder::new();
        self.sync_losses = losses;
    }

    pub fn started(&self) -> bool {
        self.started
    }
    pub fn synced(&self) -> bool {
        self.sync_locked
    }
    pub fn hypothesis(&self) -> &S1Hypothesis {
        &self.h
    }
    pub fn rate(&self) -> usize {
        self.h.rate
    }
    /// Fraction of bytes Reed-Solomon had to change.
    pub fn byte_error_rate(&self) -> f64 {
        self.ber
    }

    pub fn push(&mut self, y: &[Complex32]) {
        if !self.started {
            return;
        }
        for &z in y {
            let u = variant(z, self.h.variant);
            self.llr.push(u.re);
            self.llr.push(u.im);
        }
        if self.llr.len() >= 32768 {
            self.process();
        }
    }

    /// Decode what waits for a full window (the end of a recording).
    pub fn flush(&mut self) {
        if self.started && !self.llr.is_empty() {
            self.process();
        }
    }

    /// Takes the decoded packets (those Reed-Solomon could not repair have the transport error indicator set).
    pub fn take_packets(&mut self, out: &mut Vec<[u8; 188]>) {
        out.append(&mut self.out);
    }

    pub(super) fn process(&mut self) {
        if self.skip > 0 {
            let k = self.skip.min(self.llr.len());
            self.llr.drain(..k);
            self.skip -= k;
        }
        let p = BITS[self.h.rate];
        let m = self.llr.len() / p * p;
        if m == 0 {
            return;
        }
        let scale = soft_scale(&self.llr[..m]);
        let mut soft = std::mem::take(&mut self.soft);
        depuncture(&self.llr[..m], self.h.rate, self.phase, scale, &mut soft);
        self.llr.drain(..m);
        let mut window = std::mem::take(&mut self.carry);
        window.extend_from_slice(&soft);
        self.soft = soft;
        let steps = window.len() / 2;
        self.vbits.clear();
        self.vbits.resize(steps, 0);
        viterbi::decode(&window, &mut self.vbits, &mut self.dec);
        let from = if window.len() == self.soft.len() {
            0
        } else {
            WIN_L
        };
        let to = steps.saturating_sub(WIN_L);
        if to > from {
            self.bits.extend_from_slice(&self.vbits[from..to]);
        }
        let keep = (window.len() / 2).min(2 * WIN_L);
        self.carry = window[window.len() - 2 * keep..].to_vec();

        if !self.sync_locked {
            self.find_sync();
        }
        if !self.sync_locked {
            return;
        }
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let mut by = bits_to_bytes(&self.bits[..nb * 8], 0);
        self.bits.drain(..nb * 8);
        if self.inverted {
            by.iter_mut().for_each(|b| *b = !*b);
        }
        self.deint.process(&mut by);
        self.after.extend_from_slice(&by);
        let ks = dispersal();
        let mut pos = 0;
        let (mut fixed, mut nblk) = (0u64, 0u64);
        while self.after.len() - pos >= 204 {
            if self.warm > 0 {
                self.warm -= 1;
                pos += 204;
                continue;
            }
            let blk = &mut self.after[pos..pos + 204];
            let sync_ok = blk[0] == 0x47 || blk[0] == 0xB8;
            let r = RS.decode(blk, false);
            self.packets += 1;
            nblk += 1;
            let mut pkt = [0u8; 188];
            pkt.copy_from_slice(&blk[..188]);
            if r < 0 {
                self.rs_failed += 1;
                self.consec_bad += 1;
            } else {
                self.consec_bad = 0;
                if r == 0 {
                    self.rs_clean += 1;
                } else {
                    self.rs_corrected += 1;
                    fixed += r as u64;
                }
            }
            if r >= 0 && pkt[0] == 0xB8 {
                self.group = 0;
                self.have_group = true;
            } else if self.have_group {
                self.group = (self.group + 1) % 8;
            }
            if self.have_group && self.consec_bad < 8 {
                pkt[0] = 0x47;
                for j in 1..188 {
                    pkt[j] ^= ks[self.group][j];
                }
                if r < 0 {
                    pkt[1] |= 0x80;
                }
                self.deliver(pkt, r);
            }
            if r >= 0 || sync_ok {
                self.sync_misses = 0;
            } else {
                self.sync_misses += 1;
            }
            if self.sync_misses > 100 || self.consec_bad >= 48 {
                self.sync_locked = false;
                self.started = false;
                self.sync_losses += 1;
                self.bits.clear();
                self.after.clear();
                self.carry.clear();
                self.llr.clear();
                self.have_group = false;
                self.release(0);
                return;
            }
            pos += 204;
        }
        self.after.drain(..pos);
        if nblk > 0 {
            self.ber = 0.9 * self.ber + 0.1 * (fixed as f64 / (nblk * 204) as f64);
        }
    }

    // A corrected block next to a loss of signal can be a false correction: it is held for three blocks; when three
    // fail behind it, it goes out with the error flag set.
    pub(super) fn deliver(&mut self, pkt: [u8; 188], r: i32) {
        if self.held.is_empty() && r <= 0 {
            self.out.push(pkt);
            return;
        }
        self.held.push_back((pkt, r));
        if r < 0 && self.consec_bad == 3 {
            for e in self.held.iter_mut() {
                if e.1 > 0 {
                    e.0[1] |= 0x80;
                }
            }
        }
        self.release(3);
    }

    pub(super) fn release(&mut self, keep: usize) {
        while let Some(f) = self.held.front() {
            if self.held.len() > keep || f.1 <= 0 {
                if let Some(e) = self.held.pop_front() {
                    self.out.push(e.0);
                }
            } else {
                break;
            }
        }
    }

    pub(super) fn find_sync(&mut self) {
        if self.bits.len() < 8 * 204 * 14 {
            return;
        }
        let (hits, off, pos, inv, blocks) = find_sync(&self.bits);
        if hits < 10 || hits * 2 < blocks {
            if self.bits.len() > 8 * 204 * 40 {
                self.bits.drain(..8 * 204 * 20);
            }
            return;
        }
        self.inverted = inv;
        self.bits.drain(..off + 8 * pos);
        self.sync_locked = true;
        self.deint = ConvInterleaver::new(true);
        self.warm = 12;
        self.have_group = false;
        self.after.clear();
        self.consec_bad = 0;
        self.sync_misses = 0;
    }
}
