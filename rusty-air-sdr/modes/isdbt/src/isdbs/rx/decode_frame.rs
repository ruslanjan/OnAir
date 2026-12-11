// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IsdbsRx {
    /// The slot bytes (interleaved) of frame fi of the super-frame, wanted slots only.
    pub(super) fn decode_frame(&self, fi: usize) -> Vec<u8> {
        let mut slot_bytes = vec![0u8; SLOTS * SLOT_BYTES];
        let f = &self.sf_data[fi];
        if f.len() < FRAME_SYMS + EXTRA {
            return slot_bytes;
        }
        let l = &self.layout;
        let total = l.total_steps + 6;
        let mut br = vec![Branch::default(); total];
        header_branches(f, &mut br, HEADER_BITS);
        let mut want = Vec::new();
        for s in 0..SLOTS {
            if !self.wanted(s) {
                continue;
            }
            let (Some(g), Some(o)) = (l.group[s], l.ordinal[s]) else {
                continue;
            };
            let gr = l.groups[g];
            let per = if gr.modulation == TC8PSK23 {
                SLOT_SYMS
            } else {
                SLOT_BYTES * 8
            };
            let a = gr.step0 + o * per;
            want.push((a, a + per));
        }
        if want.is_empty() {
            return slot_bytes;
        }
        for (g, gr) in l.groups.iter().enumerate() {
            let need = want
                .iter()
                .any(|w| w.0 < gr.step0 + gr.steps + MARGIN && w.1 + MARGIN > gr.step0);
            if need {
                group_branches(l, g, f, &mut br[gr.step0..]);
            }
        }
        header_branches(&f[FRAME_SYMS..], &mut br[l.total_steps..], 6);
        let mut forced = vec![-1i8; total];
        for i in 0..6 {
            forced[l.total_steps + i] = ((W1 >> (15 - i)) & 1) as i8;
        }
        let end = if self.first_of[fi] { W2 } else { W3 };
        let hs = (0..16).fold(0, |s, i| conv_next(s, ((end >> (15 - i)) & 1) as u32));
        want.sort();
        let mut win: Vec<(usize, usize)> = Vec::new();
        for w in &want {
            let a = HEADER_BITS.max(w.0.saturating_sub(MARGIN));
            let b = total.min(w.1 + MARGIN);
            match win.last_mut() {
                Some(last) if a <= last.1 => last.1 = last.1.max(b),
                _ => win.push((a, b)),
            }
        }
        let mut bits = vec![0u8; total];
        let mut states = vec![0u8; total + 1];
        for &(a, b) in &win {
            viterbi(
                &br[a..b],
                (a == HEADER_BITS).then_some(hs),
                (b == total).then_some(w1_state()),
                &forced[a..b],
                &mut bits[a..b],
                Some(&mut states[a..=b]),
            );
        }
        let mut wb = vec![0u8; SLOT_SYMS];
        for s in 0..SLOTS {
            if !self.wanted(s) {
                continue;
            }
            let (Some(g), Some(o)) = (l.group[s], l.ordinal[s]) else {
                continue;
            };
            let gr = l.groups[g];
            let out = &mut slot_bytes[s * SLOT_BYTES..(s + 1) * SLOT_BYTES];
            if gr.modulation == TC8PSK23 {
                let a = o * SLOT_SYMS;
                let st = gr.step0 + a;
                tc8_uncoded(
                    l,
                    g,
                    f,
                    &states[st..],
                    &bits[st..],
                    a,
                    a + SLOT_SYMS,
                    &mut wb,
                );
                for (k, ob) in out.iter_mut().enumerate() {
                    let mut v = 0u32;
                    for q in 0..4 {
                        v = (v << 2) | ((wb[4 * k + q] as u32) << 1) | bits[st + 4 * k + q] as u32;
                    }
                    *ob = v as u8;
                }
            } else {
                let a = gr.step0 + o * SLOT_BYTES * 8;
                for (k, ob) in out.iter_mut().enumerate() {
                    *ob = bits[a + 8 * k..a + 8 * k + 8]
                        .iter()
                        .fold(0u8, |v, &b| (v << 1) | b);
                }
            }
        }
        slot_bytes
    }

    pub(super) fn finish_super(&mut self) {
        let pr = tmcc_prbs();
        let c: Vec<u8> = (0..TMCC_CODED).map(|i| self.tmcc_bits[i] ^ pr[i]).collect();
        let t = tmcc_decode(&c).and_then(|info| tmcc_unpack(&info));
        if t.is_some() {
            self.tmcc_good += 1;
        } else {
            self.tmcc_bad += 1;
        }
        // it describes the super-frame after next: the one for this super-frame came two super-frames ago
        self.hist[2] = self.hist[1];
        self.hist[1] = self.hist[0];
        self.hist[0] = t.unwrap_or_default();
        let use_t = if self.hist[2].valid {
            self.hist[2]
        } else if self.hist[1].valid {
            self.hist[1]
        } else {
            self.hist[0]
        };
        self.super_frames += 1;
        let secs = FRAMES_PER_SUPER as f64 * FRAME_SECONDS;
        self.secs += secs;
        if !use_t.valid {
            return;
        }
        if !self.cfg.valid || use_t != self.cfg {
            self.apply_config(&use_t);
        }
        if !self.layout.ok || self.active.is_none() {
            return;
        }
        let inter: Vec<Vec<u8>> = (0..FRAMES_PER_SUPER)
            .into_par_iter()
            .map(|fi| self.decode_frame(fi))
            .collect();
        for fi in 0..FRAMES_PER_SUPER {
            for s in 0..SLOTS {
                if !self.wanted(s) {
                    continue;
                }
                let mut blk = [0u8; 204];
                blk[0] = 0x47;
                for j in 0..SLOT_BYTES {
                    let (ff, k) = interleave_pos(fi, j);
                    blk[j + 1] = inter[ff][s * SLOT_BYTES + k] ^ prbs_byte(fi, s, j + 1);
                }
                let r = RS.decode(&mut blk, false);
                let mut data = [0u8; 188];
                data.copy_from_slice(&blk[..188]);
                data[0] = 0x47;
                if r < 0 {
                    self.rs_failed += 1;
                } else {
                    self.rs_ok += 1;
                }
                self.packets.push(Packet { ok: r >= 0, data });
            }
        }
        if self.packets.len() > 100_000 {
            let cut = self.packets.len() - 50_000;
            self.packets.drain(..cut);
        }
    }
}
