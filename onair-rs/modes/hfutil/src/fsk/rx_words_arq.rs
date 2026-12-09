// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FskRx {
    // ---- ARQ-E / ARQ-N words ----
    pub(super) fn words_arq(&mut self) {
        const W: usize = 7;
        const N: usize = 120;
        while self.lock_off < 0 && self.mbits.len() >= (N + 2) * W {
            // every alignment, polarity and inversion cycle whose words pass the parity check
            let mut cands: Vec<(f64, usize, u8, usize, usize)> = Vec::new();
            for pol in 0..2u8 {
                for off in 0..7 {
                    let passes: Vec<bool> = (0..N)
                        .map(|w| {
                            let ones: u32 = (0..W)
                                .map(|i| (self.mbits[off + w * W + i] ^ pol) as u32)
                                .sum();
                            ones % 2 == 1
                        })
                        .collect();
                    for cyc in [0usize, 4, 8] {
                        if self.kind == FskKind::ArqN && cyc != 0 {
                            continue;
                        }
                        for phi in 0..cyc.max(1) {
                            let ok = (0..N)
                                .filter(|&w| {
                                    let inv = cyc != 0 && w % cyc == phi;
                                    if inv { !passes[w] } else { passes[w] }
                                })
                                .count();
                            let mut s = ok as f64 / N as f64;
                            if cyc == 0 {
                                s -= 0.02;
                            }
                            if s >= 0.93 {
                                cands.push((s, off, pol, cyc, phi));
                            }
                        }
                    }
                }
            }
            // A word read one element late also passes the parity check whenever the next word is traffic (the
            // identification element is 0 in both): among the hypotheses that fit about as well as the best, take
            // the one with the most traffic words (the C++ took the first best and could lock one element off).
            let top = cands.iter().map(|c| c.0).fold(0.0, f64::max);
            let (mut bo, mut bp, mut bc, mut bph) = (-1i64, 0u8, 0usize, 0usize);
            let (mut best_traffic, mut best_seen) = (0usize, 0usize);
            for &(s, off, pol, cyc, phi) in &cands {
                if s < top - 0.04 {
                    continue;
                }
                let mut seen: BTreeMap<i32, i32> = BTreeMap::new();
                let mut traffic = 0;
                for w in 0..N {
                    let mut v = 0i32;
                    for i in 0..W {
                        v |= ((self.mbits[off + w * W + i] ^ pol) as i32) << i;
                    }
                    if cyc != 0 && w % cyc == phi {
                        v = !v & 0x7F;
                    }
                    if v & 1 == 0 {
                        traffic += 1;
                        *seen.entry(v).or_default() += 1;
                    }
                }
                if bo < 0 || traffic > best_traffic {
                    (bo, bp, bc, bph) = (off as i64, pol, cyc, phi);
                    best_traffic = traffic;
                    best_seen = seen.len();
                }
            }
            // an idle pattern passes the parity check at any rotation: only lock on varied traffic words
            if bo >= 0 && (best_seen < 10 || best_traffic < N / 5) {
                bo = -1;
            }
            if bo < 0 {
                self.mbits.drain(..7);
                continue;
            }
            self.lock_pol = bp;
            self.lock_cycle = bc;
            self.lock_phase = bph;
            self.st.detail = if bc != 0 {
                format!("cycle {bc}")
            } else {
                "no inversion".into()
            };
            self.st.state = 2;
            let m = format!(
                "{} word sync: {:.1} Bd, shift {:.0} Hz, {}",
                self.kind.name(),
                self.baud,
                self.st.shift_hz,
                self.st.detail
            );
            self.event(m);
            self.word_index = 0;
            self.mbits.drain(..bo as usize);
            self.lock_off = 0;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut ctrl = 0;
        let mut pos = 0;
        while self.mbits.len() >= pos + W {
            let mut w = 0i32;
            for i in 0..W {
                w |= ((self.mbits[pos + i] ^ self.lock_pol) as i32) << i;
            }
            pos += W;
            let inv = self.lock_cycle != 0
                && (self.word_index % self.lock_cycle as u64) as usize == self.lock_phase;
            self.word_index += 1;
            if inv {
                w = !w & 0x7F;
            }
            if w.count_ones().is_multiple_of(2) {
                self.st.bad += 1;
                self.lock_err = self.lock_err * 0.95 + 1.0;
                if self.lock_err > 8.0 {
                    self.event("word sync lost".into());
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    break;
                }
                continue;
            }
            self.lock_err *= 0.95;
            if w & 1 != 0 {
                ctrl += 1;
                continue;
            }
            let s = self.ita.put((w >> 1) & 31);
            self.out(&s);
        }
        self.mbits.drain(..pos);
        self.st.good += ctrl;
    }

    // ---- Bauer (Autospec, Spread) ----
    pub(super) fn bauer_decode(w: i32) -> (i32, u32) {
        let mut best = 0;
        let mut bd = 11;
        for d in 0..32 {
            let c = d | (bauer_check(d) << 5);
            let dd = ((c ^ w) as u32).count_ones();
            if dd < bd {
                bd = dd;
                best = d;
            }
        }
        (best, bd)
    }

    pub(super) fn word_at(&self, ch: usize, off: usize, s: usize, pol: u8) -> i32 {
        let mut w = 0;
        for k in 0..10 {
            w |= ((self.mbits[off + 10 * ch + k * s] ^ pol) as i32) << k;
        }
        w
    }

    pub(super) fn words_bauer(&mut self) {
        let depths: &[usize] = if self.kind == FskKind::Autospec {
            &[1]
        } else {
            &[11, 21, 51]
        };
        const N: usize = 90;
        while self.lock_off < 0 && self.mbits.len() >= 10 * N + 9 * 51 + 12 {
            let (mut bo, mut bpol, mut b_s) = (0usize, 0u8, 1usize);
            let mut bs = 0.0;
            for &s in depths {
                for pol in 0..2u8 {
                    for off in 0..10 {
                        let ok = (0..N)
                            .filter(|&ch| {
                                let w = self.word_at(ch, off, s, pol);
                                (w >> 5) == bauer_check(w & 31)
                            })
                            .count();
                        let sc = ok as f64 / N as f64;
                        if sc > bs {
                            bs = sc;
                            bo = off;
                            bpol = pol;
                            b_s = s;
                        }
                    }
                }
            }
            let mut varied = false;
            if bs >= 0.80 {
                let mut seen: BTreeMap<i32, usize> = BTreeMap::new();
                for ch in 0..N {
                    *seen
                        .entry(self.word_at(ch, bo, b_s, bpol) & 31)
                        .or_default() += 1;
                }
                let top = seen.values().cloned().max().unwrap_or(0);
                varied = seen.len() >= 10 && top <= N * 3 / 5;
            }
            if bs < 0.80 || !varied {
                self.mbits.drain(..10);
                continue;
            }
            self.lock_off = 0;
            self.mbits.drain(..bo);
            self.lock_pol = bpol;
            self.lock_depth = b_s;
            self.st.detail = if self.kind == FskKind::Autospec {
                "Mk 1".into()
            } else {
                format!("SPREAD {b_s}")
            };
            let m = format!(
                "{} sync: {:.1} Bd, shift {:.0} Hz ({:.0} % of the code words consistent)",
                if self.kind == FskKind::Autospec {
                    "AUTOSPEC"
                } else {
                    self.st.detail.as_str()
                },
                self.baud,
                self.st.shift_hz,
                100.0 * bs
            );
            self.event(m);
            self.st.state = 2;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut pos = 0;
        while self.mbits.len() >= pos + 10 * 3 + 9 * self.lock_depth + 2 {
            let w = self.word_at(0, pos, self.lock_depth, self.lock_pol);
            pos += 10;
            let (d, dist) = Self::bauer_decode(w);
            if dist > 1 {
                self.st.bad += 1;
                self.lock_err = self.lock_err * 0.97 + 1.0;
                if self.lock_err > 12.0 {
                    self.event("sync lost".into());
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    break;
                }
                self.out("_");
                continue;
            }
            self.lock_err *= 0.97;
            let s = self.ita.put(d);
            self.out(&s);
        }
        self.mbits.drain(..pos);
    }

    // ---- G-TOR ----
    pub(super) fn gtor_check(&mut self, ts: &[i32], is_golay: bool, invert: bool) -> bool {
        let mut f: Vec<u8> = Vec::new();
        for p in ts.chunks_exact(2) {
            let (a, b) = (p[0] & 0xFFF, p[1] & 0xFFF);
            f.push((a >> 4) as u8);
            f.push((((a & 15) << 4) | (b >> 8)) as u8);
            f.push(b as u8);
        }
        if f.len() < 4 {
            return false;
        }
        let got = ((f[f.len() - 2] as u16) << 8) | f[f.len() - 1] as u16;
        if gtor_crc(&f[..f.len() - 2]) != got {
            return false;
        }
        let status = f[f.len() - 3];
        let (cmd, comp, blk) = (
            (status >> 6) as usize & 3,
            (status >> 2) as usize & 3,
            status & 3,
        );
        let end = f.len() - 3;
        let mut body = String::new();
        if comp == 0 {
            let mut i = 0;
            while i < end {
                if f[i] == 0x1E {
                    break;
                }
                if f[i] == 0x1C && i + 1 < end {
                    i += 1;
                    body.push(if f[i] == 0x7E { '\x1e' } else { '\x1c' });
                    i += 1;
                    continue;
                }
                let c = f[i];
                body.push(if (0x20..0x7F).contains(&c) || c == b'\n' || c == b'\r' {
                    c as char
                } else {
                    '.'
                });
                i += 1;
            }
        } else {
            body = crate::common::hex(&f[..end]);
        }
        const CMDS: [&str; 4] = ["data", "changeover request", "disconnect", "connect"];
        const COMPS: [&str; 4] = [
            "",
            " Huffman (not expanded)",
            " swapped Huffman (not expanded)",
            "",
        ];
        let m = format!(
            "G-TOR {:.0} Bd {} block {}{}{}{}",
            self.baud,
            CMDS[cmd],
            blk,
            if is_golay { " (Golay form)" } else { "" },
            if invert { " (inverted)" } else { "" },
            COMPS[comp]
        );
        self.event(m);
        self.st.detail = format!("{} Bd", self.baud as i32);
        self.st.state = 2;
        self.st.good += 1;
        let mut text = String::new();
        if cmd == 0 && comp == 0 {
            text = body.clone();
            self.out(&body);
        } else if cmd == 3 || cmd == 2 {
            // connect / disconnect frames: show the raw call letters
            let mut call = String::new();
            for (i, &b) in f.iter().enumerate().take(20.min(end)) {
                let mut v = b;
                if i % 3 == 2 {
                    v = (((v & 0x0F) << 4) | (v >> 4)) & 0x7F;
                }
                if (0x20..0x7F).contains(&v) {
                    call.push(v as char);
                }
            }
            text = call.clone();
            self.event(format!("G-TOR {} frame, call field: {call}", CMDS[cmd]));
        }
        self.ev.gtor.push(GtorFrame {
            baud: self.baud,
            command: CMDS[cmd],
            block: blk,
            golay: is_golay,
            inverted: invert,
            text,
        });
        true
    }

    pub(super) fn gtor_try(&mut self, start: usize) -> bool {
        let n_bytes = (self.baud * 0.24).round() as usize;
        let n = n_bytes * 8;
        if self.mbits.len() < start + n {
            return false;
        }
        let nt = n / 12;
        let mut tri = vec![0i32; nt];
        for b in 0..12 {
            for (t, v) in tri.iter_mut().enumerate() {
                if self.mbits[start + b * nt + t] != 0 {
                    *v |= 1 << (11 - b);
                }
            }
        }
        let g: Vec<i32> = tri
            .iter()
            .map(|&t| self.golay[t as usize & 0xFFF] as i32)
            .collect();
        let inv: Vec<i32> = tri.iter().map(|&t| !t & 0xFFF).collect();
        let invg: Vec<i32> = inv.iter().map(|&t| self.golay[t as usize] as i32).collect();
        self.gtor_check(&tri, false, false)
            || self.gtor_check(&g, true, false)
            || self.gtor_check(&inv, false, true)
            || self.gtor_check(&invg, true, true)
    }

    pub(super) fn words_gtor(&mut self) {
        if self.golay.is_empty() {
            self.golay = gtor_golay_table();
        }
        let n = (self.baud * 1.92).round() as usize;
        let mut pos = 0;
        while self.mbits.len() > pos + n {
            if self.gtor_try(pos) {
                pos += n;
            } else {
                pos += 1;
            }
        }
        self.mbits.drain(..pos);
    }

    // ---- EFR (DIN 19244 frame) ----
    pub(super) fn words_efr(&mut self) {
        const W: usize = 11;
        while self.mbits.len() >= 200 && self.lock_off < 0 {
            let (mut bo, mut bp) = (-1i64, 0u8);
            let mut bs = 0.0;
            for pol in 0..2u8 {
                for off in 0..11 {
                    let (mut ok, mut tot) = (0, 0);
                    let mut w = 0;
                    while off + (w + 1) * W <= self.mbits.len() && w < 9 {
                        let mut v = 0;
                        for i in 0..11 {
                            v |= ((self.mbits[off + w * W + i] ^ pol) as i32) << i;
                        }
                        if v & 1 == 0 && (v >> 10) == 1 {
                            ok += 1;
                        }
                        tot += 1;
                        w += 1;
                    }
                    if tot >= 8 {
                        let s = ok as f64 / tot as f64;
                        if s > bs + 1e-9 {
                            bs = s;
                            bo = off as i64;
                            bp = pol;
                        }
                    }
                }
            }
            if bs < 0.9 || bo < 0 {
                self.mbits.drain(..11);
                continue;
            }
            self.mbits.drain(..bo as usize);
            self.lock_off = 0;
            self.lock_pol = bp;
        }
        if self.lock_off < 0 {
            return;
        }
        let mut pos = 0;
        while self.mbits.len() >= pos + W {
            let mut v = 0i32;
            for i in 0..W {
                v |= ((self.mbits[pos + i] ^ self.lock_pol) as i32) << i;
            }
            pos += W;
            if v & 1 != 0 || (v >> 10) != 1 {
                self.lock_err = self.lock_err * 0.9 + 1.0;
                if self.lock_err > 3.0 {
                    self.lock_off = -1;
                    self.lock_err = 0.0;
                    self.efr_bytes.clear();
                    break;
                }
                continue;
            }
            self.lock_err *= 0.9;
            let b = ((v >> 1) & 255) as u8;
            let p = (v >> 9) & 1;
            if (b.count_ones() & 1) as i32 != p {
                self.st.bad += 1;
                self.efr_bytes.clear();
                continue;
            }
            self.efr_bytes.push(b);
            if self.efr_bytes.len() > 4096 {
                self.efr_bytes.clear();
            }
            self.efr_parse();
        }
        self.mbits.drain(..pos);
    }
}
