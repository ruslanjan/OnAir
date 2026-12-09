// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame engine: sync word search and frame decoding over every variant.

use super::*;

impl Core {
    /// The bits of the symbols from `from` with variant v: bit 0 inverted / conjugated, the
    /// rest the PSK rotation.
    pub(super) fn variant_bits(&self, from: i64, v: usize, bits: &mut Vec<u8>) {
        bits.clear();
        let inv = v & 1 != 0;
        let rotn = v >> 1;
        let m = self.m;
        for &l0 in &self.s[(from - self.sym_base) as usize..] {
            let mut l = l0 as usize;
            if self.psk {
                if inv {
                    l = (m - l) % m;
                }
                if !self.d.differential {
                    l = (l + rotn) % m;
                }
            } else if inv {
                l = m - 1 - l;
            }
            let val = self.value_of[l.min(m - 1)];
            for k in (0..self.bps).rev() {
                bits.push(((val >> k) & 1) as u8);
            }
        }
    }

    pub(super) fn process(&mut self, fin: bool) {
        let end_sym = self.sym_base + self.s.len() as i64;
        if end_sym <= self.search_from {
            if self.s.len() > MAX_SYMBOLS {
                self.drop_before(end_sym - 16);
            }
            return;
        }
        let d = self.d.clone();
        let d = &d;
        let from = self.sym_base.max(self.search_from - 4);
        let mut variants = Vec::new();
        let try_inv = d.polarity == Polarity::Auto;
        let only_inv = d.polarity == Polarity::Inverted;
        let rots = if self.psk && !d.differential {
            self.m
        } else {
            1
        };
        for r in 0..rots {
            if !only_inv {
                variants.push(r << 1);
            }
            if try_inv || only_inv {
                variants.push((r << 1) | 1);
            }
        }
        let phases = stage::line_phases(d.line);
        let sl = d.sync.bits as usize;
        let mask = if sl >= 64 { !0u64 } else { (1u64 << sl) - 1 };
        let want = d.sync.value & mask;
        struct Dec {
            bits: Vec<u8>,
            pos: Vec<usize>,
        }
        struct Hit {
            sym: i64,
            errs: u32,
            var: usize,
            dec_start: usize,
        }
        let mut decs: Vec<Dec> = Vec::new();
        let mut hits: Vec<Hit> = Vec::new();
        let mut chips = Vec::new();
        let gate = d.squelch_db > 0.0;
        let relax_max = if d.cycle_symbols > 0 && self.lock_sym >= 0 {
            d.sync_max_errors
                .max((sl as u32 / 3).min((sl as u32).saturating_sub(1) / 2))
        } else {
            d.sync_max_errors
        };
        for &v in &variants {
            self.variant_bits(from, v, &mut chips);
            for ph in 0..phases {
                let mut pos = Vec::new();
                let bits = stage::line_decode(&chips, d.line, d.nrzi_toggle_on, ph, &mut pos);
                let mut wnd = 0u64;
                for i in 0..bits.len() {
                    wnd = ((wnd << 1) | u64::from(bits[i])) & mask;
                    if i + 1 < sl {
                        continue;
                    }
                    let errs = (wnd ^ want).count_ones();
                    if errs > relax_max {
                        continue;
                    }
                    let chip_start = pos[i + 1 - sl] as i64;
                    let sym = from + chip_start / self.bps as i64;
                    if errs > d.sync_max_errors
                        && !(self.lock_sym >= 0 && (sym - self.lock_sym).abs() <= 1)
                    {
                        continue;
                    }
                    if sym < self.search_from {
                        continue;
                    }
                    if gate && !self.s_open[(sym - self.sym_base) as usize] {
                        continue;
                    }
                    hits.push(Hit {
                        sym,
                        errs,
                        var: decs.len(),
                        dec_start: i + 1,
                    });
                }
                decs.push(Dec { bits, pos });
            }
        }
        hits.sort_by(|a, b| a.sym.cmp(&b.sym).then(a.errs.cmp(&b.errs)));
        let mut cursor = self.search_from;
        let mut pending: i64 = -1;
        let mut got = Vec::new();
        let mut last_bad: i64 = -1_000_000;
        for h in 0..hits.len() {
            let hit = &hits[h];
            if hit.sym < cursor {
                continue;
            }
            let dc = &decs[hit.var];
            let need_end = hit.sym + self.sync_syms + self.need_syms;
            if !fin && need_end > end_sym {
                pending = hit.sym;
                break;
            }
            let Some((mut f, used)) = decode_frame_bits(d, &dc.bits, hit.dec_start, true) else {
                pending = hit.sym;
                break;
            };
            self.st.sync_hits += 1;
            let good = !f.bytes.is_empty() && f.good();
            let s0 = (hit.sym - self.sym_base) as usize;
            if good {
                f.sync_errors = hit.errs;
                let n = (self.sync_syms as usize).min(self.s.len() - s0);
                let snr: f64 = self.s_snr[s0..s0 + n].iter().map(|x| f64::from(*x)).sum();
                f.snr_db = if n > 0 { snr / n as f64 } else { 0.0 };
                f.time_sec = self.t_pos[s0] / self.fs_in;
                let last_dec = (dc.pos.len() - 1).min(hit.dec_start + used.saturating_sub(1));
                let end_s = from + (dc.pos[last_dec] as i64 + 1) / self.bps as i64;
                got.push(f);
                cursor = (hit.sym + 1).max(end_s);
                last_bad = -1_000_000;
                if d.cycle_symbols > 0 {
                    self.lock_sym = hit.sym + d.cycle_symbols as i64;
                    self.lock_miss = 0;
                }
            } else {
                // a bad frame: shown only when asked, once per place, and only if no other
                // variant starts at the same symbol
                let good_same = hits.get(h + 1).is_some_and(|k| k.sym <= hit.sym + 1);
                if d.show_bad_frames
                    && !good_same
                    && hit.sym > last_bad + self.sync_syms
                    && !f.bytes.is_empty()
                {
                    f.sync_errors = hit.errs;
                    f.time_sec = self.t_pos[s0] / self.fs_in;
                    f.snr_db = f64::from(self.s_snr[s0]);
                    got.push(f);
                    last_bad = hit.sym;
                    self.st.bad_frames += 1;
                }
                if !good_same {
                    cursor = cursor.max(hit.sym + 1);
                }
            }
        }
        self.search_from = if pending >= 0 {
            cursor.max(pending)
        } else {
            cursor.max(if fin {
                end_sym
            } else {
                end_sym - self.sync_syms - 8
            })
        };
        // a frame that can never complete within the kept symbols is given up
        if self.s.len() > MAX_SYMBOLS && pending >= 0 {
            self.search_from = pending + 1;
        }
        while d.cycle_symbols > 0 && self.lock_sym >= 0 && self.lock_sym + 3 < self.search_from {
            self.lock_sym += d.cycle_symbols as i64;
            self.lock_miss += 1;
            if self.lock_miss > d.flywheel_misses {
                self.lock_sym = -1;
            }
        }
        self.drop_before(self.search_from - 16);
        for f in got {
            self.st.frames += 1;
            self.st.snr_db = f.snr_db;
            if self.out.len() < MAX_OUT {
                self.out.push(f);
            }
        }
    }
}
