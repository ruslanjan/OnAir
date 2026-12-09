// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
// instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//
// Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
// the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
// whose pair alignment and polarity are found from the path metrics, the differential decoder, the
// sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
// slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::*;

impl Fy3Receiver {
    /// `product` 0 AHRPT, 1 MPT; `rate` the input sample rate.
    pub fn new(id: ModeId, product: u8, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let mut r = Fy3Receiver {
            id,
            product: product.min(1),
            rate,
            preset: 0,
            rs_user: 0.0,
            view: "colour".into(),
            rs: 2.6e6,
            alpha: 0.5,
            rs_measured: 0.0,
            auto_idx: 0,
            meter: None,
            dem: Demod::new(rate, 2.6e6, Mod::Qpsk, 0.5),
            sym_abs: 0,
            sb_i: Vec::new(),
            sb_q: Vec::new(),
            buf_start: 0,
            hold: 0,
            rail_locked: false,
            rail_t: [0; 2],
            rail_q: [0.0; 2],
            hyp: 0,
            phase_abs: 0,
            first: None,
            vit: [Viterbi::new(), Viterbi::new()],
            dd: [DiffDecoder::default(); 8],
            sr_w: [0; 8],
            bit_cnt: 0,
            last_hit: [0; 8],
            confirm: [0; 8],
            sr: 0,
            in_frame: false,
            inv: false,
            frame_lock: false,
            frame_bits: 0,
            misses: 0,
            since_frame: 0,
            frame: vec![0; CODED_BYTES],
            streams: BTreeMap::new(),
            imgs: BTreeMap::new(),
            inst_stat: BTreeMap::new(),
            vc_frames: BTreeMap::new(),
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            asm_hits: 0,
            lines: 0,
            scid: None,
            last_vcdu: None,
            onboard_ms: None,
            n_in: 0,
            next_pub: 0,
            next_sup: 0,
            last_good: None,
            rail_at: 0,
            start: 0,
            last_acq: 0,
            pending: Vec::new(),
        };
        r.restart();
        r
    }

    // ---- accessors (tests)
    pub fn frames_ok(&self) -> u64 {
        self.frames_ok
    }

    pub fn frames_bad(&self) -> u64 {
        self.frames_bad
    }

    pub fn symbol_rate(&self) -> f64 {
        self.rs
    }

    pub fn measured_rate(&self) -> f64 {
        self.rs_measured
    }

    pub fn satellite(&self) -> Option<&'static str> {
        self.scid.and_then(sat_index_by_scid).map(|i| SATS[i].name)
    }

    pub fn picture(&self, inst: Inst) -> Option<&Picture> {
        self.imgs.get(&inst).map(|i| &i.pic)
    }

    pub fn rail_arrangement(&self) -> Option<usize> {
        self.rail_locked.then_some(self.hyp)
    }

    pub(super) fn sec(&self, s: f64) -> u64 {
        (s * self.rate) as u64
    }

    // ---- set-up
    pub(super) fn pick_rate(&mut self) {
        let ps = presets(self.product);
        if self.rs_user > 0.0 {
            self.rs = self.rs_user;
            self.alpha = ps
                .iter()
                .find(|p| (p.rs - self.rs).abs() < 0.01 * self.rs)
                .map(|p| p.alpha)
                .unwrap_or(if self.rs < 10e6 { 0.5 } else { 0.35 });
        } else if self.preset > 0 {
            let p = &ps[(self.preset - 1).min(ps.len() - 1)];
            self.rs = p.rs;
            self.alpha = p.alpha;
        } else {
            let c = candidates(self.product, self.rate);
            let (r, a) = if c.is_empty() {
                (ps[0].rs, ps[0].alpha)
            } else {
                c[self.auto_idx % c.len()]
            };
            self.rs = r;
            self.alpha = a;
        }
    }

    pub(super) fn want_rate_search(&self) -> bool {
        if self.rs_user > 0.0 || self.preset > 0 {
            return false;
        }
        candidates(self.product, self.rate)
            .iter()
            .filter(|c| self.rate >= 1.1 * c.0)
            .count()
            >= 2
    }

    pub(super) fn rate_fits(&self) -> bool {
        self.rate >= work_rate(self.rs) - 1.0
    }

    /// Back to the start: the symbol rate (measured or picked), a new demodulator, a new code search.
    pub(super) fn restart(&mut self) {
        self.pick_rate();
        self.rs_measured = 0.0;
        self.meter = self.want_rate_search().then(RateMeter::new);
        self.new_demod();
    }

    pub(super) fn new_demod(&mut self) {
        self.dem = Demod::new(self.rate, self.rs, Mod::Qpsk, self.alpha);
        self.start = self.n_in;
        self.last_acq = self.n_in;
        self.reset_chain();
    }

    pub(super) fn reset_chain(&mut self) {
        self.sb_i.clear();
        self.sb_q.clear();
        self.hold = 0;
        self.rail_locked = false;
        self.first = None;
        self.vit[0].reset();
        self.vit[1].reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.frame_bits = 0;
        self.misses = 0;
        self.since_frame = 0;
        self.rail_q = [0.0; 2];
    }

    pub(super) fn rate_done(&mut self) {
        let cands = candidates(self.product, self.rate);
        let res = self
            .meter
            .as_ref()
            .and_then(|m| m.result(self.rate, &cands));
        self.meter = None;
        match res {
            Some((rs, a, _)) => {
                self.rs = rs;
                self.alpha = a;
                self.rs_measured = rs;
            }
            None => {
                self.auto_idx += 1;
                self.pick_rate();
            }
        }
        self.new_demod();
    }

    // ---- the two-rail code
    pub(super) fn soft(&mut self, i: i8, q: i8) {
        self.sym_abs += 1;
        if self.rail_locked {
            self.live_symbol(i, q);
            return;
        }
        if self.hold > 0 {
            self.hold -= 1;
            return;
        }
        if self.sb_i.is_empty() {
            self.buf_start = self.sym_abs - 1;
        }
        self.sb_i.push(i);
        self.sb_q.push(q);
        if self.sb_i.len() >= SEARCH_SYMS {
            self.rail_search();
            self.sb_i.clear();
            self.sb_q.clear();
            if !self.rail_locked {
                self.hold = (self.rs * 0.15) as u64;
            }
        }
    }

    /// The pairing and polarity of each rail's code from the path metrics, then the arrangement of the
    /// rails from the sync word in the decoded bits.
    pub(super) fn rail_search(&mut self) {
        // pairings a half turn apart decode the same code complemented (the differential decoder takes
        // that out): of the 8 symmetries 4 differ, with 2 alignments 8 hypotheses a rail
        const KT: [usize; 4] = [0, 1, 4, 5];
        let n = self.sb_i.len();
        let rails = [&self.sb_i, &self.sb_q];
        let mut sc = [[0f64; 8]; 2];
        for r in 0..2 {
            let rail = rails[r];
            for a in 0..2 {
                let mut s = 0f64;
                let mut k = a;
                while k + 1 < n {
                    s += (rail[k] as f64).abs() + (rail[k + 1] as f64).abs();
                    k += 2;
                }
                let nrm = s.max(1.0);
                for (ti, &t) in KT.iter().enumerate() {
                    let mut v = Viterbi::new();
                    let mut k = a;
                    while k + 1 < n {
                        let (oa, ob) = xform(t, rail[k] as i32, rail[k + 1] as i32);
                        v.push(oa, ob);
                        if v.out().len() > 8192 {
                            v.out().clear();
                        }
                        k += 2;
                    }
                    sc[r][a * 4 + ti] = v.score() / nrm;
                }
            }
        }
        // the alignment where both rails have a code
        let (mut best_tot, mut ba, mut bti) = (f64::MIN, 0usize, [0usize; 2]);
        for a in 0..2 {
            let mut t = [0usize; 2];
            for (r, tr) in t.iter_mut().enumerate() {
                for k in 1..4 {
                    if sc[r][a * 4 + k] > sc[r][a * 4 + *tr] {
                        *tr = k;
                    }
                }
            }
            let tot = sc[0][a * 4 + t[0]] + sc[1][a * 4 + t[1]];
            if tot > best_tot {
                best_tot = tot;
                ba = a;
                bti = t;
            }
        }
        let bt = [KT[bti[0]], KT[bti[1]]];
        let mut found = true;
        for r in 0..2 {
            let me = ba * 4 + bti[r];
            let q = sc[r][me];
            // the wrong pairings all decode noise and score alike; the right one must stand clear
            let others: Vec<f64> = (0..8).filter(|&i| i != me).map(|i| sc[r][i]).collect();
            let mean = others.iter().sum::<f64>() / 7.0;
            let mx = others.iter().copied().fold(f64::MIN, f64::max);
            let var = others.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / 6.0;
            let sd = var.sqrt().max(0.0015);
            self.rail_q[r] = ((q - mean) / 0.25).clamp(0.0, 1.0) as f32;
            if !(q - mx > 3.0 * sd && q - mean > 8.0 * sd) {
                found = false;
            }
        }
        if !found {
            return;
        }
        // decode the window with the pairing found; the sync word under the 8 arrangements
        let mut bits: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
        for r in 0..2 {
            let rail = rails[r];
            let mut v = Viterbi::new();
            let mut k = ba;
            while k + 1 < n {
                let (oa, ob) = xform(bt[r], rail[k] as i32, rail[k + 1] as i32);
                v.push(oa, ob);
                k += 2;
            }
            v.flush();
            bits[r] = std::mem::take(v.out());
        }
        let m = bits[0].len().min(bits[1].len());
        let (mut best_h, mut best_pairs) = (None, 0usize);
        for h in 0..8 {
            let mut dd = DiffDecoder::default();
            let mut hits = Vec::new();
            let mut w = 0u32;
            let mut i = 0usize;
            for k in 0..m {
                let (hi, lo) = arrange(h, &mut dd, bits[0][k], bits[1][k]);
                for b in [hi, lo] {
                    w = w << 1 | b as u32;
                    if i >= 31 {
                        let e = (w ^ ASM).count_ones();
                        if e <= 4 || 32 - e <= 4 {
                            hits.push(i);
                        }
                    }
                    i += 1;
                }
            }
            let mut pairs = 0;
            for x in 0..hits.len() {
                for y in x + 1..hits.len() {
                    if hits[y] - hits[x] == CADU_BYTES * 8 {
                        pairs += 1;
                    }
                }
            }
            if pairs > best_pairs {
                best_pairs = pairs;
                best_h = Some(h);
            }
        }
        let Some(h) = best_h else { return };
        self.rail_locked = true;
        self.rail_t = bt;
        self.hyp = h;
        self.phase_abs = (self.buf_start + ba as u64) & 1;
        self.first = None;
        self.vit[0].reset();
        self.vit[1].reset();
        self.dd = [DiffDecoder::default(); 8];
        self.sr_w = [0; 8];
        self.confirm = [0; 8];
        self.last_hit = [0; 8];
        self.bit_cnt = 0;
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.misses = 0;
        self.since_frame = 0;
        self.rail_at = self.n_in;
    }

    pub(super) fn live_symbol(&mut self, i: i8, q: i8) {
        let k = self.sym_abs - 1;
        if k & 1 == self.phase_abs {
            self.first = Some((i, q));
            return;
        }
        let Some((fi, fq)) = self.first.take() else {
            return;
        };
        let (a, b) = xform(self.rail_t[0], fi as i32, i as i32);
        self.vit[0].push(a, b);
        let (a, b) = xform(self.rail_t[1], fq as i32, q as i32);
        self.vit[1].push(a, b);
        let n = self.vit[0].out().len().min(self.vit[1].out().len());
        if n == 0 {
            return;
        }
        let o0: Vec<u8> = self.vit[0].out().drain(..n).collect();
        let o1: Vec<u8> = self.vit[1].out().drain(..n).collect();
        for m in 0..n {
            // all eight arrangements run side by side: the one in use feeds the frames, the others
            // watch for the sync word
            for h in 0..8 {
                let (hi, lo) = arrange(h, &mut self.dd[h], o0[m], o1[m]);
                if h == self.hyp {
                    self.frame_bit(hi);
                    self.frame_bit(lo);
                    self.sr_w[h] = self.sr_w[h] << 2 | (hi as u32) << 1 | lo as u32;
                } else {
                    self.watch_bit(h, hi);
                    self.watch_bit(h, lo);
                }
            }
            self.bit_cnt += 2;
        }
    }

    pub(super) fn watch_bit(&mut self, h: usize, bit: u8) {
        self.sr_w[h] = self.sr_w[h] << 1 | bit as u32;
        let e = (self.sr_w[h] ^ ASM).count_ones();
        if e.min(32 - e) > 4 {
            return;
        }
        let at = self.bit_cnt;
        let frame = (CADU_BYTES * 8) as i64;
        if self.last_hit[h] > 0 && at - self.last_hit[h] > frame + 4 {
            self.confirm[h] = 0;
        }
        if self.last_hit[h] > 0 && (at - self.last_hit[h] - frame).abs() <= 1 {
            self.confirm[h] += 1;
        }
        self.last_hit[h] = at;
        // the arrangement in use has lost its frames and this one finds them: take it
        let stale = self
            .last_good
            .is_none_or(|g| self.n_in.saturating_sub(g) > self.sec(0.15));
        if self.confirm[h] >= 2 && (!self.frame_lock || stale) {
            self.hyp = h;
            self.sr = self.sr_w[h];
            self.in_frame = false;
            self.frame_lock = false;
            self.misses = 0;
            self.since_frame = 0;
            self.confirm = [0; 8];
        }
    }

    // ---- frames
    pub(super) fn frame_bit(&mut self, bit: u8) {
        self.sr = self.sr << 1 | bit as u32;
        self.since_frame += 1;
        if self.in_frame {
            let v = bit ^ self.inv as u8;
            let by = &mut self.frame[self.frame_bits >> 3];
            *by = *by << 1 | v;
            self.frame_bits += 1;
            if self.frame_bits == CODED_BITS {
                self.in_frame = false;
                self.got_frame();
                self.since_frame = 0;
            }
            return;
        }
        let e = (self.sr ^ ASM).count_ones();
        let ei = 32 - e;
        if self.frame_lock {
            if self.since_frame < 32 {
                return;
            }
            if e.min(ei) <= 10 {
                self.misses = 0;
            } else {
                self.misses += 1;
            }
            if self.misses > 4 {
                self.frame_lock = false;
            } else {
                if e.min(ei) <= 10 {
                    self.inv = ei < e;
                }
                self.start_frame();
                return;
            }
        }
        if e <= 3 || ei <= 3 {
            self.inv = ei < e;
            self.start_frame();
            self.frame_lock = true;
            self.misses = 0;
        }
    }

    pub(super) fn start_frame(&mut self) {
        self.in_frame = true;
        self.frame_bits = 0;
        self.frame.fill(0);
        self.asm_hits += 1;
    }
}
