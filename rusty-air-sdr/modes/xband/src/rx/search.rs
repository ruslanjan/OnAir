// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver of the links (port of core/src/xband/xband_rx.cpp): one receiver, one profile per mode.
// The demodulator, then the phase and pairing ambiguities settled by the sync word (the buffered symbols
// are searched under every hypothesis; a hypothesis is kept only when a frame decodes from it), the K = 7
// Viterbi or none, NRZ-M, the CADU layer and the instrument decoders. DMSP, Oceansat-2 and Kanopus-V have
// their own framing. `push_cadu` takes decoded CADUs (a .cadu file) without the demodulator.

use super::*;

impl XbandRx {
    pub fn new(p: Profile) -> Self {
        Self::with_rate(p, p.link().sample_rate)
    }

    pub fn with_rate(p: Profile, rate: f64) -> Self {
        let l = *p.link();
        let rate = if rate.is_finite() && rate > l.symbol_rate {
            rate
        } else {
            l.sample_rate
        };
        let frame_syms = if l.cadu > 0 {
            let bits = l.cadu * 8;
            match (l.fec, l.md) {
                (Fec::Conv, Mod::Bpsk) => bits * 2,
                (Fec::Conv, _) => bits,
                (_, Mod::Bpsk) => bits,
                _ => bits / 2,
            }
        } else {
            0
        };
        let def = match p {
            Profile::Dmsp => Deframer::new(DMSP_SYNC, 13, 150, 0, 5, true),
            _ if l.cadu > 0 => Deframer::new(ASM as u64, 32, l.cadu * 8, 3, 10, true),
            _ => Deframer::new(ASM as u64, 32, 64, 3, 10, true),
        };
        let mk_os = || {
            let mut d = Deframer::new(OCM_SYNC, 34, OCM_FRAME * 8, 2, 6, false);
            d.set_confirm(true);
            d
        };
        XbandRx {
            p,
            l,
            id: ModeId(l.id),
            rate,
            dem: Demod::new(rate, l.symbol_rate, l.md, l.alpha),
            cadu: Cadu::new(&l),
            cadu_plain: (p == Profile::ProbaS).then(|| Cadu::without_randomiser(&l)),
            inst: Instruments::new(p),
            st: Stats::default(),
            sym_i: Vec::new(),
            sym_q: Vec::new(),
            locked: false,
            hyp_t: 0,
            hyp_al: 0,
            frame_syms,
            since_search: 0,
            pending: None,
            align_done: false,
            prev_i: 0,
            prev_q: 0,
            nrz_prev: 0,
            vit: Viterbi::new(),
            def,
            os_def: [mk_os(), mk_os()],
            os_prev: [0; 2],
            kan: Kanopus::new(),
            tmp: Vec::new(),
            n_in: 0,
            last_frame_n: 0,
            next_pub: 0,
            next_img: 0,
            seen: BTreeSet::new(),
            decodes: Vec::new(),
            syms: Vec::new(),
        }
    }

    pub fn profile(&self) -> Profile {
        self.p
    }

    pub fn frames_ok(&self) -> u64 {
        self.st.blocks_ok
    }

    pub fn frames_bad(&self) -> u64 {
        self.st.blocks_bad
    }

    pub fn rs_corrected(&self) -> u64 {
        self.st.rs_corrected
    }

    pub fn lock_phase(&self) -> &str {
        &self.st.phase
    }

    pub fn cfo(&self) -> f64 {
        self.dem.current_cfo()
    }

    pub(super) fn reset_state(&mut self) {
        self.dem.reset();
        self.locked = false;
        self.sym_i.clear();
        self.sym_q.clear();
        self.since_search = 0;
        self.def.reset();
        for d in &mut self.os_def {
            d.reset();
        }
        self.vit.reset();
        self.pending = None;
        self.prev_i = 0;
        self.prev_q = 0;
        self.nrz_prev = 0;
        self.kan = Kanopus::new();
        self.last_frame_n = self.n_in;
        self.st.state = 0;
        self.st.frame_lock = false;
        self.inst.reset();
    }

    // ---- bits after the (optional) convolutional decoder ----
    #[inline]
    pub(super) fn out_bit(&mut self, mut b: u8) {
        if self.l.nrzm {
            let d = b ^ self.nrz_prev;
            self.nrz_prev = b;
            b = d;
        }
        if let Some(f) = self.def.push(b) {
            self.tmp.clear();
            self.tmp.extend_from_slice(f);
            self.frame();
        }
    }

    pub(super) fn vit_push(&mut self, a: f32, b: f32) {
        // G2 is inverted on the link; the Viterbi expects it not inverted
        self.vit.push(sat8(a * 40.0) as i32, sat8(-b * 40.0) as i32);
        if self.vit.out().len() >= 256 {
            let o = std::mem::take(self.vit.out());
            for &x in &o {
                self.out_bit(x);
            }
            let mut o = o;
            o.clear();
            *self.vit.out() = o;
        }
    }

    pub(super) fn serial_coded(&mut self, v: f32) {
        if self.hyp_al == 1 && !self.align_done {
            self.align_done = true;
            return;
        }
        match self.pending.take() {
            None => self.pending = Some(v),
            Some(a) => self.vit_push(a, v),
        }
    }

    /// One symbol under the locked hypothesis.
    pub(super) fn path_symbol(&mut self, i: f32, q: f32) {
        let (t, l) = (self.hyp_t, self.l);
        if l.md == Mod::Oqpsk {
            let a0 = if t & 1 != 0 { -i } else { i };
            let b0 = if t & 2 != 0 { -q } else { q };
            if l.fec == Fec::Conv {
                self.serial_coded(a0);
                self.serial_coded(b0);
            } else {
                let (mut bi, mut bq) = ((a0 > 0.0) as u8, (b0 > 0.0) as u8);
                if l.rail_diff {
                    let (di, dq) = (bi ^ self.prev_i, bq ^ self.prev_q);
                    self.prev_i = bi;
                    self.prev_q = bq;
                    bi = di;
                    bq = dq;
                }
                self.out_bit(bi);
                self.out_bit(bq);
            }
            return;
        }
        if l.fec == Fec::Conv {
            if l.md == Mod::Bpsk {
                if self.hyp_al == 1 && self.pending.is_none() && !self.align_done {
                    self.align_done = true;
                    return;
                }
                match self.pending.take() {
                    None => self.pending = Some(i),
                    Some(p) => {
                        let (mut a, mut b) = (p, i);
                        if t & 1 != 0 {
                            a = -a;
                            b = -b;
                        }
                        if t & 2 != 0 {
                            std::mem::swap(&mut a, &mut b);
                        }
                        self.vit_push(a, b);
                    }
                }
                return;
            }
            let (ta, tb) = xform(t, i, q);
            if self.hyp_al == 0 {
                self.vit_push(ta, tb);
                return;
            }
            if let Some(p) = self.pending {
                self.vit_push(p, ta);
            }
            self.pending = Some(tb);
            return;
        }
        // uncoded
        if l.md == Mod::Bpsk {
            self.out_bit((i > 0.0) as u8);
            return;
        }
        let (ta, tb) = xform(t, i, q);
        let (mut bi, mut bq) = ((ta > 0.0) as u8, (tb > 0.0) as u8);
        if l.rail_diff {
            let (di, dq) = (bi ^ self.prev_i, bq ^ self.prev_q);
            self.prev_i = bi;
            self.prev_q = bq;
            bi = di;
            bq = dq;
        }
        self.out_bit(bi);
        self.out_bit(bq);
    }

    pub(super) fn symbol(&mut self, i: f32, q: f32) {
        if self.l.cadu == 0 {
            self.special(i, q);
            return;
        }
        if self.locked {
            self.path_symbol(i, q);
            return;
        }
        self.sym_i.push(i);
        self.sym_q.push(q);
        let fs = self.frame_syms;
        let cap = fs * 3 + 800;
        // trim in steps of a frame
        if self.sym_i.len() > cap + fs.max(1000) {
            let cut = self.sym_i.len() - cap;
            self.sym_i.drain(..cut);
            self.sym_q.drain(..cut);
        }
        self.since_search += 1;
        if self.since_search >= fs.max(1000) && self.sym_i.len() >= fs * 2 + 800 {
            self.since_search = 0;
            self.search();
        }
    }

    pub(super) fn search(&mut self) {
        let l = self.l;
        let np = self.sym_i.len();
        let n_t = if l.md == Mod::Qpsk { 8 } else { 4 };
        let n_al = if l.fec == Fec::Conv { 2 } else { 1 };
        let si = std::mem::take(&mut self.sym_i);
        let sq = std::mem::take(&mut self.sym_q);
        let mut found = None;
        'hyp: for t in 0..n_t {
            for al in 0..n_al {
                if l.fec == Fec::Conv {
                    // the encoded sync word, in code bits; the first 6 pairs depend on the bits before it
                    let pat0 = encoded_asm(false, l.nrzm);
                    let pat1 = encoded_asm(true, true);
                    let mask = (1u64 << 52) - 1;
                    let mut w = 0u64;
                    let mut seed = 0f32;
                    let mut hits = Vec::new();
                    for i in 0..np {
                        let (a, b);
                        match l.md {
                            Mod::Oqpsk => {
                                let s0 = if t & 1 != 0 { -si[i] } else { si[i] };
                                let s1 = if t & 2 != 0 { -sq[i] } else { sq[i] };
                                if al == 0 {
                                    (a, b) = (s0, s1);
                                } else {
                                    if i == 0 {
                                        seed = s1;
                                        continue;
                                    }
                                    (a, b) = (seed, s0);
                                    seed = s1;
                                }
                            }
                            Mod::Bpsk => {
                                if 2 * i + 1 + al >= np {
                                    break;
                                }
                                let (mut x, mut y) = (si[2 * i + al], si[2 * i + 1 + al]);
                                if t & 1 != 0 {
                                    x = -x;
                                    y = -y;
                                }
                                if t & 2 != 0 {
                                    std::mem::swap(&mut x, &mut y);
                                }
                                (a, b) = (x, y);
                            }
                            Mod::Qpsk => {
                                let (ta, tb) = xform(t, si[i], sq[i]);
                                if al == 0 {
                                    (a, b) = (ta, tb);
                                } else {
                                    if i == 0 {
                                        w = 0;
                                        seed = tb;
                                        continue;
                                    }
                                    (a, b) = (seed, ta);
                                    seed = tb;
                                }
                            }
                        }
                        w = w << 2 | ((a > 0.0) as u64) << 1 | (b > 0.0) as u64;
                        if i >= 31
                            && (((w ^ pat0) & mask).count_ones() <= 10
                                || (l.nrzm && ((w ^ pat1) & mask).count_ones() <= 10))
                        {
                            hits.push(i);
                        }
                    }
                    let want = l.cadu * 8;
                    if let Some(at) = pair_at(&hits, want) {
                        if self.lock_on(t, al, at as i64 + 1 - want as i64, &si, &sq) {
                            found = Some(());
                            break 'hyp;
                        }
                    }
                    continue;
                }
                // uncoded: the sync word in the bit stream of this ambiguity, both polarities
                let (mut pi, mut pq, mut nz) = (0u8, 0u8, 0u8);
                let mut w = 0u32;
                let mut hits = Vec::new();
                let mut ob = |mut b: u8, idx: usize| {
                    if l.nrzm {
                        let d = b ^ nz;
                        nz = b;
                        b = d;
                    }
                    w = w << 1 | b as u32;
                    let (d0, d1) = ((w ^ ASM).count_ones(), (!w ^ ASM).count_ones());
                    if idx >= 31 && (d0 <= 2 || d1 <= 2) && hits.len() < 4096 {
                        hits.push(idx);
                    }
                };
                for i in 0..np {
                    if l.md == Mod::Bpsk {
                        ob((si[i] > 0.0) as u8, i);
                        continue;
                    }
                    let (ta, tb) = if l.md == Mod::Oqpsk {
                        (
                            if t & 1 != 0 { -si[i] } else { si[i] },
                            if t & 2 != 0 { -sq[i] } else { sq[i] },
                        )
                    } else {
                        xform(t, si[i], sq[i])
                    };
                    let (mut bi, mut bq) = ((ta > 0.0) as u8, (tb > 0.0) as u8);
                    if l.rail_diff {
                        let (di, dq) = (bi ^ pi, bq ^ pq);
                        pi = bi;
                        pq = bq;
                        bi = di;
                        bq = dq;
                    }
                    ob(bi, 2 * i);
                    ob(bq, 2 * i + 1);
                }
                let fb = l.cadu * 8;
                if let Some(at) = pair_at(&hits, fb) {
                    let per = if l.md == Mod::Bpsk { 1 } else { 2 };
                    if self.lock_on(t, 0, (at as i64 + 1 - fb as i64) / per, &si, &sq) {
                        found = Some(());
                        break 'hyp;
                    }
                }
            }
        }
        if found.is_none() {
            self.sym_i = si;
            self.sym_q = sq;
            if self.sym_i.len() > self.frame_syms * 3 {
                self.st.state = self.st.state.max(1);
            }
        }
    }

    /// Replays the buffer under a hypothesis; kept only when a frame decoded (a wrong pairing of a rate 1/2 BPSK
    /// stream can look like the sync word for one frame).
    pub(super) fn lock_on(
        &mut self,
        t: usize,
        al: usize,
        from: i64,
        si: &[f32],
        sq: &[f32],
    ) -> bool {
        self.hyp_t = t;
        self.hyp_al = al;
        self.locked = true;
        self.vit.reset();
        self.def.reset();
        self.pending = None;
        self.align_done = false;
        self.prev_i = 0;
        self.prev_q = 0;
        self.nrz_prev = 0;
        let (ok0, hits0, bad0) = (self.st.blocks_ok, self.st.asm_hits, self.st.blocks_bad);
        let mut start = (from - 200).max(0) as usize;
        if self.l.md == Mod::Bpsk && self.l.fec == Fec::Conv {
            start = ((from - 200) * 2).max(0) as usize + al;
            self.align_done = true;
        }
        for k in start..si.len() {
            self.path_symbol(si[k], sq[k]);
        }
        let good = self.st.blocks_ok > ok0 || (self.l.rs_i == 0 && self.st.asm_hits >= hits0 + 2);
        if !good {
            self.locked = false;
            self.st.blocks_bad = bad0;
            return false;
        }
        self.st.phase = format!("sync word found, ambiguity {t}, pairing {al}");
        self.decodes.push(
            Decode::new(self.id, format!("{}: {}", self.l.name, self.st.phase))
                .field("ambiguity", t)
                .field("pairing", al),
        );
        self.last_frame_n = self.n_in;
        true
    }

    // ---- frames ----
    pub(super) fn frame(&mut self) {
        self.st.asm_hits += 1;
        let raw = if self.cadu_plain.is_some() {
            self.tmp.clone()
        } else {
            Vec::new()
        };
        let mut e = self.cadu.decode(&mut self.tmp);
        if e.is_none() {
            if let Some(c) = &self.cadu_plain {
                // Proba-1 and Proba-2 are not randomised
                self.tmp.copy_from_slice(&raw);
                e = c.decode(&mut self.tmp);
            }
        }
        match e {
            None => {
                self.st.blocks_bad += 1;
                self.st.state = self.st.state.max(2);
            }
            Some(e) => {
                self.st.rs_corrected += e as u64;
                self.accept();
            }
        }
    }
}
