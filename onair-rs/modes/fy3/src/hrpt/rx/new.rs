// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HRPT / AHRPT receiver (port of core/src/hrpt/hrpt_rx.cpp). MetOp AHRPT: QPSK, the phase
// ambiguity from the encoded sync word (two hits a frame apart under one of the 8 symmetries), soft
// Viterbi, CADUs, Reed-Solomon, space packets, AVHRR lines of APID 103 / 104. NOAA HRPT: BPSK,
// Manchester chips (both chip phases tried), 60-bit sync, minor frames. In the automatic setting the
// two are tried in turn (NOAA, retired, one time in three).

use super::*;

pub(super) fn noaa_deframer() -> Deframer {
    Deframer::new(noaa_sync60(), 60, NOAA_WORDS * 10, 5, 14, true)
}

impl HrptReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let var = AUTO_SEQ[0];
        HrptReceiver {
            id,
            rate,
            setting: None,
            var,
            auto_idx: 0,
            view: "colour".into(),
            dem: Demod::new(rate, var.symbol_rate(), var.modulation(), var.rolloff()),
            pairs: VecDeque::new(),
            pair_n: 0,
            aw: [0; 8],
            ahits: Default::default(),
            search_lock: false,
            xt: 0,
            vit: Viterbi::new(),
            sr: 0,
            in_frame: false,
            inv: false,
            frame_lock: false,
            frame_bits: 0,
            misses: 0,
            since_frame: 0,
            frame: vec![0; CODED_BYTES],
            drop_search: false,
            bad_run: 0,
            demux: BTreeMap::new(),
            prev_chip: 0.0,
            chip_n: 0,
            def: [noaa_deframer(), noaa_deframer()],
            def_use: None,
            pic: Picture::new("avhrr", "AVHRR", WIDTH, CHANNELS, MAX_LINES),
            have_line: false,
            last_ms: 0,
            last_idx: 0,
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            asm_hits: 0,
            packets: 0,
            packets_lost: 0,
            apid: [0; 4],
            vc_frames: BTreeMap::new(),
            lines: 0,
            scid: None,
            sat: None,
            onboard_ms: None,
            n_in: 0,
            next_pub: 0,
            next_sup: 0,
            last_good: None,
            last_asm: 0,
            var_start: 0,
            pending: Vec::new(),
        }
    }

    pub fn frames_ok(&self) -> u64 {
        self.frames_ok
    }

    pub fn frames_bad(&self) -> u64 {
        self.frames_bad
    }

    pub fn picture(&self) -> &Picture {
        &self.pic
    }

    pub fn satellite(&self) -> Option<&'static str> {
        self.sat
    }

    pub fn variant(&self) -> Variant {
        self.var
    }

    pub(super) fn sec(&self, s: f64) -> u64 {
        (s * self.rate) as u64
    }

    pub(super) fn set_variant(&mut self, v: Variant) {
        self.var = v;
        self.dem = Demod::new(self.rate, v.symbol_rate(), v.modulation(), v.rolloff());
        self.var_start = self.n_in;
        self.reset_chain();
    }

    pub(super) fn reset_chain(&mut self) {
        self.reset_search();
        self.search_lock = false;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.frame_bits = 0;
        self.misses = 0;
        self.since_frame = 0;
        self.drop_search = false;
        self.bad_run = 0;
        for d in self.demux.values_mut() {
            d.reset();
        }
        self.prev_chip = 0.0;
        self.chip_n = 0;
        self.def = [noaa_deframer(), noaa_deframer()];
        self.def_use = None;
    }

    pub(super) fn reset_search(&mut self) {
        self.pairs.clear();
        self.pair_n = 0;
        self.aw = [0; 8];
        for h in &mut self.ahits {
            h.clear();
        }
    }

    pub(super) fn symbol(&mut self, i: f32, q: f32) {
        match self.var {
            Variant::Noaa => self.chip(i),
            Variant::Metop => self.after_soft(sat8(i * 40.0), sat8(q * 40.0)),
        }
    }

    // ---- NOAA
    pub(super) fn chip(&mut self, c: f32) {
        self.chip_n += 1;
        let ph = (self.chip_n & 1) as usize;
        // first chip minus second: positive is a one
        let b = (self.prev_chip - c > 0.0) as u8;
        self.prev_chip = c;
        let use_now = match self.def_use {
            None => true,
            Some(u) => u == ph,
        };
        if !use_now {
            return;
        }
        let f = self.def[ph].push(b).map(|f| f.to_vec());
        if self.def_use.is_none() && self.def[ph].locked() {
            self.def_use = Some(ph);
            self.asm_hits += 1;
        } else if self.def_use.is_some() && !self.def[ph].locked() {
            self.def_use = None;
        }
        if let Some(f) = f {
            self.noaa_frame(&f);
        }
    }

    pub(super) fn noaa_frame(&mut self, f: &[u8]) {
        let w = unpack10(f, NOAA_WORDS);
        let Some(l) = decode_noaa_frame(&w) else {
            self.frames_bad += 1;
            return;
        };
        self.frames_ok += 1;
        self.asm_hits += 1;
        self.apid[2] += 1;
        self.last_good = Some(self.n_in);
        let id = noaa_scid(&w);
        self.scid = Some(id);
        self.sat = noaa_sat_name(id);
        self.place_line(&l);
    }

    // ---- MetOp
    pub(super) fn after_soft(&mut self, a: i8, b: i8) {
        if self.drop_search {
            self.drop_search = false;
            if self.search_lock {
                self.search_lock = false;
                self.frame_lock = false;
                self.reset_search();
            }
        }
        if self.search_lock {
            let (oa, ob) = xform(self.xt, a as i32, b as i32);
            self.vit_push(oa, ob);
            return;
        }
        self.pairs.push_back((a, b));
        let i = self.pair_n;
        self.pair_n += 1;
        let keep = (FRAME_PAIRS + 128) as usize;
        while self.pairs.len() > keep {
            self.pairs.pop_front();
        }
        self.ambiguity_step(a as i32, b as i32, i);
    }

    /// The encoded sync word in the hard decisions, per ambiguity; two hits a frame apart settle it.
    pub(super) fn ambiguity_step(&mut self, a: i32, b: i32, i: i64) {
        let pat = ccsds::encoded_asm();
        let mask = (1u64 << 52) - 1;
        for t in 0..8 {
            let (oa, ob) = xform(t, a, b);
            self.aw[t] = self.aw[t] << 2 | ((oa > 0) as u64) << 1 | (ob > 0) as u64;
            if i < 31 || ((self.aw[t] ^ pat) & mask).count_ones() > 7 {
                continue;
            }
            let h = &mut self.ahits[t];
            while h.front().is_some_and(|&f| f < i - FRAME_PAIRS) {
                h.pop_front();
            }
            let pair = h.front() == Some(&(i - FRAME_PAIRS));
            h.push_back(i);
            if h.len() > 64 {
                h.pop_front();
            }
            if pair {
                self.lock_ambiguity(t, i);
                return;
            }
        }
    }

    pub(super) fn lock_ambiguity(&mut self, t: usize, at: i64) {
        self.search_lock = true;
        self.xt = t;
        self.drop_search = false;
        self.bad_run = 0;
        self.since_frame = 0;
        self.last_asm = self.n_in;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        let pairs: Vec<(i8, i8)> = self.pairs.drain(..).collect();
        let base = self.pair_n - pairs.len() as i64;
        let from = (at - 31 - FRAME_PAIRS - 40 - base).max(0) as usize;
        for &(a, b) in &pairs[from.min(pairs.len())..] {
            let (oa, ob) = xform(t, a as i32, b as i32);
            self.vit_push(oa, ob);
        }
        self.reset_search();
    }

    pub(super) fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        if self.vit.out().is_empty() {
            return;
        }
        let out = std::mem::take(self.vit.out());
        for &bit in &out {
            self.frame_bit(bit);
        }
        let mut out = out;
        out.clear();
        *self.vit.out() = out;
    }

    pub(super) fn frame_bit(&mut self, bit: u8) {
        self.sr = self.sr << 1 | bit as u32;
        self.since_frame += 1;
        if self.in_frame {
            let by = &mut self.frame[self.frame_bits >> 3];
            *by = *by << 1 | (bit ^ self.inv as u8);
            self.frame_bits += 1;
            if self.frame_bits == CODED_BITS {
                self.in_frame = false;
                self.got_frame();
                self.since_frame = 0;
            }
            return;
        }
        let e = (self.sr ^ ccsds::ASM).count_ones();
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
                self.drop_search = true;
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
        } else if !self.frame_lock && self.since_frame > 3 * (CODED_BITS as u64 + 32) {
            // no sync word for three frames since the ambiguity was settled (a cycle slip turned the
            // constellation): search again at once
            self.drop_search = true;
        }
    }

    pub(super) fn start_frame(&mut self) {
        self.in_frame = true;
        self.frame_bits = 0;
        self.frame.fill(0);
        self.asm_hits += 1;
        self.last_asm = self.n_in;
    }

    pub(super) fn got_frame(&mut self) {
        let Some(c) = decode_cadu(&self.frame) else {
            self.frames_bad += 1;
            self.bad_run += 1;
            if self.bad_run >= 3 {
                self.drop_search = true;
            }
            return;
        };
        self.bad_run = 0;
        self.frames_ok += 1;
        self.rs_corrected += c.rs_errors as u64;
        self.last_good = Some(self.n_in);
        self.scid = Some(c.scid);
        self.sat = metop_sat_name(c.scid);
        *self.vc_frames.entry(c.vcid).or_default() += 1;
        let d = self.demux.entry(c.vcid).or_default();
        let lost0 = d.dropped;
        let mut pk = Vec::new();
        if c.fhp == 0x7FF || c.fhp < c.data.len() {
            d.push(c.counter, 1 << 24, c.fhp, &c.data, &mut pk);
        }
        self.packets_lost += d.dropped - lost0;
        for p in pk {
            self.packets += 1;
            if p.apid == APID_3A || p.apid == APID_3B {
                self.apid[if p.apid == APID_3A { 0 } else { 1 }] += 1;
                if let Some(l) = decode_avhrr_packet(&p.data) {
                    self.place_line(&l);
                }
            } else {
                self.apid[3] += 1;
            }
        }
    }

    /// A line's place from its on-board time (six lines a second), so lost lines leave gaps.
    pub(super) fn place_line(&mut self, l: &Line) {
        let idx = if self.have_line {
            let mut d = l.ms as f64 - self.last_ms as f64;
            if d < -43_200_000.0 {
                d += 86_400_000.0;
            }
            let n = (d / LINE_MS).round() as i64;
            if n < 0 {
                return;
            }
            if n > 20000 {
                self.last_idx + 1
            } else {
                self.last_idx + n as usize
            }
        } else {
            let sat = self.sat.unwrap_or(self.var.name());
            self.pending.push(
                Decode::new(self.id, format!("{sat}: AVHRR picture started"))
                    .field("satellite", sat)
                    .field("link", self.var.name()),
            );
            0
        };
        self.have_line = true;
        self.last_ms = l.ms;
        self.last_idx = idx;
        self.lines += 1;
        self.onboard_ms = Some(l.ms);
        self.pic.set_line16(idx, &l.px, 2);
    }

    // ---- supervision
    pub(super) fn supervise(&mut self) {
        let now = self.n_in;
        let good = self.last_good.unwrap_or(0);
        if self.var == Variant::Metop
            && self.search_lock
            && now.saturating_sub(good.max(self.last_asm)) > self.sec(3.0)
        {
            self.search_lock = false;
            self.frame_lock = false;
            self.reset_search();
        }
        let quiet = now.saturating_sub(good.max(self.var_start));
        let locked = match self.var {
            Variant::Metop => self.search_lock,
            Variant::Noaa => self.def_use.is_some(),
        };
        let wait = match self.var {
            Variant::Metop => 3.0,
            Variant::Noaa => 4.0,
        };
        if quiet > self.sec(wait) && !locked {
            match self.setting {
                None => {
                    self.auto_idx = (self.auto_idx + 1) % AUTO_SEQ.len();
                    self.set_variant(AUTO_SEQ[self.auto_idx]);
                }
                Some(v) => {
                    // the carrier may have been taken from a wrong line: look again
                    self.dem.reacquire();
                    self.var_start = now;
                    let _ = v;
                }
            }
        }
    }

    pub(super) fn state(&self) -> u8 {
        if self
            .last_good
            .is_some_and(|g| self.n_in.saturating_sub(g) < self.sec(2.0))
        {
            3
        } else if self.frame_lock || self.def_use.is_some() {
            2
        } else if self.dem.acquired && self.dem.carrier_lock > 0.5 {
            1
        } else {
            0
        }
    }

    // ---- output
    pub(super) fn image(&self) -> ImageOut {
        let mut im = if self.view == "colour" {
            self.pic
                .composite([1, 1, 0], [false; 3], "colour (2, 2, 1)", "colour")
        } else {
            let c = self.view.parse::<usize>().unwrap_or(1).clamp(1, CHANNELS) - 1;
            self.pic.channel_image(c, &format!("channel {}", c + 1))
        };
        im.key = "hrpt_avhrr".into();
        if let Some(s) = self.sat {
            im.title = format!("{s} {}", im.title);
        }
        im
    }
}
