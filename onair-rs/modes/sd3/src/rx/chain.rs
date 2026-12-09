// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

impl Chain {
    pub(super) fn new(id: ModeId, profile: Profile, link: Link, dec_rate: f64) -> Self {
        let fb = link.frame_bits.max(64);
        let mut def = vec![Deframer::new(link.sync as u64, 32, fb, 3, 9, true); 4];
        match profile {
            Profile::Mdl => def = vec![Deframer::new(MDL_SYNC as u64, 32, 464 * 8, 3, 9, true); 4],
            Profile::Gvar => def = vec![Deframer::new(GVAR_SYNC, 64, GVAR_BYTES * 8, 6, 14, false)],
            _ => {}
        }
        Chain {
            id,
            profile,
            link,
            simple_qpsk: !link.conv && matches!(link.md, Mod::Qpsk | Mod::Oqpsk) && !link.nrzm,
            burst_link: matches!(profile, Profile::Geoscan | Profile::Erminaz),
            nrz_prev: 0,
            qdiff_prev: 0,
            qdiff_have: false,
            def,
            def_use: None,
            burst: BurstDeframer::new(link.sync, link.frame_bits, 4),
            lucky: (profile == Profile::Lucky7).then(|| Lucky7Burst::new(dec_rate, link.sym)),
            spino: Default::default(),
            coded_pat: encoded_sync(link.sync, link.nrzm),
            soft: Vec::new(),
            soft_since: 0,
            search_lock: false,
            xt: 0,
            slip: false,
            vit: Viterbi::new(),
            conv_half: false,
            conv_carry: 0,
            slip_carry: 0,
            now: 0.0,
            asm_hits: 0,
            ok: 0,
            bad: 0,
            rs_fixed: 0,
            last_good: -1e9,
            vcid: [0; 64],
            last_ids: None,
            log: VecDeque::new(),
            decodes: Vec::new(),
            budget: DECODES_PER_SEC,
            budget_t: 0.0,
            skipped: 0,
            last_text: String::new(),
            vis: Picture::new(
                "gvar_vis",
                "GOES GVAR visible",
                GVAR_IR_WIDTH / 4,
                1,
                GVAR_LINES + 1,
            ),
            ir: Picture::new(
                "gvar_ir",
                "GOES GVAR infrared",
                GVAR_IR_WIDTH / 4,
                4,
                GVAR_LINES + 1,
            ),
            lines: 0,
            tables_dirty: false,
        }
    }

    pub(super) fn take_budget(&mut self) -> bool {
        let dt = self.now - self.budget_t;
        self.budget_t = self.now;
        if dt > 0.0 {
            self.budget = (self.budget + dt * DECODES_PER_SEC).min(DECODES_PER_SEC);
        }
        if self.budget >= 1.0 {
            self.budget -= 1.0;
            true
        } else {
            self.skipped += 1;
            false
        }
    }

    pub(super) fn log(&mut self, f: &[u8], ok: bool) {
        self.log.push_back(LogRow {
            t: self.now,
            ids: if matches!(self.profile, Profile::Gvar | Profile::Mdl) || self.profile.cubesat() {
                None
            } else {
                frame_ids(f)
            },
            bytes: f.len(),
            ok,
            hex: hex(f, 24),
        });
        while self.log.len() > LOG_ROWS {
            self.log.pop_front();
        }
        self.tables_dirty = true;
    }

    pub(super) fn good(&mut self) {
        self.ok += 1;
        self.last_good = self.now;
    }

    pub(super) fn emit(&mut self, d: Decode) {
        if self.take_budget() {
            self.decodes.push(d);
        }
    }

    pub(super) fn on_frame(&mut self, f: &[u8]) {
        self.asm_hits += 1;
        match self.profile {
            Profile::Gvar => return self.gvar_frame(f),
            Profile::Mdl => {
                let mut v = f[..464.min(f.len())].to_vec();
                for b in v.iter_mut().skip(4) {
                    *b ^= 0xFF;
                }
                self.good();
                self.log(&v, true);
                let d = Decode::new(self.id, format!("MDL frame, {} bytes", v.len()))
                    .field("link", self.link.name)
                    .field("data", hex(&v[4..], 64));
                self.emit(d);
                return;
            }
            Profile::Geoscan => {
                let mut v = f[..(GEOSCAN_DATA + 4).min(f.len())].to_vec();
                if v.len() == GEOSCAN_DATA + 4 && geoscan_frame(&mut v[4..]) {
                    self.good();
                    let p = v[4..4 + GEOSCAN_DATA - 2].to_vec();
                    self.log(&p, true);
                    let d = Decode::new(
                        self.id,
                        format!("{} frame, {} bytes", self.link.name, p.len()),
                    )
                    .field("satellite", self.link.name)
                    .field("data", hex(&p, 64))
                    .field("text", printable(&p));
                    self.decodes.push(d);
                } else {
                    self.bad += 1;
                }
                return;
            }
            _ => {}
        }
        let mut v = f[..self.link.frame_bytes().min(f.len())].to_vec();
        let r = decode_frame(&self.link, &mut v);
        let ok = r.is_some();
        if let Some(k) = r {
            self.good();
            self.rs_fixed += k as u64;
        } else {
            self.bad += 1;
        }
        let ids = frame_ids(&v);
        if ok && let Some((s, vc)) = ids {
            self.last_ids = Some((s, vc));
            self.vcid[vc as usize & 63] += 1;
        }
        self.log(&v, ok);
        if !ok {
            return;
        }
        let info = info_bytes(&self.link).min(v.len().saturating_sub(4));
        let data = &v[4..4 + info];
        let mut d = Decode::new(
            self.id,
            match ids {
                Some((s, vc)) => format!(
                    "{}: frame SCID {s} VCID {vc}, {} bytes",
                    self.link.name, info
                ),
                None => format!("{}: frame, {} bytes", self.link.name, info),
            },
        )
        .field("link", self.link.name);
        if let Some((s, vc)) = ids {
            d = d.field("scid", s).field("vcid", vc);
            if v.len() >= 9 && v[4] >> 6 == 1 {
                d = d.field(
                    "counter",
                    (v[6] as u32) << 16 | (v[7] as u32) << 8 | v[8] as u32,
                );
            }
        }
        if self.link.rs_i > 0 {
            d = d.field("rs_corrected", r.unwrap_or(0));
        }
        d = d.field("data", hex(data, 64));
        if self.profile.cubesat() {
            d = d.field("text", printable(data));
            self.decodes.push(d);
        } else {
            self.emit(d);
        }
    }

    pub(super) fn gvar_frame(&mut self, fin: &[u8]) {
        if fin.len() < GVAR_BYTES {
            return;
        }
        let mut f = fin[..GVAR_BYTES].to_vec();
        gvar_scramble(&mut f);
        let b = gvar_header(&f);
        if b.id > 11 {
            self.bad += 1;
            return;
        }
        self.good();
        self.log(&f[..64], b.crc_ok);
        let Some(counter) = gvar_counter(&f) else {
            return;
        };
        if b.id == 1 || b.id == 2 {
            let mut ir: [Vec<u16>; 4] = Default::default();
            gvar_ir_pixels(&f, gvar_ir_words(&f), &mut ir);
            let w = self.ir.width;
            let c0 = (b.id as usize - 1) * 2;
            if let Some(l) = self.ir.line_mut(counter) {
                for x in 0..w {
                    l[c0 * w + x] = (ir[0][x * 4] >> 2) as u8;
                    l[(c0 + 1) * w + x] = (ir[2][x * 4] >> 2) as u8;
                }
                self.ir.got += 1;
            }
            self.lines += 1;
        } else if b.id == 3 {
            let mut px = vec![0u16; GVAR_VIS_WIDTH];
            gvar_vis_pixels(&f, &mut px);
            let w = self.vis.width;
            let line: Vec<u8> = (0..w).map(|x| (px[x * 16] >> 2) as u8).collect();
            self.vis.set_line(counter, &line);
            self.lines += 1;
        }
        if b.id == 3 || b.id == 1 {
            let d = Decode::new(self.id, format!("GVAR block {} line {counter}", b.id))
                .field("block", b.id)
                .field("line", counter)
                .field("header_crc", if b.crc_ok { "ok" } else { "voted" });
            self.emit(d);
        }
    }

    pub(super) fn push_def(&mut self, k: usize, bit: u8) {
        if let Some(f) = self.def[k].push(bit) {
            let f = f.to_vec();
            self.on_frame(&f);
        }
    }

    pub(super) fn qpsk_simple(&mut self, i: u8, q: u8) {
        // up to complement the four candidates are (i, q), (!q, i), (q, i), (!i, q)
        let pairs = |k: usize| match k {
            0 => (i, q),
            1 => (q ^ 1, i),
            2 => (q, i),
            _ => (i ^ 1, q),
        };
        match self.def_use {
            None => {
                for k in 0..self.def.len().min(4) {
                    let (a, b) = pairs(k);
                    self.push_def(k, a);
                    self.push_def(k, b);
                }
                // a candidate is chosen once it has seen three sync words a frame apart (one sync word within the tolerance
                // turns up in random bits)
                for k in 0..self.def.len().min(4) {
                    if self.def[k].locked() && self.def[k].hits >= 3 {
                        self.def_use = Some(k);
                        for j in 0..self.def.len() {
                            if j != k {
                                self.def[j].reset();
                            }
                        }
                        break;
                    }
                }
            }
            Some(k) => {
                if !self.def[k].locked() {
                    // lost (a phase slip): search all four again
                    self.def_use = None;
                    for d in &mut self.def {
                        d.reset();
                        d.hits = 0;
                    }
                    return self.qpsk_simple(i, q);
                }
                let (a, b) = pairs(k);
                self.push_def(k, a);
                self.push_def(k, b);
            }
        }
    }

    pub(super) fn vit_pair(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let bits = std::mem::take(self.vit.out());
        for d in bits {
            let mut d = d & 1;
            if self.link.nrzm {
                let nd = d ^ self.nrz_prev;
                self.nrz_prev = d;
                d = nd;
            }
            self.push_def(0, d);
        }
    }

    pub(super) fn conv_sym(&mut self, si: i8, sq: i8) {
        let two = matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk);
        if self.search_lock {
            if two {
                if !self.slip {
                    let (a, b) = xform(self.xt, si as i32, sq as i32);
                    self.vit_pair(a, b);
                } else {
                    // half a pair late: (previous Q, I), then the current Q waits
                    let (a, b) = xform(self.xt, self.slip_carry as i32, si as i32);
                    self.slip_carry = sq;
                    self.vit_pair(a, b);
                }
            } else if !self.conv_half {
                self.conv_half = true;
                self.conv_carry = si;
            } else {
                self.conv_half = false;
                let (a, b) = xform(self.xt, self.conv_carry as i32, si as i32);
                self.vit_pair(a, b);
            }
            return;
        }
        self.soft.push(si);
        if two {
            self.soft.push(sq);
        }
        self.soft_since += if two { 2 } else { 1 };
        let frame_soft = self.link.frame_bits * 2;
        let need = 2 * frame_soft + 128;
        if self.soft.len() > 3 * need {
            let cut = self.soft.len() - 2 * need;
            self.soft.drain(..cut);
        }
        if self.soft_since >= frame_soft / 2 && self.soft.len() >= frame_soft + 128 {
            self.soft_since = 0;
            self.conv_search();
        }
    }

    pub(super) fn conv_search(&mut self) {
        let nsoft = self.soft.len();
        let fb = self.link.frame_bits;
        for s in 0..2usize {
            let np = (nsoft - s) / 2;
            for t in 0..8usize {
                let mut w = 0u64;
                let mut hits: Vec<usize> = Vec::new();
                for i in 0..np {
                    let (a, b) = xform(
                        t,
                        self.soft[2 * i + s] as i32,
                        self.soft[2 * i + s + 1] as i32,
                    );
                    w = w << 2 | ((a > 0) as u64) << 1 | (b > 0) as u64;
                    if i >= 31 && ((w ^ self.coded_pat) & CODED_MASK).count_ones() <= 7 {
                        hits.push(i);
                    }
                }
                let mut at = None;
                'outer: for x in 0..hits.len() {
                    for y in x + 1..hits.len() {
                        if hits[y] - hits[x] == fb {
                            at = Some(hits[y]);
                            break 'outer;
                        }
                        if hits[y] - hits[x] > fb {
                            break;
                        }
                    }
                }
                let Some(at) = at else { continue };
                self.search_lock = true;
                self.xt = t;
                self.slip = s == 1;
                self.vit.reset();
                self.def[0].reset();
                self.conv_half = false;
                self.slip_carry = 0;
                self.nrz_prev = 0;
                let from = at.saturating_sub(31 + fb + 40);
                let soft = std::mem::take(&mut self.soft);
                for i in from..np {
                    let (a, b) = xform(t, soft[2 * i + s] as i32, soft[2 * i + s + 1] as i32);
                    self.vit_pair(a, b);
                }
                // what follows arrives as new symbols: keep the half pair the replay left
                let two = matches!(self.link.md, Mod::Qpsk | Mod::Oqpsk);
                if (nsoft - s) % 2 == 1
                    && let Some(&last) = soft.last()
                {
                    if two {
                        self.slip_carry = last;
                    } else {
                        self.conv_half = true;
                        self.conv_carry = last;
                    }
                }
                return;
            }
        }
    }

    pub(super) fn lost_search(&mut self) {
        self.search_lock = false;
        self.soft.clear();
        self.def[0].reset();
    }
}

pub(super) fn printable(p: &[u8]) -> String {
    p.iter()
        .map(|&b| {
            if (32..127).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}
