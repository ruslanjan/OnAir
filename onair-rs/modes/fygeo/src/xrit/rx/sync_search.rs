// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// BPSK or QPSK demodulator (FFT carrier search on the squared / fourth-power signal, root raised
// cosine 0.5, Gardner, Costas); the frame start is found from the coded sync word in the soft symbols
// over three frames, which also gives the pairing of the code symbols, whether G2 is inverted, whether
// the frame bits are NRZ-M coded and (QPSK: G1 on I, G2 on Q) whether I and Q are swapped by the
// carrier loop's lock point; then Viterbi, sync word, randomiser, Reed-Solomon (dual or conventional
// basis, found out), and the transport layer and the files (proto.rs).

use super::*;

impl XritReceiver {
    /// `rate`: input samples a second; `sym_rate`: symbols a second.
    pub fn new(
        id: ModeId,
        tag: &'static str,
        rate: f64,
        sym_rate: f64,
        qpsk: bool,
        dialect: Dialect,
    ) -> Self {
        let sym_rate = if sym_rate.is_finite() && sym_rate > 100.0 {
            sym_rate
        } else {
            100e3
        };
        let rate = if rate.is_finite() && rate >= 2.0 * sym_rate {
            rate
        } else {
            4.0 * sym_rate
        };
        let mut pat = [[0f32; 64]; 4];
        let (p0, p1) = (ccsds::encoded_asm(), ccsds::encoded_asm_nrzm());
        for j in 0..64 {
            for d in 0..2 {
                let bit = ((if d == 1 { p1 } else { p0 }) >> (63 - j) & 1) as usize;
                pat[d * 2][j] = if bit != 0 { 1.0 } else { -1.0 };
                pat[d * 2 + 1][j] = if bit ^ (j & 1) != 0 { 1.0 } else { -1.0 };
            }
        }
        XritReceiver {
            id,
            tag,
            rate,
            sym_rate,
            qpsk,
            dem: Demod::new(
                rate,
                sym_rate,
                if qpsk { Mod::Qpsk } else { Mod::Bpsk },
                0.5,
            ),
            pat,
            syms: Vec::new(),
            sync_buf: Vec::new(),
            sync_buf2: Vec::new(),
            sync_base: 0,
            sym_idx: 0,
            next_search: (SYNC_FRAMES * FRAME_SYMS + 64) as i64,
            sym_sync: false,
            swap: false,
            g2inv: true,
            nrzm: false,
            nrz_prev: 0,
            align: 0,
            first: 0.0,
            vit: Viterbi::new(),
            fstate: 0,
            reg: 0,
            reg_bits: 0,
            collected: 0,
            misses: 0,
            inv: false,
            frame: vec![0; CODED],
            rs_dual: true,
            asmb: Assembler::new(ZONE_BYTES, dialect),
            frames: 0,
            ok: 0,
            bad: 0,
            corrected: 0,
            n_in: 0,
            next_pub: 0,
            last_good: 0,
            acq_at: 0,
            reported: HashSet::new(),
            jpeg: Vec::new(),
            pending: Vec::new(),
            texts: Vec::new(),
        }
    }

    pub fn sym_rate(&self) -> f64 {
        self.sym_rate
    }

    /// A new receiver for another symbol rate / modulation; the products and keys stay.
    pub fn retuned(&mut self, sym_rate: f64, qpsk: bool) {
        let asmb = std::mem::take(&mut self.asmb);
        let reported = std::mem::take(&mut self.reported);
        let mut n = XritReceiver::new(self.id, self.tag, self.rate, sym_rate, qpsk, Dialect::Goes);
        n.asmb = asmb;
        n.asmb.reset();
        n.reported = reported;
        *self = n;
    }

    pub(super) fn reset_fec(&mut self) {
        self.sym_sync = false;
        self.vit.reset();
        self.vit.out().clear();
        self.fstate = 0;
        self.reg = 0;
        self.reg_bits = 0;
        self.sync_buf.clear();
        self.sync_buf2.clear();
        self.sync_base = self.sym_idx;
        self.next_search = self.sym_idx + (SYNC_FRAMES * FRAME_SYMS + 64) as i64;
    }

    pub(super) fn soft(&self, v: f32) -> i32 {
        (v * 40.0).clamp(-127.0, 127.0) as i32
    }

    /// One soft code symbol; `other` is what the I/Q-swapped stream has at this place (QPSK).
    pub(super) fn code_sym(&mut self, s: f32, other: f32) {
        self.sync_buf.push(s);
        if self.qpsk {
            self.sync_buf2.push(other);
        }
        let k = self.sym_idx;
        self.sym_idx += 1;
        if self.sym_sync {
            let live = if self.swap { other } else { s };
            if (k - self.align) & 1 == 0 {
                self.first = live;
            } else {
                let a = self.soft(self.first);
                let mut b = self.soft(live);
                if self.g2inv {
                    b = -b;
                }
                self.vit_push(a, b);
            }
        }
        if self.sym_idx >= self.next_search {
            self.sync_search();
        }
    }

    pub(super) fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let mut out = std::mem::take(self.vit.out());
        for &bit in &out {
            self.frame_bit(bit);
        }
        out.clear();
        *self.vit.out() = out;
    }

    pub(super) fn sync_search(&mut self) {
        let need = SYNC_FRAMES * FRAME_SYMS + 64;
        if self.sync_buf.len() > need {
            let cut = self.sync_buf.len() - need;
            self.sync_buf.drain(..cut);
            if self.qpsk {
                let cut2 = self.sync_buf2.len().saturating_sub(need);
                self.sync_buf2.drain(..cut2);
            }
            self.sync_base = self.sym_idx - need as i64;
        }
        self.next_search =
            self.sym_idx + (FRAME_SYMS * if self.fstate == 0 { 2 } else { 4 }) as i64;
        if self.fstate != 0 || self.sync_buf.len() < need || !self.dem.acquired {
            return;
        }
        let norm =
            self.sync_buf.iter().map(|v| v.abs() as f64).sum::<f64>() / self.sync_buf.len() as f64;
        let (mut best, mut bo, mut bg, mut bb) = (0f64, 0usize, 0usize, 0usize);
        let nbuf = if self.qpsk { 2 } else { 1 };
        let step = if self.qpsk { 2 } else { 1 };
        for buf in 0..nbuf {
            let sb = if buf == 1 {
                &self.sync_buf2
            } else {
                &self.sync_buf
            };
            if sb.len() < need {
                continue;
            }
            for o in (0..FRAME_SYMS).step_by(step) {
                for g in 0..4 {
                    let p = &self.pat[g];
                    let mut sc = 0f64;
                    for m in 0..SYNC_FRAMES {
                        let sp = &sb[o + m * FRAME_SYMS..o + m * FRAME_SYMS + 64];
                        let c: f32 = (12..64).map(|j| sp[j] * p[j]).sum();
                        sc += c.abs() as f64;
                    }
                    if sc > best {
                        best = sc;
                        bo = o;
                        bg = g;
                        bb = buf;
                    }
                }
            }
        }
        let q = best / (SYNC_FRAMES as f64 * 52.0 * norm.max(1e-9));
        if q.is_nan() || q < 0.45 {
            return;
        }
        let start = self.sync_base + bo as i64;
        self.sym_sync = true;
        self.swap = bb == 1;
        self.g2inv = bg & 1 == 1;
        self.nrzm = bg >= 2;
        self.nrz_prev = 0;
        self.align = start & 1;
        self.vit.reset();
        self.vit.out().clear();
        self.fstate = 0;
        self.reg = 0;
        self.reg_bits = 0;
        // run the Viterbi decoder over what is buffered from a little before the newest sync word on
        let from = self
            .sync_base
            .max(start + ((SYNC_FRAMES - 1) * FRAME_SYMS) as i64 - 256);
        let mut k = from;
        if (k - self.align) & 1 != 0 {
            k += 1;
        }
        let buf = std::mem::take(if self.swap {
            &mut self.sync_buf2
        } else {
            &mut self.sync_buf
        });
        while k + 1 < self.sym_idx {
            let a = self.soft(buf[(k - self.sync_base) as usize]);
            let mut b = self.soft(buf[(k + 1 - self.sync_base) as usize]);
            if self.g2inv {
                b = -b;
            }
            self.vit_push(a, b);
            k += 2;
        }
        if k < self.sym_idx {
            self.first = buf[(k - self.sync_base) as usize];
        }
        if self.swap {
            self.sync_buf2 = buf;
        } else {
            self.sync_buf = buf;
        }
    }

    pub(super) fn frame_bit(&mut self, mut bit: u8) {
        if self.nrzm {
            let d = bit ^ self.nrz_prev;
            self.nrz_prev = bit;
            bit = d;
        }
        let asm = ccsds::ASM;
        match self.fstate {
            0 => {
                self.reg = self.reg << 1 | bit as u32;
                self.reg_bits += 1;
                if self.reg_bits < 32 {
                    return;
                }
                let (e, ei) = (
                    (self.reg ^ asm).count_ones(),
                    (self.reg ^ !asm).count_ones(),
                );
                if e <= 3 || ei <= 3 {
                    self.inv = ei < e;
                    self.fstate = 1;
                    self.collected = 0;
                    self.misses = 0;
                    self.frame.fill(0);
                }
            }
            1 => {
                if bit ^ self.inv as u8 != 0 {
                    self.frame[self.collected >> 3] |= 0x80 >> (self.collected & 7);
                }
                self.collected += 1;
                if self.collected == CODED * 8 {
                    self.do_frame();
                    self.fstate = 2;
                    self.reg = 0;
                    self.reg_bits = 0;
                }
            }
            _ => {
                self.reg = self.reg << 1 | bit as u32;
                self.reg_bits += 1;
                if self.reg_bits < 32 {
                    return;
                }
                let want = if self.inv { !asm } else { asm };
                let (e, ei) = (
                    (self.reg ^ want).count_ones(),
                    (self.reg ^ !want).count_ones(),
                );
                if ei <= 3 {
                    self.inv = !self.inv;
                    self.misses = 0;
                } else if e <= 6 {
                    self.misses = 0;
                } else {
                    self.misses += 1;
                    if self.misses > 3 {
                        self.fstate = 0;
                        self.reg = 0;
                        self.reg_bits = 0;
                        return;
                    }
                }
                self.fstate = 1;
                self.collected = 0;
                self.frame.fill(0);
            }
        }
    }

    pub(super) fn do_frame(&mut self) {
        self.frames += 1;
        let mut v = vec![0u8; 8 + ZONE_BYTES];
        let r = match ccsds::decode_frame(&self.frame, 4, self.rs_dual, &mut v) {
            Some(r) => Some(r),
            None => {
                let r2 = ccsds::decode_frame(&self.frame, 4, !self.rs_dual, &mut v);
                if r2.is_some() {
                    self.rs_dual = !self.rs_dual;
                }
                r2
            }
        };
        let Some(r) = r else {
            self.bad += 1;
            return;
        };
        self.ok += 1;
        self.corrected += r as u64;
        self.last_good = self.n_in;
        self.asmb.push(&v);
        self.collect();
    }

    /// Products finished: one decode each (a picture when its last segment is in), text, JPEG pictures.
    pub fn collect(&mut self) {
        if self.asmb.finished.is_empty() {
            return;
        }
        self.asmb.finished.clear();
        let mut new = Vec::new();
        for p in self.asmb.products() {
            if p.complete && !self.reported.contains(&p.id) {
                new.push(p.id);
            }
        }
        for pid in new {
            self.reported.insert(pid);
            let Some(p) = self.asmb.product(pid) else {
                continue;
            };
            let comp = compression_name(&p.hdr);
            let mut d = Decode::new(self.id, format!("{}: {}", p.kind.name(), p.name))
                .field("kind", p.kind.name())
                .field("name", &p.name)
                .field("vcid", p.vcid)
                .field("apid", p.apid)
                .field("bytes", p.bytes)
                .field("compression", comp)
                .field("errors", p.errors);
            if p.w > 0 {
                d = d
                    .field("size", format!("{} x {}", p.w, p.h))
                    .field("rows", p.rows_done);
            }
            if p.key_no != 0 {
                d = d.field("key", p.key_no);
            }
            if p.segs_locked > 0 || !p.note.is_empty() {
                d = d.field("note", &p.note);
            }
            if !p.inner_name.is_empty() {
                d = d.field("file", &p.inner_name);
            }
            if !p.text.is_empty() {
                let t: String = p.text.chars().take(300).collect();
                d = d.field("text", t.trim());
                self.texts.push(TextOut {
                    channel: self.id.0.into(),
                    text: format!(
                        "--- {} ({})\n{}\n",
                        p.name,
                        p.kind.name(),
                        p.text.trim_end()
                    ),
                });
            }
            if p.w == 0 && comp == "JPEG" && !p.data.is_empty() {
                if let Some(im) = jpeg_image(
                    &p.data,
                    &format!("{}_{pid}", self.id.0),
                    &format!("{} {}: {}", self.tag, p.kind.name(), p.name),
                ) {
                    d = d.field("size", format!("{} x {}", im.width, im.height));
                    self.jpeg.push(im);
                }
            }
            self.pending.push(d);
        }
        let live: HashSet<u64> = self.asmb.products().map(|p| p.id).collect();
        self.reported.retain(|id| live.contains(id));
    }

    pub fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        out.text.append(&mut self.texts);
        out.images.append(&mut self.jpeg);
        let (id, tag) = (self.id, self.tag);
        for p in self.asmb.products_mut() {
            if p.w > 0 && (p.dirty || all) {
                p.dirty = false;
                out.images.push(grey_image(p, id, tag));
            }
        }
    }

    pub(super) fn supervise(&mut self) {
        let sec = |s: f64| (s * self.rate) as u64;
        if !self.dem.acquired {
            self.acq_at = self.n_in;
            return;
        }
        let since = self.n_in - self.last_good.max(self.acq_at);
        if since > sec(4.0).max((40.0 * FRAME_SYMS as f64 / self.sym_rate * self.rate) as u64) {
            self.dem.reacquire();
            self.reset_fec();
            self.asmb.reset();
            self.acq_at = self.n_in;
        }
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.collect();
        self.publish(out, true);
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(8192) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                if self.qpsk {
                    self.code_sym(-i, -q);
                    self.code_sym(-q, -i);
                } else {
                    self.code_sym(-i, 0.0);
                }
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + (PUB_SEC * self.rate) as u64;
                self.supervise();
                self.collect();
                self.publish(out, false);
            }
        }
        self.syms = syms;
    }

    pub fn locked(&self) -> bool {
        self.ok > 0 && self.n_in - self.last_good < (2.0 * self.rate) as u64
    }
}
