// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The receiver of the links (port of core/src/xband/xband_rx.cpp): one receiver, one profile per mode.
// The demodulator, then the phase and pairing ambiguities settled by the sync word (the buffered symbols
// are searched under every hypothesis; a hypothesis is kept only when a frame decodes from it), the K = 7
// Viterbi or none, NRZ-M, the CADU layer and the instrument decoders. DMSP, Oceansat-2 and Kanopus-V have
// their own framing. `push_cadu` takes decoded CADUs (a .cadu file) without the demodulator.

use super::*;

impl XbandRx {
    pub(super) fn accept(&mut self) {
        self.st.blocks_ok += 1;
        self.st.state = 3;
        self.st.frame_lock = true;
        self.last_frame_n = self.n_in;
        if let Some(h) = parse_header(&self.l, &self.tmp) {
            self.st.scid = Some(h.scid);
            self.st.vcid = Some(h.vcid);
            self.st.vcid_frames[(h.vcid & 63) as usize] += 1;
            if self.seen.len() < 256 && self.seen.insert((h.scid, h.vcid)) {
                let sat = self.p.sat_name(h.scid).unwrap_or("");
                let mut d = Decode::new(
                    self.id,
                    format!(
                        "{}{}SCID {} VCID {}",
                        sat,
                        if sat.is_empty() { "" } else { ", " },
                        h.scid,
                        h.vcid
                    ),
                )
                .field("link", self.l.name)
                .field("scid", h.scid)
                .field("vcid", h.vcid);
                if !sat.is_empty() {
                    d = d.field("satellite", sat);
                }
                self.decodes.push(d);
            }
        }
        let f = std::mem::take(&mut self.tmp);
        self.inst.frame(&f);
        self.tmp = f;
    }

    /// A decoded CADU from a file, starting at its sync word (not yet derandomised or corrected).
    pub fn push_cadu(&mut self, f: &[u8], out: &mut RxOutput) {
        if self.l.cadu == 0 || f.len() < self.l.cadu {
            return;
        }
        self.tmp.clear();
        self.tmp.extend_from_slice(&f[..self.l.cadu]);
        self.frame();
        out.decodes.append(&mut self.decodes);
    }

    /// The end of a pass: what is buffered goes to the channels; everything is published.
    pub fn finish(&mut self, out: &mut RxOutput) {
        self.inst.finish();
        self.publish(out, true);
    }

    // ---- links with their own framing ----
    pub(super) fn special(&mut self, i: f32, q: f32) {
        match self.p {
            Profile::Dmsp => {
                if let Some(f) = self.def.push((i > 0.0) as u8) {
                    self.tmp.clear();
                    self.tmp.extend_from_slice(f);
                    self.st.blocks_ok += 1;
                    self.st.asm_hits += 1;
                    self.st.state = 3;
                    self.last_frame_n = self.n_in;
                    let f = std::mem::take(&mut self.tmp);
                    self.inst.raw_frame(&f);
                    self.tmp = f;
                }
                self.st.frame_lock = self.def.locked();
            }
            Profile::Oceansat2 => {
                // DQPSK, one bit a symbol, tried with the two rail orders
                let v = match (i > 0.0, q > 0.0) {
                    (true, true) => 0u8,
                    (true, false) => 3,
                    (false, true) => 1,
                    (false, false) => 2,
                };
                let a = [v, ((v & 1) << 1) | (v >> 1)];
                for k in 0..2 {
                    let d = a[k].wrapping_sub(self.os_prev[k]) & 3;
                    self.os_prev[k] = a[k];
                    if let Some(f) = self.os_def[k].push((d >> 1) & 1) {
                        self.tmp.clear();
                        self.tmp.extend_from_slice(f);
                        self.st.blocks_ok += 1;
                        self.st.asm_hits += 1;
                        self.st.state = 3;
                        self.last_frame_n = self.n_in;
                        let f = std::mem::take(&mut self.tmp);
                        self.inst.oceansat_frame(&f);
                        self.tmp = f;
                    }
                }
                self.st.frame_lock = self.os_def.iter().any(|d| d.locked());
            }
            Profile::Kanopus => {
                let (xi, yi) = ((i >= 0.0) as u8, (q >= 0.0) as u8);
                let Some((px, py)) = self.kan.prev else {
                    self.kan.prev = Some((xi, yi));
                    return;
                };
                let (xo, yo) = if xi ^ yi == 1 {
                    (py ^ yi, px ^ xi)
                } else {
                    (px ^ xi, py ^ yi)
                };
                self.kan.prev = Some((xi, yi));
                self.kan_push(xo);
                self.kan_push(yo ^ 1);
                self.st.frame_lock = self.kan.locked;
            }
            _ => {}
        }
    }

    pub(super) fn kan_push(&mut self, b: u8) {
        let k = &mut self.kan;
        k.bits[k.w] = b;
        k.w = (k.w + 1) % KAN_BITS;
        if k.skip > 0 {
            k.skip -= 1;
            return;
        }
        let (_, sy, _) = kanopus_tables();
        let mut diff = 0;
        for f in 0..2 {
            for (s, &syv) in sy.iter().enumerate() {
                let mut v = 0u8;
                for j in 0..8 {
                    v = v << 1 | k.bit((s * 384 + j) * 8 + f);
                }
                diff += (v ^ syv).count_ones();
            }
        }
        if if !k.locked { diff == 0 } else { diff < 10 } {
            k.locked = true;
            k.bad = 0;
            self.kan_write();
            self.kan.skip = KAN_BITS - 1;
        } else if k.locked {
            k.bad += 1;
            if k.bad > 10 {
                k.locked = false;
            }
        }
    }

    pub(super) fn kan_write(&mut self) {
        let (der, _, order) = kanopus_tables();
        let mut dei = [[0u8; 384]; 8];
        for i in 0..KAN_BITS {
            let v = &mut dei[i % 8][i / 64];
            *v = *v << 1 | self.kan.bit(i);
        }
        for row in dei.iter_mut() {
            for i in 0..8 {
                for k in 0..48 {
                    row[i * 48 + k] ^= der[k];
                }
            }
        }
        let mut fin = Vec::with_capacity(384 * 8 - 16);
        for i in 0..8 {
            for k in 0..48 {
                for &f in order {
                    if f < 2 && k == 0 {
                        continue;
                    }
                    fin.push(dei[f][i * 48 + k]);
                }
            }
        }
        for b in fin {
            self.pmss_byte(b);
        }
    }

    pub(super) fn pmss_byte(&mut self, b: u8) {
        let k = &mut self.kan;
        k.sr.copy_within(1.., 0);
        k.sr[15] = b;
        if k.left > 0 {
            k.frm.push(b);
            k.left -= 1;
            if k.left == 0 {
                self.st.blocks_ok += 1;
                self.st.state = 3;
                self.last_frame_n = self.n_in;
                let f = std::mem::take(&mut self.kan.frm);
                self.inst.kanopus_frame(&f);
                self.kan.frm = f;
            }
            return;
        }
        if k.skip_bytes > 0 {
            k.skip_bytes -= 1;
            return;
        }
        let mut e = 0;
        for (i, &v) in k.sr.iter().enumerate() {
            let sw = if i & 1 == 0 { 0xf5u8 } else { 0x0a };
            e += (v ^ sw).count_ones();
        }
        if if k.sync { e < 8 } else { e == 0 } {
            k.left = PMSS_FRAME - 16;
            k.skip_bytes = 15;
            k.frm.clear();
            k.frm.extend_from_slice(&k.sr);
            if e == 0 {
                k.sync = true;
            }
        } else {
            k.sync = false;
        }
    }

    // ---- output ----
    pub(super) fn summary(&self) -> String {
        let l = &self.l;
        match self.st.state {
            3 => format!(
                "{}, {}{}{} frames, {} lines",
                l.name,
                self.inst.sat,
                if self.inst.sat.is_empty() { "" } else { ", " },
                self.st.blocks_ok,
                self.inst.lines()
            ),
            2 => format!("{}, frame sync, frames failing", l.name),
            1 => format!("{}, symbols, no frame sync", l.name),
            _ => format!("{}, searching", l.name),
        }
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput, images: bool) {
        let s = &self.st;
        let kv = |k: &str, v: String| vec![k.to_owned(), v];
        let mut rows = vec![
            kv("State", self.summary()),
            kv("Satellite", self.inst.sat.clone()),
            kv("SCID", s.scid.map(|v| v.to_string()).unwrap_or_default()),
            kv("Frames good", s.blocks_ok.to_string()),
            kv("Frames failing", s.blocks_bad.to_string()),
            kv("Sync words", s.asm_hits.to_string()),
            kv("Reed-Solomon symbols corrected", s.rs_corrected.to_string()),
            kv("Packets", self.inst.packets().to_string()),
            kv("Packets dropped", self.inst.packets_dropped().to_string()),
            kv("Lines", self.inst.lines().to_string()),
            kv(
                "Carrier offset",
                format!("{:.0} Hz", self.dem.current_cfo()),
            ),
            kv("SNR", format!("{:.1} dB", self.dem.snr_db())),
            kv("Carrier lock", format!("{:.2}", self.dem.carrier_lock)),
            kv("Lock", s.phase.clone()),
            kv(
                "Symbol rate",
                format!(
                    "{:.3} Msym/s at {:.1} Msps",
                    self.l.symbol_rate / 1e6,
                    self.rate / 1e6
                ),
            ),
            kv("Instruments", self.l.instruments.to_owned()),
        ];
        if let Some((k, v)) = self.inst.extra() {
            rows.push(kv(k, v.to_string()));
        }
        out.tables.push(TableOut {
            key: "xb_link".into(),
            title: format!("{} link", self.l.name),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "xb_vcid".into(),
            title: "Virtual channels".into(),
            columns: vec!["VCID".into(), "Frames".into()],
            rows: s
                .vcid_frames
                .iter()
                .enumerate()
                .filter(|(_, n)| **n > 0)
                .map(|(v, n)| vec![v.to_string(), n.to_string()])
                .collect(),
        });
        if !self.inst.apids.is_empty() {
            out.tables.push(TableOut {
                key: "xb_apid".into(),
                title: "Packets per APID".into(),
                columns: vec!["APID".into(), "Packets".into()],
                rows: self
                    .inst
                    .apids
                    .iter()
                    .map(|(a, n)| vec![a.to_string(), n.to_string()])
                    .collect(),
            });
        }
        if images {
            out.images.push(self.constellation());
            out.images.extend(self.inst.store.images(IMAGE_WIDTH, true));
            out.images.extend(make_products(
                &self.inst.store,
                self.p,
                self.inst.avhrr_cal(),
                IMAGE_WIDTH,
            ));
        }
    }

    pub(super) fn constellation(&self) -> ImageOut {
        const N: usize = 128;
        let mut rgba = vec![0u8; N * N * 4];
        for px in rgba.chunks_exact_mut(4) {
            px.copy_from_slice(&[16, 16, 24, 255]);
        }
        for k in 0..N {
            for o in [(N / 2) * N + k, k * N + N / 2] {
                rgba[o * 4..o * 4 + 3].copy_from_slice(&[60, 60, 70]);
            }
        }
        for &(i, q) in &self.dem.cons {
            if !i.is_finite() || !q.is_finite() {
                continue;
            }
            let x = ((i / 2.5 + 0.5) * N as f32) as i64;
            let y = ((0.5 - q / 2.5) * N as f32) as i64;
            if (0..N as i64).contains(&x) && (0..N as i64).contains(&y) {
                let o = (y as usize * N + x as usize) * 4;
                rgba[o..o + 3].copy_from_slice(&[120, 220, 255]);
            }
        }
        ImageOut {
            key: "xb_constellation".into(),
            title: "Constellation".into(),
            width: N as u32,
            height: N as u32,
            rgba,
            partial: true,
        }
    }
}

/// The later of the first two hits exactly `d` apart.
pub(super) fn pair_at(hits: &[usize], d: usize) -> Option<usize> {
    for (x, &a) in hits.iter().enumerate() {
        for &b in &hits[x + 1..] {
            if b - a == d {
                return Some(b);
            }
            if b - a > d {
                break;
            }
        }
    }
    None
}

impl Receiver for XbandRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let st = (iq.len() / 64).max(1);
        let mut e = 0f64;
        let mut n = 0usize;
        for v in iq.iter().step_by(st) {
            let p = v.norm_sqr() as f64;
            if p.is_finite() {
                e += p;
            }
            n += 1;
        }
        self.st.level_db = (10.0 * (e / n.max(1) as f64).max(1e-12).log10()) as f32;
        // the demodulator calls back for each symbol; the symbols are handled after it (two borrows)
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(1 << 16) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                self.symbol(i, q);
            }
            self.n_in += chunk.len() as u64;
        }
        syms.clear();
        self.syms = syms;
        let now = self.n_in as f64 / self.rate;
        let last = self.last_frame_n as f64 / self.rate;
        if self.dem.acquired {
            self.st.state = self
                .st
                .state
                .max(if self.dem.carrier_lock > 0.5 { 1 } else { 0 });
        }
        if self.l.cadu > 0
            && self.locked
            && !self.def.locked()
            && now - last > (0.5 * self.frame_syms as f64 / self.l.symbol_rate * 4.0).max(1.0)
        {
            self.locked = false;
            self.sym_i.clear();
            self.sym_q.clear();
            self.st.state = if self.dem.carrier_lock > 0.5 { 1 } else { 0 };
            self.st.frame_lock = false;
        }
        if self.l.cadu == 0 && self.st.state == 3 && now - last > 1.0 {
            self.st.state = 1;
            self.st.frame_lock = false;
        }
        if now - last > 8.0 && self.st.state < 2 {
            self.dem.reacquire();
            self.last_frame_n = self.n_in;
        }
        out.decodes.append(&mut self.decodes);
        if self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate * 0.25) as u64;
            let img = self.n_in >= self.next_img;
            if img {
                self.next_img = self.n_in + self.rate as u64;
            }
            self.publish(out, img);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.st.state >= 3 && self.st.frame_lock,
            level_db: self.st.level_db,
            snr_db: self.dem.acquired.then(|| self.dem.snr_db()),
            text: self.summary(),
            decodes: self.st.blocks_ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }
}
