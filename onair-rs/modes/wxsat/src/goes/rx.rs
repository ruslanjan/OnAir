// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES-R HRIT receiver (port of core/src/goes/goes_rx.cpp; GOES-16 / 18 / 19 on 1694.1 MHz, BPSK
//! 927 ksym/s). BPSK demodulator (FFT carrier search on the squared signal, root raised cosine 0.5,
//! Gardner, Costas); the frame start is found from the coded sync word in the soft symbols over three
//! frames, which also gives the pairing of the code symbols, whether G2 is inverted and whether the
//! frame bits are NRZ-M coded (GOES-19); then Viterbi, sync word, randomiser, Reed-Solomon (dual or
//! conventional basis, found out), and the transport layer and the files (proto.rs).

use super::proto::{Assembler, Product};
use crate::apt::parse_bool;
use crate::ccsds::{self, Viterbi};
use crate::demod::{Demod, Mod};
use onair_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TextOut,
};
use std::collections::HashSet;

pub const ID: ModeId = ModeId("goes_hrit");
pub const RATE: f64 = 2_400_000.0;
pub const SYM_RATE: f64 = 927_000.0;
const CODED: usize = 1020;
const FRAME_SYMS: usize = 2 * 8 * (CODED + 4);
const SYNC_FRAMES: usize = 3;
const PUB_SEC: f64 = 0.5;
/// Published pictures are scaled down to at most this many pixels on a side.
const MAX_SIDE: usize = 2048;

pub struct GoesReceiver {
    rate: f64,
    dem: Demod,
    pat: [[f32; 64]; 4],
    syms: Vec<(f32, f32)>,
    sync_buf: Vec<f32>,
    sync_base: i64,
    sym_idx: i64,
    next_search: i64,
    sym_sync: bool,
    g2inv: bool,
    nrzm: bool,
    nrz_prev: u8,
    align: i64,
    first: f32,
    vit: Viterbi,
    fstate: u8,
    reg: u32,
    reg_bits: u32,
    collected: usize,
    misses: u32,
    inv: bool,
    frame: Vec<u8>,
    rs_dual: bool,
    asmb: Assembler,
    pub frames: u64,
    pub ok: u64,
    pub bad: u64,
    corrected: u64,
    n_in: u64,
    next_pub: u64,
    last_good: u64,
    acq_at: u64,
    reported: HashSet<u64>,
    jpeg: Vec<(u64, ImageOut)>,
    pending: Vec<Decode>,
    texts: Vec<TextOut>,
}

impl GoesReceiver {
    pub fn new(rate: f64) -> Self {
        let rate = if rate.is_finite() && rate >= 2.0 * SYM_RATE {
            rate
        } else {
            RATE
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
        GoesReceiver {
            rate,
            dem: Demod::new(rate, SYM_RATE, Mod::Bpsk, 0.5),
            pat,
            syms: Vec::new(),
            sync_buf: Vec::new(),
            sync_base: 0,
            sym_idx: 0,
            next_search: (SYNC_FRAMES * FRAME_SYMS + 64) as i64,
            sym_sync: false,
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
            asmb: Assembler::new(),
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

    pub fn assembler(&self) -> &Assembler {
        &self.asmb
    }

    fn reset_fec(&mut self) {
        self.sym_sync = false;
        self.vit.reset();
        self.vit.out().clear();
        self.fstate = 0;
        self.reg = 0;
        self.reg_bits = 0;
        self.sync_buf.clear();
        self.sync_base = self.sym_idx;
        self.next_search = self.sym_idx + (SYNC_FRAMES * FRAME_SYMS + 64) as i64;
    }

    fn code_sym(&mut self, s: f32) {
        self.sync_buf.push(s);
        let k = self.sym_idx;
        self.sym_idx += 1;
        if self.sym_sync {
            if (k - self.align) & 1 == 0 {
                self.first = s;
            } else {
                let a = (self.first * 40.0).clamp(-127.0, 127.0) as i32;
                let mut b = (s * 40.0).clamp(-127.0, 127.0) as i32;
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

    fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let mut out = std::mem::take(self.vit.out());
        for &bit in &out {
            self.frame_bit(bit);
        }
        out.clear();
        *self.vit.out() = out;
    }

    fn sync_search(&mut self) {
        let need = SYNC_FRAMES * FRAME_SYMS + 64;
        if self.sync_buf.len() > need {
            let cut = self.sync_buf.len() - need;
            self.sync_buf.drain(..cut);
            self.sync_base = self.sym_idx - need as i64;
        }
        self.next_search =
            self.sym_idx + (FRAME_SYMS * if self.fstate == 0 { 2 } else { 4 }) as i64;
        if self.fstate != 0 || self.sync_buf.len() < need || !self.dem.acquired {
            return;
        }
        let sb = &self.sync_buf;
        let norm = sb.iter().map(|v| v.abs() as f64).sum::<f64>() / sb.len() as f64;
        let (mut best, mut bo, mut bg) = (0f64, 0usize, 0usize);
        for o in 0..FRAME_SYMS {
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
                }
            }
        }
        let q = best / (SYNC_FRAMES as f64 * 52.0 * norm.max(1e-9));
        if q.is_nan() || q < 0.45 {
            return;
        }
        let start = self.sync_base + bo as i64;
        self.sym_sync = true;
        self.g2inv = bg & 1 == 1;
        self.nrzm = bg >= 2;
        self.nrz_prev = 0;
        self.align = start & 1;
        self.vit.reset();
        self.vit.out().clear();
        self.fstate = 0;
        self.reg = 0;
        self.reg_bits = 0;
        let from = self
            .sync_base
            .max(start + ((SYNC_FRAMES - 1) * FRAME_SYMS) as i64 - 256);
        let mut k = from;
        if (k - self.align) & 1 != 0 {
            k += 1;
        }
        let buf = std::mem::take(&mut self.sync_buf);
        while k + 1 < self.sym_idx {
            let a = (buf[(k - self.sync_base) as usize] * 40.0).clamp(-127.0, 127.0) as i32;
            let mut b = (buf[(k + 1 - self.sync_base) as usize] * 40.0).clamp(-127.0, 127.0) as i32;
            if self.g2inv {
                b = -b;
            }
            self.vit_push(a, b);
            k += 2;
        }
        if k < self.sym_idx {
            self.first = buf[(k - self.sync_base) as usize];
        }
        self.sync_buf = buf;
    }

    fn frame_bit(&mut self, mut bit: u8) {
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

    fn do_frame(&mut self) {
        self.frames += 1;
        let mut v = vec![0u8; 892];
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
    fn collect(&mut self) {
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
        for id in new {
            self.reported.insert(id);
            let Some(p) = self.asmb.product(id) else {
                continue;
            };
            let comp = super::proto::compression_name(&p.hdr);
            let mut d = Decode::new(ID, format!("{}: {}", p.kind.name(), p.name))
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
            if !p.inner_name.is_empty() {
                d = d.field("file", &p.inner_name);
            }
            if !p.text.is_empty() {
                let t: String = p.text.chars().take(300).collect();
                d = d.field("text", t.trim());
                self.texts.push(TextOut {
                    channel: "goes".into(),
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
                    &format!("goes_{id}"),
                    &format!("{}: {}", p.kind.name(), p.name),
                ) {
                    d = d.field("size", format!("{} x {}", im.width, im.height));
                    self.jpeg.push((id, im));
                }
            }
            self.pending.push(d);
        }
        let live: HashSet<u64> = self.asmb.products().map(|p| p.id).collect();
        self.reported.retain(|id| live.contains(id));
    }

    fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        out.text.append(&mut self.texts);
        for (_, im) in self.jpeg.drain(..) {
            out.images.push(im);
        }
        for p in self.asmb.products_mut() {
            if p.w > 0 && (p.dirty || all) {
                p.dirty = false;
                out.images.push(grey_image(p));
            }
        }
    }

    fn supervise(&mut self) {
        let sec = |s: f64| (s * self.rate) as u64;
        if !self.dem.acquired {
            self.acq_at = self.n_in;
            return;
        }
        let since = self.n_in - self.last_good.max(self.acq_at);
        if since > sec(4.0) {
            self.dem.reacquire();
            self.reset_fec();
            self.asmb.reset();
            self.acq_at = self.n_in;
        }
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out, true);
    }
}

fn grey_image(p: &Product) -> ImageOut {
    let step = p.w.max(p.h).div_ceil(MAX_SIDE).max(1);
    let (w, h) = (p.w.div_ceil(step), p.h.div_ceil(step));
    let mut rgba = Vec::with_capacity(w * h * 4);
    for y in 0..h {
        for x in 0..w {
            let v = p.pix[(y * step) * p.w + x * step];
            rgba.extend_from_slice(&[v, v, v, 255]);
        }
    }
    let scale = if step > 1 {
        format!(" (1:{step})")
    } else {
        String::new()
    };
    ImageOut {
        key: format!("goes_{}", p.id),
        title: format!("{}: {}{scale}", p.kind.name(), p.name),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: !p.complete,
    }
}

/// A relayed JPEG picture as an image; None when it does not decode.
fn jpeg_image(data: &[u8], key: &str, title: &str) -> Option<ImageOut> {
    let r = std::panic::catch_unwind(|| {
        let mut d = jpeg_decoder::Decoder::new(data);
        d.set_max_decoding_buffer_size(64 << 20);
        let px = d.decode().ok()?;
        let info = d.info()?;
        Some((px, info))
    });
    let (px, info) = r.ok()??;
    let (w, h) = (info.width as usize, info.height as usize);
    if w == 0 || h == 0 || w * h > 4096 * 4096 {
        return None;
    }
    let mut rgba = Vec::with_capacity(w * h * 4);
    for i in 0..w * h {
        let p = match info.pixel_format {
            jpeg_decoder::PixelFormat::L8 => [px.get(i).copied()?; 3],
            jpeg_decoder::PixelFormat::L16 => [px.get(2 * i).copied()?; 3],
            jpeg_decoder::PixelFormat::RGB24 => [
                px.get(3 * i).copied()?,
                px.get(3 * i + 1).copied()?,
                px.get(3 * i + 2).copied()?,
            ],
            jpeg_decoder::PixelFormat::CMYK32 => {
                let c = px.get(4 * i..4 * i + 4)?;
                let k = 255 - c[3] as u32;
                [
                    ((255 - c[0] as u32) * k / 255) as u8,
                    ((255 - c[1] as u32) * k / 255) as u8,
                    ((255 - c[2] as u32) * k / 255) as u8,
                ]
            }
        };
        rgba.extend_from_slice(&[p[0], p[1], p[2], 255]);
    }
    Some(ImageOut {
        key: key.into(),
        title: title.into(),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: false,
    })
}

impl Receiver for GoesReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(8192) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, _) in &syms {
                self.code_sym(-i);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + (PUB_SEC * self.rate) as u64;
                self.supervise();
                self.publish(out, false);
            }
        }
        self.syms = syms;
    }
    fn status(&self) -> RxStatus {
        let locked = self.ok > 0 && self.n_in - self.last_good < (2.0 * self.rate) as u64;
        let state = if locked {
            "decoding"
        } else if self.fstate != 0 {
            "frame sync"
        } else if self.dem.acquired {
            "carrier, searching for frames"
        } else {
            "searching"
        };
        let mut text = format!(
            "{state}: {} frames ({} bad), RS corrected {}, {} files ({} with errors), {} packets ({} CRC errors), carrier {:+.0} Hz",
            self.ok,
            self.bad,
            self.corrected,
            self.asmb.files_done,
            self.asmb.file_errors,
            self.asmb.packets,
            self.asmb.crc_errors,
            self.dem.current_cfo()
        );
        if self.sym_sync {
            text.push_str(&format!(
                "; G2 {}, {}, RS {} basis",
                if self.g2inv { "inverted" } else { "plain" },
                if self.nrzm { "NRZ-M" } else { "NRZ-L" },
                if self.rs_dual { "dual" } else { "conventional" }
            ));
        }
        if let Some(s) = self.asmb.scid {
            text.push_str(&format!(", spacecraft {s:#x}"));
        }
        let products = self.asmb.products().count();
        text.push_str(&format!(", {products} products"));
        RxStatus {
            locked,
            level_db: 10.0
                * self
                    .dem
                    .agc
                    .max(1e-10)
                    .recip()
                    .powi(2)
                    .log10()
                    .clamp(-200.0, 100.0),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        // the products stay through a reset (as in the C++): only "clear" empties them
        let asmb = std::mem::take(&mut self.asmb);
        let reported = std::mem::take(&mut self.reported);
        *self = GoesReceiver::new(self.rate);
        self.asmb = asmb;
        self.asmb.reset();
        self.reported = reported;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear products", false)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => {
                if parse_bool(value)? {
                    self.asmb.clear();
                    self.reported.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
