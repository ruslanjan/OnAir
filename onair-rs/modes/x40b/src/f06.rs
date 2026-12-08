// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FSK200/1000 (Enigma designations F06 and F06a): 200 Bd two-tone FSK with 1000 Hz shift (port of
//! `core/src/x40/x40_rivet_f06.cpp`). Synchronous 288-bit blocks behind a 32-bit sync word; F06 carries figure groups,
//! F06a files. Ported from Rivet (FSK2001000.java, F06a.java, CRC.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet: the sync word and its inverse, the block layout (11-bit block number, 16 data bytes spread over nibbles of
//! bytes 6 - 23, CRC-16/X-25 over them), the divider block, the header block every 16 blocks, the three kinds of traffic
//! (F06 figure groups, plain ASCII blocks, F06a files) and when to switch between them. New: the tone-pair search, matched
//! tone filters and symbol clock, a sync word with up to three wrong bits accepted when the CRC then holds, the correction
//! of one wrong bit of a block by the CRC, block renumbering from a confirmed reference and repeat suppression.

use crate::common::*;
use crate::rivet::*;
use onair_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("fsk200_1000");

const SHIFT: f64 = 1000.0;
const BAUD: f64 = 200.0;
const BLOCK_BITS: usize = 288;
const SYNC: u32 = 0x7D12_B0E6;

/// CRC-16 as Rivet's CRC(16, 0x1021, 0xffff, 0xffff, true, true).
pub fn crc16x25(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &v in d {
        c ^= v as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c ^ 0xFFFF
}

#[derive(Clone, Copy, Default)]
struct Block {
    index: i32,
    data: [u8; 16],
    crc: u16,
    calc: u16,
    divider: bool,
}

/// f: the 36 bytes of a block, the first bit of the sync = top bit of f[0].
fn unpack(f: &[u8; 36]) -> Block {
    let zeros = f[5..36].iter().filter(|&&v| v == 0).count();
    let mut b = Block {
        divider: zeros >= 30,
        index: ((f[4] as i32) << 3) | ((f[5] as i32 & 224) >> 5),
        ..Default::default()
    };
    let d = &mut b.data;
    d[0] = (f[6] & 0xf0) | ((f[8] >> 4) & 0x0f);
    d[1] = (f[10] & 0xf0) | ((f[12] >> 4) & 0x0f);
    d[2] = (f[14] & 0xf0) | ((f[16] >> 4) & 0x0f);
    d[3] = (f[18] & 0xf0) | ((f[20] >> 4) & 0x0f);
    d[4] = (f[22] & 0xf0) | (f[6] & 0x0f);
    d[5] = ((f[8] << 4) & 0xf0) | (f[10] & 0x0f);
    d[6] = ((f[12] << 4) & 0xf0) | (f[14] & 0x0f);
    d[7] = ((f[16] << 4) & 0xf0) | (f[18] & 0x0f);
    d[8] = ((f[20] << 4) & 0xf0) | (f[22] & 0x0f);
    d[9] = (f[7] & 0xf0) | ((f[9] >> 4) & 0x0f);
    d[10] = (f[11] & 0xf0) | ((f[13] >> 4) & 0x0f);
    d[11] = (f[15] & 0xf0) | ((f[17] >> 4) & 0x0f);
    d[12] = (f[19] & 0xf0) | ((f[21] >> 4) & 0x0f);
    d[13] = (f[23] & 0xf0) | (f[7] & 0x0f);
    d[14] = ((f[9] << 4) & 0xf0) | (f[11] & 0x0f);
    d[15] = ((f[13] << 4) & 0xf0) | (f[15] & 0x0f);
    b.crc = ((f[17] as u16 & 15) << 12)
        | ((f[19] as u16 & 15) << 8)
        | ((f[21] as u16 & 15) << 4)
        | (f[23] as u16 & 15);
    b.calc = crc16x25(&b.data);
    b
}

/// Twelve 10-bit numbers and two 4-bit figures of an F06 block.
fn figures(d: &[u8; 16]) -> [i32; 14] {
    let d: Vec<i32> = d.iter().map(|&v| v as i32).collect();
    [
        (d[0] << 2) | (d[1] >> 6),
        ((d[1] << 4) & 0x3ff) | (d[2] >> 4),
        ((d[2] << 6) & 0x3ff) | (d[3] >> 2),
        ((d[3] << 8) & 0x3ff) | d[4],
        (d[5] << 2) | (d[6] >> 6),
        ((d[6] << 4) & 0x3ff) | (d[7] >> 4),
        ((d[7] << 6) & 0x3ff) | (d[8] >> 2),
        ((d[8] << 8) & 0x3ff) | d[9],
        (d[10] << 2) | (d[11] >> 6),
        ((d[11] << 4) & 0x3ff) | (d[12] >> 4),
        ((d[12] << 6) & 0x3ff) | (d[13] >> 2),
        ((d[13] << 8) & 0x3ff) | d[14],
        d[15] >> 4,
        d[15] & 0x0f,
    ]
}

fn figures_valid(d: &[u8; 16]) -> bool {
    let g = figures(d);
    g[..12].iter().all(|&v| v <= 999) && g[12] <= 9 && g[13] <= 9
}

const TX: [&str; 3] = ["F06 figure groups", "ASCII", "F06a file"];

pub struct F06 {
    bank: ToneBank,
    clk: SymbolClock,
    bits: Vec<u8>,
    soft: Vec<f32>,
    pos: usize,
    hold: usize,
    nbits: i64,
    tx: usize,
    blocks: u32,
    good: u32,
    bad: u32,
    fixed: u32,
    ascii: bool,
    inverted: bool,
    pos8: [i32; 8],
    recent: Vec<i32>,
    last_idx: i32,
    last_bits: i64,
    confirmed: bool,
}

impl F06 {
    fn new() -> Self {
        F06 {
            bank: ToneBank::default(),
            clk: SymbolClock::default(),
            bits: vec![0; BLOCK_BITS],
            soft: vec![0.0; BLOCK_BITS],
            pos: 0,
            hold: 0,
            nbits: 0,
            tx: 0,
            blocks: 0,
            good: 0,
            bad: 0,
            fixed: 0,
            ascii: true,
            inverted: false,
            pos8: [0; 8],
            recent: Vec::new(),
            last_idx: -1,
            last_bits: 0,
            confirmed: false,
        }
    }
    /// Bit i of the 288-bit window (0 = oldest).
    fn bit(&self, i: usize) -> u8 {
        self.bits[(self.pos + i) % BLOCK_BITS]
    }
    fn soft_at(&self, i: usize) -> f32 {
        self.soft[(self.pos + i) % BLOCK_BITS]
    }
    fn is_header(&self, index: i32) -> bool {
        self.pos8.iter().any(|&p| p != 0 && p == index)
    }
    fn block(&mut self, inv: bool, sync_err: u32, c: &Ctx, out: &mut Sink) {
        let mut f = [0u8; 36];
        for i in 0..BLOCK_BITS {
            if self.bit(i) ^ inv as u8 != 0 {
                f[i >> 3] |= 0x80 >> (i & 7);
            }
        }
        let mut b = unpack(&f);
        let mut fixed_one = false;
        if !b.divider && b.crc != b.calc {
            // one wrong bit among the 144 of bytes 6 - 23 (data and CRC): try them, weakest first
            let mut order: Vec<usize> = (48..192).collect();
            order.sort_by(|&a, &z| self.soft_at(a).total_cmp(&self.soft_at(z)));
            for i in order {
                f[i >> 3] ^= 0x80 >> (i & 7);
                let t = unpack(&f);
                if t.crc == t.calc && !t.divider {
                    b = t;
                    fixed_one = true;
                    break;
                }
                f[i >> 3] ^= 0x80 >> (i & 7);
            }
        }
        let ok = b.divider || b.crc == b.calc;
        if !ok && sync_err > 1 {
            // a loose sync match is kept only when the CRC confirms it
            return;
        }
        self.hold = BLOCK_BITS - 40;
        // the 11-bit block number is outside the CRC: a block a whole number of blocks after the last good one takes its
        // number from that one (only from a confirmed reference: two good blocks whose numbers agreed with their distance)
        let mut renumbered = false;
        if ok && !b.divider {
            let dist = self.nbits - self.last_bits;
            let pred_ok = self.last_idx >= 0
                && dist > 0
                && dist % BLOCK_BITS as i64 == 0
                && dist / BLOCK_BITS as i64 <= 64;
            let pred = if pred_ok {
                self.last_idx + (dist / BLOCK_BITS as i64) as i32
            } else {
                -1
            };
            if pred_ok && b.index == pred {
                self.confirmed = true;
            } else if pred_ok && self.confirmed {
                b.index = pred;
                renumbered = true;
            } else {
                self.confirmed = false;
            }
            self.last_idx = b.index;
            self.last_bits = self.nbits;
            // the same block again (a sender repeats blocks): shown once
            if self.recent.contains(&b.index) {
                return;
            }
            self.recent.push(b.index);
            if self.recent.len() > 8 {
                self.recent.remove(0);
            }
        }
        self.inverted = inv;
        let s = c.snr_db();
        if b.divider {
            out.row("Divider", "", "divider block", s);
            return;
        }
        self.blocks += 1;
        if ok {
            self.good += 1;
            if fixed_one {
                self.fixed += 1;
            }
            out.good(s, c.df);
        } else {
            self.bad += 1;
            out.bad();
        }
        let crc_txt = if !ok {
            "CRC error"
        } else if fixed_one {
            "CRC OK (one bit corrected)"
        } else if renumbered {
            "CRC OK (block number from the one before)"
        } else {
            "CRC OK"
        };
        let d = b.data;
        let id = format!("#{}", b.index);
        if b.index % 16 == 0 {
            let frame_count = ((d[0] as i32) << 3) | (d[1] as i32 >> 5);
            let message_count = d[1] as i32 & 0x1f;
            let hv = ok && message_count <= 7; // there cannot be more than 7 messages
            let mut msg = format!(
                "{frame_count} blocks, {message_count} message(s) | {}",
                if hv { crc_txt } else { "CRC error" }
            );
            if hv {
                self.pos8 = [0; 8];
                let mut list = Vec::new();
                for i in 0..7 {
                    self.pos8[i] = ((d[2 + 2 * i] as i32) << 3) | (d[3 + 2 * i] as i32 >> 5);
                    if self.pos8[i] == 0 {
                        break;
                    }
                    list.push(format!("Message {} at block #{}", i + 1, self.pos8[i]));
                }
                if !list.is_empty() {
                    msg += " | ";
                    msg += &list.join(", ");
                }
            }
            out.row("Header", id, msg, s);
            return;
        }
        // which traffic this is (Rivet: block 1 tells; an F06 block with impossible figures means F06a)
        if b.index == 1 && d[0] == 0x34 && d[1] == 0x36 {
            self.tx = 1;
        } else if b.index == 1 && d[0] == 0x1b {
            self.tx = 0;
        } else if self.tx == 0
            && ((b.index == 1 && d[0] == 0 && d[1] == 0)
                || (b.index > 1 && ok && !figures_valid(&d)))
        {
            self.tx = 2;
            self.ascii = true;
        }
        match self.tx {
            0 => {
                let g = figures(&d);
                let mut t: String = g[..12].iter().map(|v| format!("{v:03}")).collect();
                t += &format!("{}{} | {crc_txt}", g[12], g[13]);
                out.row("Block", id, t, s);
            }
            1 => {
                let t: String = d
                    .iter()
                    .map(|&v| {
                        if (32..127).contains(&v) {
                            v as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                out.row("Block", id, format!("{t} | {crc_txt}"), s);
            }
            _ => {
                if self.is_header(b.index) {
                    let mut name = String::new();
                    for &v in &d[4..16] {
                        if v == 0 {
                            continue;
                        }
                        if !(32..127).contains(&v) {
                            name += &format!("[0x{v:02x}]");
                        } else {
                            name.push(v as char);
                        }
                    }
                    let size = u32::from_be_bytes([d[0], d[1], d[2], d[3]]);
                    out.row(
                        "File",
                        id,
                        format!("file named {name}, size {size} bytes | {crc_txt}"),
                        s,
                    );
                    return;
                }
                let mut from = 0;
                if self.is_header(b.index - 1) {
                    out.row(
                        "File",
                        id.clone(),
                        format!(
                            "CRC of the file contents 0x{:02x}{:02x}{:02x}{:02x} | {crc_txt}",
                            d[0], d[1], d[2], d[3]
                        ),
                        s,
                    );
                    from = 4;
                }
                let mut t = String::new();
                let mut non_print = 0;
                for &v in &d[from..] {
                    if !self.ascii {
                        t += &format!("{v:02x}");
                        continue;
                    }
                    if v == 0 && ok {
                        t += "<EOF>";
                        break;
                    }
                    if v == 13 && ok {
                        t += "<CR>";
                    } else if v == 10 && ok {
                        t += "<LF>";
                    } else if !(32..127).contains(&v) {
                        t += &format!("[0x{v:02x}]");
                        non_print += 1;
                    } else {
                        t.push(v as char);
                    }
                }
                if self.ascii && non_print > 10 && ok {
                    // Rivet: not an ASCII file, show the rest as hex
                    self.ascii = false;
                }
                out.row("Block", id, format!("{t} | {crc_txt}"), s);
            }
        }
    }
}

impl ContMode for F06 {
    fn search(&self) -> Search {
        Search {
            tones: vec![-SHIFT / 2.0, SHIFT / 2.0],
            min_ratio: 1.25,
            half_w: (0.35 * SHIFT).min(BAUD),
            guard_step: SHIFT,
            guards: 0,
            min_z: 9.0,
            lo: -3000.0,
            hi: 3000.0,
            track: 20.0,
            periodic: false,
            spacing: 0.0,
            replay_sec: 16.0,
        }
    }
    fn setup(&mut self, rate: f64) {
        let t = rate / BAUD;
        self.bank
            .configure(rate, &[-SHIFT / 2.0, SHIFT / 2.0], t.round() as usize);
        self.clk.configure(t, 32, 16.0);
    }
    fn restart(&mut self) {
        self.recent.clear();
        self.last_idx = -1;
        self.confirmed = false;
        self.bank.reset();
        self.clk.reset();
        self.bits = vec![0; BLOCK_BITS];
        self.soft = vec![0.0; BLOCK_BITS];
        self.pos = 0;
        self.nbits = 0;
        self.hold = 0;
    }
    fn lost(&mut self, _c: &Ctx, _out: &mut Sink) {}
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink) {
        self.bank.push(y);
        if !self.clk.push(self.bank.max_e() as f64) {
            return;
        }
        let (lo, hi) = (self.bank.e(0), self.bank.e(1));
        self.bits[self.pos] = (hi > lo) as u8; // the low tone is 0 (Rivet, not inverted)
        self.soft[self.pos] = (hi - lo).abs() / (hi + lo + 1e-30);
        self.pos = (self.pos + 1) % BLOCK_BITS;
        self.nbits += 1;
        if self.hold > 0 {
            self.hold -= 1;
            return;
        }
        if self.nbits < BLOCK_BITS as i64 {
            return;
        }
        let mut w = 0u32;
        for i in 0..32 {
            w = (w << 1) | self.bit(i) as u32;
        }
        let (dn, di) = ((w ^ SYNC).count_ones(), (w ^ !SYNC).count_ones());
        if dn <= 3 {
            self.block(false, dn, c, out);
        } else if di <= 3 {
            self.block(true, di, c, out);
        }
    }
    fn fill(&self, c: &Ctx, t: &mut Tel) {
        if !c.locked {
            t.headline = if self.good > 0 {
                format!("FSK200/1000: {} blocks so far, searching", self.good)
            } else {
                "searching for FSK200/1000 tones".into()
            };
            return;
        }
        t.headline = if self.blocks > 0 {
            format!(
                "FSK200/1000 {}: {} blocks, {} with a CRC error",
                TX[self.tx], self.good, self.bad
            )
        } else {
            format!(
                "FSK200/1000 tones found (offset {:+.0} Hz), waiting for a block",
                c.df
            )
        };
        t.fact("traffic", TX[self.tx]);
        t.fact(
            "tones",
            format!(
                "{:.0} / {:.0} Hz from the dial{}",
                c.df - SHIFT / 2.0,
                c.df + SHIFT / 2.0,
                if self.inverted { " (reversed)" } else { "" }
            ),
        );
        t.fact("signal to noise (3 kHz)", format!("{:.1} dB", c.snr_db()));
        t.fact(
            "blocks",
            format!(
                "{} good ({} corrected), {} CRC errors",
                self.good, self.fixed, self.bad
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(Continuous::new(F06::new())),
    ))
}

/// The 288 bits of a block: the 16 data bytes and the CRC spread over the nibbles of bytes 6 - 23 as Rivet unpacks them.
pub fn f06_block(index: i32, d: &[u8; 16], seed: u64) -> Vec<u8> {
    let mut f = [0u8; 36];
    f[..4].copy_from_slice(&SYNC.to_be_bytes());
    f[4] = (index >> 3) as u8;
    f[5] = ((index & 7) << 5) as u8;
    let crc = crc16x25(d);
    let hi = |f: &mut [u8; 36], b: usize, v: u32| f[b] = (f[b] & 0x0f) | (((v & 15) as u8) << 4);
    let lo = |f: &mut [u8; 36], b: usize, v: u32| f[b] = (f[b] & 0xf0) | (v & 15) as u8;
    let d: Vec<u32> = d.iter().map(|&v| v as u32).collect();
    let c = crc as u32;
    for (b, v) in [
        (6, d[0] >> 4),
        (8, d[0]),
        (10, d[1] >> 4),
        (12, d[1]),
        (14, d[2] >> 4),
        (16, d[2]),
        (18, d[3] >> 4),
        (20, d[3]),
        (22, d[4] >> 4),
    ] {
        hi(&mut f, b, v);
    }
    for (b, v) in [
        (6, d[4]),
        (8, d[5] >> 4),
        (10, d[5]),
        (12, d[6] >> 4),
        (14, d[6]),
        (16, d[7] >> 4),
        (18, d[7]),
        (20, d[8] >> 4),
        (22, d[8]),
    ] {
        lo(&mut f, b, v);
    }
    for (b, v) in [
        (7, d[9] >> 4),
        (9, d[9]),
        (11, d[10] >> 4),
        (13, d[10]),
        (15, d[11] >> 4),
        (17, d[11]),
        (19, d[12] >> 4),
        (21, d[12]),
        (23, d[13] >> 4),
    ] {
        hi(&mut f, b, v);
    }
    for (b, v) in [
        (7, d[13]),
        (9, d[14] >> 4),
        (11, d[14]),
        (13, d[15] >> 4),
        (15, d[15]),
        (17, c >> 12),
        (19, c >> 8),
        (21, c >> 4),
        (23, c),
    ] {
        lo(&mut f, b, v);
    }
    let mut r = Rng::new(seed);
    for v in f[24..].iter_mut() {
        *v = r.next_u64() as u8; // not used by Rivet: random here
    }
    (0..BLOCK_BITS)
        .map(|i| (f[i >> 3] >> (7 - (i & 7))) & 1)
        .collect()
}

/// Twelve 3-figure numbers and two figures, packed as Rivet unpacks them (10 bits each, then 4 + 4).
pub fn f06_digits(g: &[i32; 14]) -> [u8; 16] {
    let mut b = Vec::with_capacity(128);
    let mut put = |v: i32, w: i32| {
        for i in (0..w).rev() {
            b.push(((v >> i) & 1) as u8);
        }
    };
    for &v in &g[..12] {
        put(v, 10);
    }
    put(g[12], 4);
    put(g[13], 4);
    let mut d = [0u8; 16];
    for (i, v) in d.iter_mut().enumerate() {
        *v = b[i * 8..i * 8 + 8].iter().fold(0, |a, &x| (a << 1) | x);
    }
    d
}

pub fn f06_signal(blocks: &[Vec<u8>], centre: f64, fs: f64, p: &Path, reversed: bool) -> Vec<C32> {
    let one = centre + if reversed { -500.0 } else { 500.0 };
    let zero = centre + if reversed { 500.0 } else { -500.0 };
    let t = 1.0 / BAUD;
    let mut seg: Vec<(f64, f64)> = (0..200)
        .map(|i| (if i % 2 == 1 { one } else { zero }, t))
        .collect();
    for blk in blocks {
        seg.extend(blk.iter().map(|&b| (if b != 0 { one } else { zero }, t)));
    }
    seg.extend((0..20).map(|i| (if i % 2 == 1 { one } else { zero }, t)));
    tone_seq(&seg, fs, p)
}

/// An F06 message: header block 0, block 1 (0x1b: figure traffic), then n figure blocks (a header block every 16); the
/// figure text of each block.
pub fn f06_message(seed: u64, n: usize) -> (Vec<Vec<u8>>, Vec<String>) {
    let mut r = Rng::new(seed);
    let (mut blocks, mut text) = (Vec::new(), Vec::new());
    let count = n as i32 + 3;
    let mut h = [0u8; 16];
    h[0] = (count >> 3) as u8;
    h[1] = (((count & 7) << 5) | 1) as u8;
    h[3] = 2 << 5; // one message, at block #2
    blocks.push(f06_block(0, &h, seed));
    text.push(String::new());
    let mut b1 = [0u8; 16];
    b1[0] = 0x1b;
    blocks.push(f06_block(1, &b1, seed + 1));
    text.push(String::new());
    let mut i = 0;
    let mut left = n;
    while left > 0 {
        let idx = 2 + i;
        if idx % 16 == 0 {
            blocks.push(f06_block(idx, &h, seed + 99));
            text.push(String::new());
        } else {
            let mut g = [0i32; 14];
            for v in g[..12].iter_mut() {
                *v = (r.next_u64() % 1000) as i32;
            }
            g[12] = (r.next_u64() % 10) as i32;
            g[13] = (r.next_u64() % 10) as i32;
            let t = g[..12]
                .iter()
                .map(|v| format!("{v:03}"))
                .collect::<String>()
                + &format!("{}{}", g[12], g[13]);
            blocks.push(f06_block(idx, &f06_digits(&g), seed + 10 + i as u64));
            text.push(t);
            left -= 1;
        }
        i += 1;
    }
    (blocks, text)
}

pub fn generator() -> Box<dyn Generator> {
    let (b, _) = f06_message(1, 20);
    let x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
    Box::new(LoopGen::new(ID, x, sigma_3k(15.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;
    use onair_core::RxOutput;

    fn rows(o: &RxOutput) -> Vec<(String, String, String)> {
        o.decodes
            .iter()
            .map(|d| {
                let f = |k: &str| {
                    d.fields
                        .iter()
                        .find(|x| x.0 == k)
                        .map(|x| x.1.clone())
                        .unwrap_or_default()
                };
                (f("kind"), f("id"), f("text"))
            })
            .collect()
    }
    fn kind_text(o: &RxOutput, k: &str) -> String {
        rows(o)
            .into_iter()
            .filter(|r| r.0 == k)
            .map(|r| r.2 + "\n")
            .collect()
    }
    /// Blocks decoded right, and blocks shown with CRC OK whose figures are wrong.
    fn blocks_right(text: &[String], o: &RxOutput) -> (usize, usize) {
        let (mut ok, mut wrong) = (0, 0);
        for (k, id, t) in rows(o) {
            if k != "Block" || id.len() < 2 {
                continue;
            }
            let idx: usize = id[1..].parse().unwrap_or(0);
            if idx < 2 || idx >= text.len() {
                continue;
            }
            let crc = t.contains("CRC OK");
            let same = t.starts_with(&text[idx]);
            if crc && same {
                ok += 1;
            } else if crc && !text.iter().any(|x| !x.is_empty() && t.starts_with(x)) {
                wrong += 1;
            }
        }
        (ok, wrong)
    }

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16x25(b"123456789"), 0x906E);
    }

    #[test]
    fn reads_blocks_all_cases() {
        let (b, text) = f06_message(5, 20);
        for (centre, p, rev) in [
            (1500.0, Path::at(0.0), false),
            (1500.0, Path::at(-44.0), false),
            (1100.0, Path::at(0.0), false),
            (2700.0, Path::at(0.0), false),
            (
                1500.0,
                Path {
                    offset: 10.0,
                    drift: -0.5,
                    ppm: 500.0,
                    ..Default::default()
                },
                false,
            ),
            (1500.0, Path::at(0.0), true),
            (
                -1500.0,
                Path {
                    lower: true,
                    offset: 5.0,
                    ..Default::default()
                },
                false,
            ),
        ] {
            let mut x = f06_signal(&b, centre, RATE, &p, rev);
            add_noise(&mut x, sigma_3k(15.0, RATE), 3);
            let o = run(receiver().as_mut(), &x, 4096);
            let (ok, _) = blocks_right(&text, &o);
            assert!(ok >= 19, "{centre} {} {rev}: {ok}", p.offset);
            assert_eq!(rows(&o).iter().filter(|r| r.0 == "Header").count(), 2);
        }
        let o = run(
            receiver().as_mut(),
            &f06_signal(&b, 1500.0, RATE, &Path::default(), false),
            4096,
        );
        let h = kind_text(&o, "Header");
        assert!(
            h.contains("23 blocks, 1 message(s)") && h.contains("Message 1 at block #2"),
            "{h}"
        );
    }

    #[test]
    fn one_bit_corrected() {
        let (mut b, text) = f06_message(5, 20);
        for k in [3usize, 8, 15] {
            b[k][60 + 7 * k] ^= 1;
        }
        let mut x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
        add_noise(&mut x, sigma_3k(25.0, RATE), 4);
        let o = run(receiver().as_mut(), &x, 4096);
        let fixed = rows(&o)
            .iter()
            .filter(|r| r.2.contains("one bit corrected"))
            .count();
        assert_eq!(blocks_right(&text, &o).0, 20);
        assert_eq!(fixed, 3);
    }

    #[test]
    fn f06a_file_and_ascii() {
        let mut h = [0u8; 16];
        h[1] = (5 << 5) | 1;
        h[3] = 2 << 5;
        let fh = [
            0, 0, 0, 40, b'N', b'O', b'T', b'E', b'.', b'T', b'X', b'T', 0, 0, 0, 0,
        ];
        let c1 = [
            0xde, 0xad, 0xbe, 0xef, b'H', b'E', b'L', b'L', b'O', b' ', b'R', b'I', b'V', b'E',
            b'T', b'!',
        ];
        let c2 = [
            b'L', b'I', b'N', b'E', b' ', b'T', b'W', b'O', 13, 10, b'E', b'N', b'D', 0, 0, 0,
        ];
        let b = vec![
            f06_block(0, &h, 1),
            f06_block(1, &[0; 16], 2),
            f06_block(2, &fh, 3),
            f06_block(3, &c1, 4),
            f06_block(4, &c2, 5),
        ];
        let mut x = f06_signal(&b, 1500.0, RATE, &Path::at(9.0), false);
        add_noise(&mut x, sigma_3k(15.0, RATE), 6);
        let o = run(receiver().as_mut(), &x, 4096);
        let files = kind_text(&o, "File");
        let blocks = kind_text(&o, "Block");
        assert!(
            files.contains("file named NOTE.TXT, size 40 bytes | CRC OK"),
            "{files}"
        );
        assert!(files.contains("0xdeadbeef"), "{files}");
        assert!(
            blocks.contains("HELLO RIVET!") && blocks.contains("LINE TWO<CR><LF>END<EOF>"),
            "{blocks}"
        );
        assert!(
            status_text(&o).contains("F06a")
                || last_table(&o, "-facts")
                    .is_some_and(|t| t.rows.iter().any(|r| r[1] == "F06a file"))
        );

        let mut h = [0u8; 16];
        h[1] = 1;
        let a1 = [
            0x34, 0x36, b'A', b'B', b'C', b' ', b'1', b'2', b'3', b' ', b'X', b'Y', b'Z', b'.',
            b'.', b'.',
        ];
        let b = vec![
            f06_block(0, &h, 1),
            f06_block(1, &a1, 2),
            f06_block(2, b"PLAIN TEXT BLOCK", 3),
        ];
        let mut x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
        add_noise(&mut x, sigma_3k(15.0, RATE), 7);
        let s = kind_text(&run(receiver().as_mut(), &x, 4096), "Block");
        assert!(s.contains("PLAIN TEXT BLOCK | CRC OK"), "{s}");
    }

    #[test]
    fn weak_signal() {
        // 90 % of the blocks at 8 dB in 3 kHz (dial +17 Hz, clock +200 ppm), no wrong block with CRC OK
        let (mut ok, mut wrong) = (0, 0);
        for seed in [1u64, 2] {
            let (b, text) = f06_message(500 + seed, 20);
            let mut x = f06_signal(
                &b,
                1500.0,
                RATE,
                &Path {
                    offset: 17.0,
                    ppm: 200.0,
                    ..Default::default()
                },
                false,
            );
            add_noise(&mut x, sigma_3k(8.0, RATE), 90 + seed);
            let (k, w) = blocks_right(&text, &run(receiver().as_mut(), &x, 4096));
            ok += k;
            wrong += w;
        }
        assert!(ok >= 36, "{ok} / 40");
        assert_eq!(wrong, 0);
    }

    #[test]
    fn no_false_rows_and_blocks() {
        for seed in [7u64, 8] {
            let mut z = vec![C32::default(); (RATE * 60.0) as usize];
            add_noise(&mut z, 1.0, seed);
            assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        }
        let mut x = tone_seq(&[(1000.0, 30.0)], RATE, &Path::default());
        add_noise(&mut x, sigma_3k(0.0, RATE), 9);
        assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
        let mut x = crate::f01::f01_signal(
            &random_groups(3, 60, false),
            1500.0,
            RATE,
            &Path::default(),
            false,
        );
        add_noise(&mut x, sigma_3k(15.0, RATE), 10);
        assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());

        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 12.0) as usize);
        let s = |o: &RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.decodes.is_empty());
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
    }
}
