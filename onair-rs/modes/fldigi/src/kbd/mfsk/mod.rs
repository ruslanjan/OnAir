// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MFSK (fldigi's src/mfsk/mfsk.cxx), after core/src/hfdig/hfdig_kbd_mfsk.cpp.
//!   tones     numtones tones fs / symlen apart (fs 8000, MFSK11 and MFSK22 11025 Hz), centred on the audio frequency
//!   symbols   symbits bits Gray coded; K = 7 convolutional code (0x6d, 0x4f), diagonal interleaver, IZ8BLY varicode
//!   receiver  sliding DFT bank at four sub-bin offsets, symbol clock from the tone peak at 16 hop phases, soft symbols,
//!             de-interleaver, Viterbi
//!   pictures  "Pic:WxH[C][pN];" in the text: after the flush and the prologue every pixel is the mean frequency of N samples
//!             across the bandwidth (MFSK16 / 32 / 64 / 128)

use super::dsp::{
    Bank, ConvEnc, Interleaver, RateConv, Viterbi, binary_code, decay_avg, fsk_soft_bits, gray_code,
};
use super::tables::MFSK_VARICODE;
use super::{Engine, EngineOut, KbdConfig, KbdPicture, Modulator, TextFilter, TextSrc};
use std::f64::consts::PI;
use std::sync::OnceLock;

#[derive(Clone, Copy)]
struct MfskP {
    fs: usize,
    symlen: usize,
    symbits: usize,
    depth: usize,
    tones: usize,
    preamble: usize,
}

const MFSK: [MfskP; 11] = [
    MfskP {
        fs: 8000,
        symlen: 2048,
        symbits: 5,
        depth: 5,
        tones: 32,
        preamble: 107,
    },
    MfskP {
        fs: 8000,
        symlen: 1024,
        symbits: 5,
        depth: 5,
        tones: 32,
        preamble: 107,
    },
    MfskP {
        fs: 11025,
        symlen: 1024,
        symbits: 4,
        depth: 10,
        tones: 16,
        preamble: 107,
    },
    MfskP {
        fs: 8000,
        symlen: 512,
        symbits: 4,
        depth: 10,
        tones: 16,
        preamble: 107,
    },
    MfskP {
        fs: 11025,
        symlen: 512,
        symbits: 4,
        depth: 10,
        tones: 16,
        preamble: 107,
    },
    MfskP {
        fs: 8000,
        symlen: 256,
        symbits: 3,
        depth: 10,
        tones: 8,
        preamble: 107,
    },
    MfskP {
        fs: 8000,
        symlen: 256,
        symbits: 4,
        depth: 10,
        tones: 16,
        preamble: 107,
    },
    MfskP {
        fs: 8000,
        symlen: 128,
        symbits: 4,
        depth: 10,
        tones: 16,
        preamble: 180,
    },
    MfskP {
        fs: 8000,
        symlen: 64,
        symbits: 4,
        depth: 20,
        tones: 16,
        preamble: 214,
    },
    MfskP {
        fs: 8000,
        symlen: 128,
        symbits: 4,
        depth: 400,
        tones: 16,
        preamble: 2500,
    },
    MfskP {
        fs: 8000,
        symlen: 64,
        symbits: 4,
        depth: 800,
        tones: 16,
        preamble: 5000,
    },
];
const POLY1: u32 = 0x6d;
const POLY2: u32 = 0x4f;

fn pic_variant(v: usize) -> bool {
    matches!(v, 3 | 6 | 7 | 8)
}

/// The character of a varicode word (leading 1 included), -1 when none.
pub fn varidec(code: u32) -> i32 {
    static TAB: OnceLock<Vec<i16>> = OnceLock::new();
    let t = TAB.get_or_init(|| {
        let mut t = vec![-1i16; 4096];
        for (c, s) in MFSK_VARICODE.iter().enumerate() {
            let mut v = 0u32;
            for b in s.bytes() {
                v = (v << 1) | (b - b'0') as u32;
            }
            if v < 4096 {
                t[v as usize] = c as i16;
            }
        }
        t
    });
    if code < 4096 {
        t[code as usize] as i32
    } else {
        -1
    }
}

pub struct MfskMod {
    p: MfskP,
    enc: ConvEnc,
    inl: Interleaver,
    rs: Option<RateConv>,
    spacing: f64,
    f0: f64,
    ph: f64,
    bitsh: u32,
    bitstate: usize,
    pre_bits: usize,
    started: bool,
    pic: Option<KbdPicture>,
    pic_after: u64,
    pic_stage: u8,
    flush_left: usize,
    flush_total: usize,
    symbols: u64,
    queue: std::collections::VecDeque<u8>,
    buf: Vec<f32>,
}

impl MfskMod {
    pub fn new(c: &KbdConfig, centre: f64, pic: Option<KbdPicture>, pic_after: u64) -> Self {
        let v = c.variant.min(10);
        let p = MFSK[v];
        let pic =
            pic.filter(|q| q.width > 0 && q.height > 0 && q.rgb.len() >= q.width * q.height * 3);
        let spacing = p.fs as f64 / p.symlen as f64;
        let mut m = MfskMod {
            p,
            enc: ConvEnc::new(7, POLY1, POLY2),
            inl: Interleaver::new(p.symbits, p.depth, true),
            rs: (p.fs != 8000).then(|| RateConv::new(p.fs as f64, 8000.0)),
            spacing,
            f0: centre - (p.tones - 1) as f64 * spacing / 2.0,
            ph: 0.0,
            bitsh: 0,
            bitstate: 0,
            pre_bits: if v >= 9 { 0 } else { p.preamble / 3 },
            started: false,
            pic,
            pic_after,
            pic_stage: 0,
            flush_left: 0,
            flush_total: 0,
            symbols: 0,
            queue: Default::default(),
            buf: Vec::new(),
        };
        // clearbits(): the interleaver is filled with the code of zero bits, nothing is sent
        let data = m.enc.encode(0);
        for _ in 0..p.preamble {
            for i in 0..2 {
                m.bitsh = (m.bitsh << 1) | ((data >> i) & 1);
                m.bitstate += 1;
                if m.bitstate == p.symbits {
                    m.inl.bits(&mut m.bitsh);
                    m.bitstate = 0;
                    m.bitsh = 0;
                }
            }
        }
        m.enc.reset();
        m
    }
    fn queue_char(&mut self, c: u32) {
        self.queue.extend(MFSK_VARICODE[(c & 255) as usize].bytes());
    }
    fn start_flush(&mut self) {
        self.flush_total = 1 + self.p.preamble;
        self.flush_left = self.flush_total;
    }
    fn tone(&mut self, f: f64, n: usize) {
        let w = 2.0 * PI * f / self.p.fs as f64;
        for _ in 0..n {
            self.buf.push(self.ph.cos() as f32);
            self.ph += w;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
        }
    }
    fn append_picture(&mut self) {
        let Some(pic) = self.pic.clone() else { return };
        let bw = (self.p.tones - 1) as f64 * self.spacing;
        let centre = self.f0 + bw / 2.0;
        self.tone(self.f0, 352);
        let (w, h) = (pic.width, pic.height);
        let mut v = Vec::new();
        if pic.colour {
            for y in 0..h {
                for pl in 0..3 {
                    for x in 0..w {
                        v.push(pic.rgb[(y * w + x) * 3 + pl]);
                    }
                }
            }
        } else {
            for i in 0..w * h {
                let r = &pic.rgb[i * 3..i * 3 + 3];
                v.push(((31 * r[0] as u32 + 61 * r[1] as u32 + 8 * r[2] as u32) / 100) as u8);
            }
        }
        for b in v {
            self.tone(centre + bw * (b as f64 - 128.0) / 256.0, pic.spp.max(1));
        }
    }
    fn send_bit(&mut self, bit: u32) {
        let data = self.enc.encode(bit);
        for i in 0..2 {
            self.bitsh = (self.bitsh << 1) | ((data >> i) & 1);
            self.bitstate += 1;
            if self.bitstate == self.p.symbits {
                self.inl.bits(&mut self.bitsh);
                self.send_symbol(self.bitsh);
                self.bitstate = 0;
                self.bitsh = 0;
            }
        }
    }
    fn send_symbol(&mut self, sym: u32) {
        let sym = gray_code(sym & (self.p.tones as u32 - 1));
        self.tone(self.f0 + sym as f64 * self.spacing, self.p.symlen);
        self.symbols += 1;
    }
}

impl Modulator for MfskMod {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc) {
        let before = self.symbols;
        while self.symbols == before {
            if self.pre_bits > 0 {
                self.send_bit(0);
                self.pre_bits -= 1;
                continue;
            }
            if self.flush_left > 0 {
                let b = (self.flush_left == self.flush_total) as u32;
                self.send_bit(b);
                self.flush_left -= 1;
                if self.flush_left == 0 {
                    self.bitsh = 0;
                    self.bitstate = 0;
                    if self.pic_stage == 2 {
                        self.append_picture();
                        self.pic_stage = 3;
                        self.start_flush();
                        self.symbols += 1;
                    } else if self.pic_stage == 3 {
                        self.pic_stage = 5;
                    }
                }
                continue;
            }
            if self.queue.is_empty() {
                if self.pic_stage == 1 {
                    self.pic_stage = 2;
                    self.start_flush();
                    continue;
                }
                if !self.started {
                    self.started = true;
                    for c in [13, 2, 13] {
                        self.queue_char(c);
                    }
                } else if self.pic.is_some() && self.pic_stage == 0 && src.sent >= self.pic_after {
                    let p = self
                        .pic
                        .as_ref()
                        .map(|p| (p.width, p.height, p.colour, p.spp))
                        .unwrap_or_default();
                    let h = if p.3 == 8 {
                        format!(
                            "\nSending Pic:{}x{}{};",
                            p.0,
                            p.1,
                            if p.2 { "C" } else { "" }
                        )
                    } else {
                        format!(
                            "\nSending Pic:{}x{}{}p{};",
                            p.0,
                            p.1,
                            if p.2 { "C" } else { "" },
                            p.3
                        )
                    };
                    for b in h.bytes() {
                        self.queue_char(b as u32);
                    }
                    self.pic_stage = 1;
                } else {
                    let c = src.next_char();
                    self.queue_char(c);
                }
            }
            let b = self.queue.pop_front().unwrap_or(b'0');
            self.send_bit((b - b'0') as u32);
        }
        match self.rs.as_mut() {
            Some(r) => r.process(&self.buf, out),
            None => out.extend_from_slice(&self.buf),
        }
        self.buf.clear();
    }
}

const SETTLE: u64 = 64;
const HOPS: usize = 16;
const PATHS: usize = 4;
const MARGIN: usize = 3;
const BACK: usize = 64;
const LOCK_LEVEL: f64 = 20.0;
const SOFT_GAIN: f64 = 32.0;
const SNR_CAP: f64 = 0.1;
const PIC_NONE: u8 = 0;
const PIC_WAIT: u8 = 1;
const PIC_RX: u8 = 2;
const HILBERT: usize = 63;
const BP: usize = 161;
/// Samples from the end of the header to the first pixel, by variant and by which half of a tone the last bit came from.
const PIC_DELAY: [[u64; 2]; 11] = [
    [0, 0],
    [0, 0],
    [0, 0],
    [352, 864],
    [0, 0],
    [0, 0],
    [352, 608],
    [5088, 5088],
    [1888, 1888],
    [0, 0],
    [0, 0],
];

pub struct MfskEngine {
    p: MfskP,
    variant: usize,
    st: EngineOut,
    spacing: f64,
    centre: f64,
    hop: usize,
    rs: Option<RateConv>,
    tmp: Vec<f32>,
    bank: Bank,
    j: usize,
    nalign: usize,
    align: usize,
    count: usize,
    symcounter: u8,
    hop_idx: u64,
    next_dec: u64,
    decisions: u64,
    r: Vec<f32>,
    e: Vec<f32>,
    ph: Vec<f32>,
    ph_n: Vec<u32>,
    inl: Interleaver,
    dec1: Viterbi,
    dec2: Viterbi,
    pair: [u8; 2],
    met1: f64,
    met2: f64,
    metric: f64,
    sig2: f64,
    amp2: f64,
    shreg: u32,
    hist: Vec<u8>,
    was_locked: bool,
    replay: bool,
    tf: TextFilter,
    // pictures
    pic_capable: bool,
    pic_state: u8,
    emit_half: usize,
    hdr: Vec<u8>,
    n_samp: u64,
    pic_start_at: u64,
    pic_acc: f64,
    pic_cnt: usize,
    pic_n: usize,
    pic_skip: usize,
    hil: Vec<f64>,
    hbuf: Vec<f32>,
    hpos: usize,
    bp_taps: Vec<f32>,
    bp_buf: Vec<f32>,
    bp_pos: usize,
    zr: f64,
    zi: f64,
    pzr: f64,
    pzi: f64,
}

mod engine;
mod engine_build_hilbert;
