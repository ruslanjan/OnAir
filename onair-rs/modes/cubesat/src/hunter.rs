// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sync word hunters on a bit stream: the AX100 / CCSDS ASM framer (`AsmFramer`, the C++ `AsmFramer` of `cubesat_rx.cpp`) and the hunter
//! of the U482C, NGHam, Mobitex, USP and CCSDS concatenated framings (`MoreHunter`, `cubesat_more.cpp`): either polarity, a few bit errors
//! in the sync word, an early look at the header to drop false syncs, and the frame's own checks (Golay, Viterbi, Reed-Solomon, CRC).

use crate::fec::{ConvStream, golay_decode};
use crate::framing::*;
use std::collections::VecDeque;

const ASM_MAX_ERR: u32 = 2;

/// What the ASM framer completed.
pub struct AsmEvent {
    pub ccsds: bool,
    pub body: Vec<u8>,
    pub flags: u32,
    /// The sync word came, the length field did not decode.
    pub golay_failed: bool,
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum AsmSt {
    Hunt,
    Golay,
    Body,
}

/// The AX100 (0x930B51DE) and CCSDS (0x1ACFFC1D) sync words, either polarity, two bit errors; then the Golay field and the bytes it gives,
/// or the fixed CCSDS block.
pub struct AsmFramer {
    st: AsmSt,
    sh: u32,
    nb: u32,
    inv: bool,
    ccsds: bool,
    acc: u32,
    acc_bits: u32,
    flags: u32,
    need: usize,
    body: Vec<u8>,
    pub ccsds_len: usize,
}

impl AsmFramer {
    pub fn new(ccsds_len: usize) -> Self {
        AsmFramer {
            st: AsmSt::Hunt,
            sh: 0,
            nb: 0,
            inv: false,
            ccsds: false,
            acc: 0,
            acc_bits: 0,
            flags: 0,
            need: 0,
            body: Vec::new(),
            ccsds_len,
        }
    }
    pub fn reset(&mut self) {
        *self = AsmFramer::new(self.ccsds_len);
    }
    pub fn in_frame(&self) -> bool {
        self.st != AsmSt::Hunt
    }
    pub fn bit(&mut self, b: u8) -> Option<AsmEvent> {
        if self.st == AsmSt::Hunt {
            self.sh = (self.sh << 1) | (b as u32 & 1);
            self.nb += 1;
            if self.nb < 32 {
                return None;
            }
            for (k, a) in [ASM_AX100, ASM_CCSDS].into_iter().enumerate() {
                let e = (self.sh ^ a).count_ones();
                let ei = (!self.sh ^ a).count_ones();
                if e <= ASM_MAX_ERR || ei <= ASM_MAX_ERR {
                    self.inv = ei < e;
                    self.ccsds = k == 1;
                    self.acc = 0;
                    self.acc_bits = 0;
                    self.body.clear();
                    if self.ccsds {
                        self.st = AsmSt::Body;
                        self.need = self.ccsds_len;
                        self.flags = 0;
                    } else {
                        self.st = AsmSt::Golay;
                    }
                    return None;
                }
            }
            return None;
        }
        let v = (b ^ u8::from(self.inv)) & 1;
        self.acc = (self.acc << 1) | v as u32;
        self.acc_bits += 1;
        if self.st == AsmSt::Golay {
            if self.acc_bits < 24 {
                return None;
            }
            let d = golay_decode(self.acc & 0xFF_FFFF);
            self.acc = 0;
            self.acc_bits = 0;
            match d {
                Some(d) if (d & 0xFF) >= 5 => {
                    self.flags = d & 0xF00;
                    self.need = (d & 0xFF) as usize;
                    self.st = AsmSt::Body;
                    return None;
                }
                _ => {
                    self.st = AsmSt::Hunt;
                    self.nb = 0;
                    return Some(AsmEvent {
                        ccsds: false,
                        body: Vec::new(),
                        flags: 0,
                        golay_failed: true,
                    });
                }
            }
        }
        if self.acc_bits < 8 {
            return None;
        }
        self.body.push(self.acc as u8);
        self.acc = 0;
        self.acc_bits = 0;
        if self.body.len() >= self.need {
            self.st = AsmSt::Hunt;
            self.nb = 0;
            self.sh = 0;
            return Some(AsmEvent {
                ccsds: self.ccsds,
                body: std::mem::take(&mut self.body),
                flags: self.flags,
                golay_failed: false,
            });
        }
        None
    }
}

// ---------------------------------------------------------------- the stream hunter

/// A frame of the more framings.
#[derive(Clone, Debug, Default)]
pub struct MoreFrame {
    pub framing: Option<Framing>,
    /// "U482C", "NGHam", "Mobitex-NX", "BEESAT-1" ...
    pub name: String,
    /// The packet (U482C), the frame (CCSDS), the AX.25 frame (USP), the payload (NGHam), the reframed frame (Mobitex).
    pub data: Vec<u8>,
    pub rs_errors: Option<usize>,
    /// What validated it.
    pub how: String,
    pub inverted: bool,
    pub bit_pos: u64,
    pub callsign: String,
    /// Mobitex: data blocks with a good CRC, data blocks in the frame.
    pub blocks_ok: usize,
    pub blocks_all: usize,
}

/// The settings that a satellite table would choose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoreConfig {
    pub u482c: bool,
    pub ngham: bool,
    pub mobitex: bool,
    pub usp: bool,
    pub concat: bool,
    pub concat_params: ConcatParams,
    pub mobitex_variant: MobitexVariant,
}

impl Default for MoreConfig {
    fn default() -> Self {
        MoreConfig {
            u482c: true,
            ngham: true,
            mobitex: true,
            usp: true,
            concat: true,
            concat_params: ConcatParams::default(),
            mobitex_variant: MobitexVariant::Default,
        }
    }
}

const SYNC_ERR_U482C: u32 = 4;
const SYNC_ERR_NGHAM: u32 = 4;
const SYNC_ERR_MOBITEX: u32 = 1;
const SYNC_ERR_USP: u32 = 13;
const SYNC_ERR_CONCAT: u32 = 4;
const MAX_PEND: usize = 4096;

#[derive(Clone, Copy)]
struct Pend {
    start: u64,
    inv: bool,
    need: usize,
    checked: bool,
}

/// One sync word in a stream of soft bits (either polarity); hands out the `need` soft bits after it (sign corrected).
struct SyncScan {
    sync: u64,
    mask: u64,
    len: u32,
    max_err: u32,
    need: usize,
    ring: Vec<f32>,
    pos: u64,
    sh: u64,
    pend: VecDeque<Pend>,
    /// Bits to look at before the frame's real length is known (0: no early look).
    early_bits: usize,
    skip_until: u64,
}

impl SyncScan {
    fn new(sync: u64, len: u32, max_err: u32, need: usize, early_bits: usize) -> Self {
        let mut r = 1;
        while r < need + 128 {
            r <<= 1;
        }
        SyncScan {
            sync,
            mask: if len >= 64 { !0 } else { (1u64 << len) - 1 },
            len,
            max_err,
            need,
            ring: vec![0.0; r],
            pos: 0,
            sh: 0,
            pend: VecDeque::new(),
            early_bits,
            skip_until: 0,
        }
    }
    fn busy(&self) -> bool {
        self.pend.iter().any(|p| p.checked || self.early_bits == 0)
    }
    fn take(&self, p: &Pend, n: usize) -> Vec<f32> {
        let m = self.ring.len() - 1;
        (0..n)
            .map(|i| {
                let x = self.ring[((p.start + i as u64) as usize) & m];
                if p.inv { -x } else { x }
            })
            .collect()
    }
    /// `early`: the frame's length in bits from the first `early_bits` (0: not a frame). `done`: decodes; the bits the frame took (0: none).
    fn push(
        &mut self,
        s: f32,
        early: &dyn Fn(&[f32]) -> usize,
        done: &mut dyn FnMut(&[f32], bool, u64) -> usize,
    ) {
        let m = self.ring.len() - 1;
        self.ring[(self.pos as usize) & m] = s;
        self.pos += 1;
        self.sh = (self.sh << 1) | u64::from(s > 0.0);
        if self.pos >= self.len as u64 && self.pos >= self.skip_until {
            let e = ((self.sh ^ self.sync) & self.mask).count_ones();
            if e <= self.max_err || self.len - e <= self.max_err {
                if self.pend.len() >= MAX_PEND {
                    self.pend.pop_front();
                }
                self.pend.push_back(Pend {
                    start: self.pos,
                    inv: e > self.max_err,
                    need: self.need,
                    checked: self.early_bits == 0,
                });
            }
        }
        let mut k = 0;
        while k < self.pend.len() {
            let p = self.pend[k];
            let have = (self.pos - p.start) as usize;
            if p.start < self.skip_until {
                self.pend.remove(k);
                continue;
            }
            let mut p = p;
            if !p.checked && have >= self.early_bits {
                let n = early(&self.take(&p, self.early_bits));
                if n == 0 {
                    self.pend.remove(k);
                    continue;
                }
                p.need = n.min(self.need);
                p.checked = true;
                self.pend[k] = p;
            }
            if p.checked && have >= p.need {
                self.pend.remove(k);
                let v = self.take(&p, p.need);
                let used = done(&v, p.inv, p.start);
                if used > 0 {
                    self.skip_until = p.start + used.min(p.need) as u64;
                }
                continue;
            }
            k += 1;
        }
    }
}

fn hard_bytes(v: &[f32]) -> Vec<u8> {
    let mut b = vec![0u8; v.len() / 8];
    for i in 0..b.len() * 8 {
        if v[i] > 0.0 {
            b[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    b
}

fn word24(v: &[f32]) -> u32 {
    v.iter()
        .take(24)
        .fold(0u32, |w, &x| (w << 1) | u32::from(x > 0.0))
}

/// Every hunter of the more framings on one bit stream.
pub struct MoreHunter {
    cfg: MoreConfig,
    u482c: SyncScan,
    ngham: SyncScan,
    mob: SyncScan,
    mob_nx: SyncScan,
    usp: SyncScan,
    concat_asm: [SyncScan; 2],
    vit: [ConvStream; 2],
    prev_soft: f32,
    nbits: u64,
    diff_prev: [u8; 2],
    last_data: Vec<u8>,
    last_pos: u64,
    /// Frames that failed their checks after a sync word.
    pub failed: u64,
}

impl MoreHunter {
    pub fn new(cfg: MoreConfig) -> Self {
        let mob_v = if cfg.mobitex_variant == MobitexVariant::Beesat1 {
            MobitexVariant::Default
        } else {
            cfg.mobitex_variant
        };
        let mob_need = mobitex_max_bytes(mob_v) * 8;
        let usp_sync = u64::from_be_bytes(USP_SYNC);
        let cb = cfg.concat_params.block_bytes() * 8;
        MoreHunter {
            cfg,
            u482c: SyncScan::new(SYNC_U482C as u64, 32, SYNC_ERR_U482C, (3 + 255) * 8, 24),
            ngham: SyncScan::new(SYNC_NGHAM as u64, 32, SYNC_ERR_NGHAM, (3 + 255) * 8, 24),
            mob: SyncScan::new(SYNC_MOBITEX as u64, 16, SYNC_ERR_MOBITEX, mob_need, 88),
            mob_nx: SyncScan::new(SYNC_MOBITEX_NX as u64, 16, SYNC_ERR_MOBITEX, mob_need, 88),
            usp: SyncScan::new(
                usp_sync,
                64,
                SYNC_ERR_USP,
                USP_PLS_BITS + USP_MAX_SYMBOLS,
                USP_PLS_BITS,
            ),
            concat_asm: [
                SyncScan::new(ASM_CCSDS as u64, 32, SYNC_ERR_CONCAT, cb, 0),
                SyncScan::new(ASM_CCSDS as u64, 32, SYNC_ERR_CONCAT, cb, 0),
            ],
            vit: [
                ConvStream::new(cfg.concat_params.conv),
                ConvStream::new(cfg.concat_params.conv),
            ],
            prev_soft: 0.0,
            nbits: 0,
            diff_prev: [0; 2],
            last_data: Vec::new(),
            last_pos: 0,
            failed: 0,
        }
    }
    pub fn config(&self) -> &MoreConfig {
        &self.cfg
    }
    pub fn reset(&mut self) {
        *self = MoreHunter::new(self.cfg);
    }
    /// A frame is being collected.
    pub fn busy(&self) -> bool {
        self.u482c.busy()
            || self.ngham.busy()
            || self.usp.busy()
            || self.concat_asm[0].busy()
            || self.concat_asm[1].busy()
    }

    fn emit(last_data: &mut Vec<u8>, last_pos: &mut u64, f: MoreFrame, out: &mut Vec<MoreFrame>) {
        // the two Viterbi alignments (or both polarities) find the same frame: report it once
        if f.data == *last_data && f.bit_pos < *last_pos + 600 && f.bit_pos + 600 > *last_pos {
            return;
        }
        last_data.clone_from(&f.data);
        *last_pos = f.bit_pos;
        out.push(f);
    }

    /// One bit (the slicer's decision as a soft value, > 0 is a 1).
    pub fn push(&mut self, s: f32, out: &mut Vec<MoreFrame>) {
        let s = if s.is_finite() { s } else { 0.0 };
        let h = if s > 0.0 { 1.0 } else { -1.0 };
        let cfg = self.cfg;
        let failed = &mut self.failed;
        let ld = &mut self.last_data;
        let lp = &mut self.last_pos;
        if cfg.u482c {
            let early = |v: &[f32]| -> usize {
                match golay_decode(word24(v)) {
                    Some(lf) if lf & U482C_RS != 0 && (lf & 0xFF) > 32 => {
                        (3 + (lf & 0xFF) as usize) * 8
                    }
                    _ => 0,
                }
            };
            self.u482c.push(h, &early, &mut |v, inv, st| {
                let b = hard_bytes(v);
                let Some((pk, rs, fl)) = u482c_decode(&b) else {
                    *failed += 1;
                    return 0;
                };
                let how = format!(
                    "Golay{}{}",
                    if fl & U482C_CONV != 0 {
                        " + Viterbi"
                    } else {
                        ""
                    },
                    if fl & U482C_RS != 0 {
                        " + Reed-Solomon"
                    } else {
                        ""
                    }
                );
                let used = golay_decode(word24(v)).map_or(0, |lf| (3 + (lf & 0xFF) as usize) * 8);
                Self::emit(
                    ld,
                    lp,
                    MoreFrame {
                        framing: Some(Framing::U482c),
                        name: "U482C".into(),
                        data: pk,
                        rs_errors: rs,
                        how,
                        inverted: inv,
                        bit_pos: st,
                        ..MoreFrame::default()
                    },
                    out,
                );
                used
            });
        }
        if cfg.ngham {
            let early =
                |v: &[f32]| -> usize { ngham_size(word24(v)).map_or(0, |i| (3 + NGH_CW[i]) * 8) };
            self.ngham.push(h, &early, &mut |v, inv, st| {
                let b = hard_bytes(v);
                let Some((pl, rs, _)) = ngham_decode(&b) else {
                    *failed += 1;
                    return 0;
                };
                let used = ngham_size(word24(v)).map_or(0, |i| (3 + NGH_CW[i]) * 8);
                Self::emit(
                    ld,
                    lp,
                    MoreFrame {
                        framing: Some(Framing::Ngham),
                        name: "NGHam".into(),
                        data: pl,
                        rs_errors: Some(rs),
                        how: if rs > 0 {
                            "Reed-Solomon + CRC-16".into()
                        } else {
                            "CRC-16".into()
                        },
                        inverted: inv,
                        bit_pos: st,
                        ..MoreFrame::default()
                    },
                    out,
                );
                used
            });
        }
        if cfg.mobitex {
            for nx in [false, true] {
                let cv = cfg.mobitex_variant;
                let (ev, check) = if nx {
                    (
                        cv,
                        cv != MobitexVariant::Default && cv != MobitexVariant::Beesat1,
                    )
                } else {
                    (MobitexVariant::Default, true)
                };
                let early = move |v: &[f32]| -> usize {
                    mobitex_early(&hard_bytes(v), ev, check).unwrap_or(0)
                };
                let mut done = |v: &[f32], inv: bool, st: u64| -> usize {
                    let b = hard_bytes(v);
                    let mut variant = if nx { cv } else { MobitexVariant::Default };
                    let mut mf = mobitex_decode(&b, variant);
                    if mf.is_none() && nx && variant == MobitexVariant::Default {
                        variant = MobitexVariant::Beesat1;
                        mf = mobitex_decode(&b, variant);
                    }
                    let Some(mf) = mf else {
                        *failed += 1;
                        return 0;
                    };
                    let okb = mf.block_ok.iter().filter(|&&o| o).count();
                    let name = match variant {
                        MobitexVariant::Beesat1 => "BEESAT-1",
                        MobitexVariant::Beesat9 => "BEESAT-9",
                        MobitexVariant::Default if nx => "Mobitex-NX",
                        MobitexVariant::Default => "Mobitex",
                    };
                    let used = (mob_header(variant) + mf.blocks.len() * MOB_BLOCK) * 8;
                    Self::emit(
                        ld,
                        lp,
                        MoreFrame {
                            framing: Some(Framing::Mobitex),
                            name: name.into(),
                            how: format!("FEC + CRC-16 ({okb} of {} blocks)", mf.block_ok.len()),
                            blocks_ok: okb,
                            blocks_all: mf.block_ok.len(),
                            data: mf.reframed,
                            callsign: mf.callsign,
                            inverted: inv,
                            bit_pos: st,
                            rs_errors: None,
                        },
                        out,
                    );
                    used
                };
                if nx {
                    self.mob_nx.push(h, &early, &mut done);
                } else {
                    self.mob.push(h, &early, &mut done);
                }
            }
        }
        if cfg.usp {
            let early = |v: &[f32]| -> usize { usp_frame_symbols(v) };
            self.usp.push(s, &early, &mut |v, inv, st| {
                let Some((ax, rs, dl)) = usp_decode(v) else {
                    *failed += 1;
                    return 0;
                };
                Self::emit(
                    ld,
                    lp,
                    MoreFrame {
                        framing: Some(Framing::Usp),
                        name: "USP".into(),
                        data: ax,
                        rs_errors: Some(rs),
                        how: format!("Viterbi + Reed-Solomon ({dl} byte block)"),
                        inverted: inv,
                        bit_pos: st,
                        ..MoreFrame::default()
                    },
                    out,
                );
                USP_PLS_BITS + (dl + 32) * 16
            });
        }
        if cfg.concat {
            // two symbol pair alignments: (2k, 2k + 1) and (2k + 1, 2k + 2)
            let k = (self.nbits & 1) as usize;
            self.vit[k].push(self.prev_soft, s);
            let bits = std::mem::take(&mut self.vit[k].out);
            let cp = cfg.concat_params;
            let early = |_: &[f32]| -> usize { 0 };
            for b in &bits {
                let mut bit = *b;
                if cp.differential {
                    let d = bit ^ self.diff_prev[k];
                    self.diff_prev[k] = bit;
                    bit = d;
                }
                self.concat_asm[k].push(
                    if bit != 0 { 1.0 } else { -1.0 },
                    &early,
                    &mut |v, inv, st| {
                        let b = hard_bytes(v);
                        let Some((fr, rs)) = ccsds_concat_decode(&b, &cp) else {
                            *failed += 1;
                            return 0;
                        };
                        Self::emit(
                            ld,
                            lp,
                            MoreFrame {
                                framing: Some(Framing::CcsdsConcat),
                                name: "CCSDS concatenated".into(),
                                data: fr,
                                rs_errors: Some(rs),
                                how: "Viterbi + Reed-Solomon".into(),
                                inverted: inv,
                                bit_pos: st * 2,
                                ..MoreFrame::default()
                            },
                            out,
                        );
                        v.len()
                    },
                );
            }
            let mut bits = bits;
            bits.clear();
            self.vit[k].out = bits;
        }
        self.prev_soft = s;
        self.nbits += 1;
    }
}
