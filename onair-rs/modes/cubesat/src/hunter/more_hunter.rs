// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn emit(
        last_data: &mut Vec<u8>,
        last_pos: &mut u64,
        f: MoreFrame,
        out: &mut Vec<MoreFrame>,
    ) {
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
