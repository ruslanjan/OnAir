// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The chip, symbol and byte assembly of one channel mode.

use super::*;

/// Everything a chip demodulator needs from the receiver besides its channel.
pub(super) struct Ctx<'a> {
    pub(super) done: &'a mut Vec<Done>,
    pub(super) syncs: &'a mut u64,
    pub(super) false_syncs: &'a mut u64,
    pub(super) chan: usize,
    /// The strongest narrow neighbour within 15 kHz (12.5 kHz channels overlap).
    pub(super) neighbour_p: f64,
}

pub(super) fn abort(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, false_sync: bool) {
    if ch.collecting {
        c.n_coll -= 1;
    }
    ch.collecting = false;
    ch.seen = 0;
    if false_sync {
        *ctx.false_syncs += 1;
    }
}

pub(super) fn add_byte(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, b: u8) {
    ch.bytes.push(b);
    if ch.bytes.len() == 1 {
        if b < 9 {
            abort(c, ch, ctx, true);
            return;
        }
        ch.need = proto::air_length(b, ch.format_b);
        if ch.need > MAX_FRAME {
            abort(c, ch, ctx, true);
            return;
        }
    }
    if ch.need > 0 && ch.bytes.len() >= ch.need {
        let phy = if ch.tc {
            if ch.format_b {
                Phy::C1B
            } else if ch.coding == Coding::ThreeOfSix {
                Phy::T1
            } else {
                Phy::C1A
            }
        } else {
            ch.phy
        };
        ctx.done.push(Done {
            chan: ctx.chan,
            phy,
            format_b: ch.format_b,
            bytes: std::mem::take(&mut ch.bytes),
            rssi: ch.rssi,
            snr: ch.rssi - to_db(c.noise.max(1e-20)),
            cfo_hz: ch.cfo_hz,
        });
        abort(c, ch, ctx, false);
    }
}

/// A coded symbol that was not a code word, decided by the soft values; a frame with too many of them is noise.
pub(super) fn soft_symbol(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx) -> bool {
    ch.bad_sym += 1;
    if ch.bad_sym * 4 > ch.sym_n + 8 {
        abort(c, ch, ctx, true);
        return false;
    }
    true
}

pub(super) fn symbol_chip(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, bit: u8, soft: f32) {
    match ch.coding {
        Coding::Nrz => {
            ch.sym_acc = (ch.sym_acc << 1) | bit as u32;
            ch.chip_idx += 1;
            if ch.chip_idx == 8 {
                let b = ch.sym_acc as u8;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                add_byte(c, ch, ctx, b);
            }
        }
        Coding::Manchester => {
            let Some((pb, ps)) = ch.man_prev else {
                ch.man_prev = Some((bit, soft));
                return;
            };
            ch.sym_n += 1;
            let mut b = pb;
            if pb == bit {
                // 00 or 11: the chip pair says which of 10 / 01 is nearer
                if !soft_symbol(c, ch, ctx) {
                    return;
                }
                b = u8::from(ps - soft > 0.0);
            }
            ch.sym_acc = (ch.sym_acc << 1) | b as u32;
            ch.man_prev = None;
            ch.chip_idx += 1;
            if ch.chip_idx == 8 {
                let v = ch.sym_acc as u8;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                add_byte(c, ch, ctx, v);
            }
        }
        Coding::ThreeOfSix => {
            ch.sym_soft[(ch.chip_idx as usize).min(5)] = soft;
            ch.sym_acc = (ch.sym_acc << 1) | bit as u32;
            ch.chip_idx += 1;
            if ch.chip_idx == 6 {
                let word = ch.sym_acc;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                ch.sym_n += 1;
                let n = match proto::decode36(word) {
                    Some(n) => n,
                    None => {
                        // the code word nearest to the soft chips
                        if !soft_symbol(c, ch, ctx) {
                            return;
                        }
                        let mut best = (f32::MIN, 0u8);
                        for k in 0..16u8 {
                            let w = proto::encode36(k);
                            let m: f32 = (0..6)
                                .map(|i| {
                                    if (w >> (5 - i)) & 1 != 0 {
                                        ch.sym_soft[i]
                                    } else {
                                        -ch.sym_soft[i]
                                    }
                                })
                                .sum();
                            if m > best.0 {
                                best = (m, k);
                            }
                        }
                        best.1
                    }
                };
                match ch.nib.take() {
                    None => ch.nib = Some(n),
                    Some(h) => add_byte(c, ch, ctx, (h << 4) | n),
                }
            }
        }
    }
}

pub(super) fn on_chip(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, bit: u8, soft: f64) {
    ch.sh = (ch.sh << 1) | bit as u64;
    if ch.seen < 64 {
        ch.seen += 1;
    }
    if !ch.collecting {
        if ch.seen < 48 {
            return;
        }
        let sp = proto::phy_spec(if ch.tc { Phy::T1 } else { ch.phy });
        let w = ch.sh & 0xFFFF;
        let mut e = pop(w ^ sp.sync as u64);
        let mut ei = pop((!w & 0xFFFF) ^ sp.sync as u64);
        let is_n = ch.phy == Phy::N1 || ch.phy == Phy::N24;
        let mut n_b = false;
        if !ch.tc && is_n && e > 1 && ei > 1 {
            e = pop(w ^ proto::SYNC_N_FORMAT_B as u64);
            ei = pop((!w & 0xFFFF) ^ proto::SYNC_N_FORMAT_B as u64);
            n_b = true;
        }
        if e > 1 && ei > 1 {
            return;
        }
        let inv = ei < e;
        let mut pre = (ch.sh >> 16) & 0xFFFF_FFFF;
        if inv {
            pre = !pre & 0xFFFF_FFFF;
        }
        // the 32 chips before the sync word must be (nearly) the alternating preamble
        if pop((pre ^ (pre >> 1)) & 0x7FFF_FFFF) < 26 {
            return;
        }
        if !c.def.wide && ctx.neighbour_p > 1.5 * c.p_fast {
            return;
        }
        ch.collecting = true;
        ch.invert = inv;
        c.n_coll += 1;
        *ctx.syncs += 1;
        ch.format_b = false;
        ch.decided = !ch.tc;
        ch.coding = if ch.tc { Coding::Nrz } else { sp.coding };
        if is_n {
            ch.coding = Coding::Nrz;
            ch.format_b = n_b;
        }
        ch.pend.clear();
        ch.bytes.clear();
        ch.need = 0;
        ch.chip_idx = 0;
        ch.sym_acc = 0;
        ch.nib = None;
        ch.man_prev = None;
        ch.sym_n = 0;
        ch.bad_sym = 0;
        ch.rssi = to_db(c.p_fast);
        ch.cfo_hz = c.dc * c.def.fs_out / (2.0 * PI);
        return;
    }
    let b = if ch.invert { bit ^ 1 } else { bit };
    let sv = (if ch.invert { -soft } else { soft }) as f32;
    if ch.tc && !ch.decided {
        ch.pend.push((b, sv));
        if ch.pend.len() < 8 {
            return;
        }
        let v = ch.pend.iter().fold(0u32, |a, &(x, _)| (a << 1) | x as u32);
        // mode C: 0x54 then 0xCD (format A) or 0x3D (format B); 010101 is not a 3-of-6 word, so T1 never starts with 0x54
        if ch.pend.len() == 8 && v == 0x54 {
            return;
        }
        if ch.pend.len() > 8 && ch.pend.len() < 16 {
            return;
        }
        ch.decided = true;
        if ch.pend.len() == 16 && (v & 0xFF == 0xCD || v & 0xFF == 0x3D) {
            ch.coding = Coding::Nrz;
            ch.format_b = v & 0xFF == 0x3D;
        } else {
            ch.coding = Coding::ThreeOfSix;
            let pend = std::mem::take(&mut ch.pend);
            for &(x, s) in &pend {
                if !ch.collecting {
                    break;
                }
                symbol_chip(c, ch, ctx, x, s);
            }
            ch.pend = pend;
            ch.pend.clear();
        }
        return;
    }
    symbol_chip(c, ch, ctx, b, sv);
}

/// One working-rate sample of a channel.
pub(super) fn sample_out(c: &mut Chan, ctx: &mut Ctx, re: f64, im: f64) {
    c.k += 1;
    let (mut ar, mut ai) = (re, im);
    for i in 0..2 {
        ar = c.bq[i].run(&mut c.si[i], ar);
        ai = c.bq[i].run(&mut c.sq[i], ai);
    }
    let p = ar * ar + ai * ai;
    c.p_slow += (p - c.p_slow) / 2000.0;
    c.p_fast += (p - c.p_fast) * c.fast_alpha;
    let d = match c.prev {
        Some((pr, pi)) => (ai * pr - ar * pi).atan2(ar * pr + ai * pi),
        None => 0.0,
    };
    c.prev = Some((ar, ai));
    if c.n_coll == 0 {
        c.dc += (d - c.dc) * c.dc_alpha;
    }
    if c.k & 255 == 0 && c.k > 8000 {
        // noise floor: the lowest slow power, creeping up
        c.noise = if c.noise <= 0.0 {
            c.p_slow
        } else {
            (c.noise * 1.0003).min(c.p_slow)
        };
        c.noise = c.noise.max(1e-20);
    }
    let dn = d - c.dc;
    let s = dn > 0.0;
    let mut chips = std::mem::take(&mut c.chips);
    for ch in chips.iter_mut() {
        if s != ch.prev_slice {
            let err = if ch.phase < 0.5 {
                ch.phase
            } else {
                ch.phase - 1.0
            };
            ch.phase -= 0.12 * err;
            ch.prev_slice = s;
        }
        ch.phase += 1.0 / ch.sps;
        // the chip value: the discriminator averaged over 80 % of the chip
        if (0.1..0.9).contains(&ch.phase) {
            ch.acc_sum += dn;
            ch.acc_n += 1;
        }
        if ch.phase >= 1.0 {
            ch.phase -= 1.0;
            let avg = if ch.acc_n > 0 {
                ch.acc_sum / ch.acc_n as f64
            } else {
                dn
            };
            ch.acc_sum = 0.0;
            ch.acc_n = 0;
            on_chip(c, ch, ctx, u8::from(avg > 0.0), avg * c.norm);
        }
    }
    c.chips = chips;
}
