// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A test transmission (24 kHz complex, no noise; nothing is transmitted).
pub fn gen_serial(c: &SerialGenCfg, data_bits: &[u8]) -> Vec<C> {
    let mut syms: Vec<i32> = Vec::new();
    if c.std == SerialStd::Mil110 {
        let Some(m) = MIL.iter().find(|m| m.bps == c.bps).copied() else {
            return Vec::new();
        };
        let long = c.long_intl && c.bps != 4800;
        let mut bits = data_bits.to_vec();
        for i in (0..32).rev() {
            bits.push(((EOM >> i) & 1) as u8);
        }
        bits.extend(std::iter::repeat_n(0, 144));
        let mut coded = Vec::new();
        if c.bps == 4800 {
            coded = bits;
        } else {
            let mut e = Enc::default();
            for &b in &bits {
                let (t1, t2) = e.bit(b);
                for _ in 0..m.rep {
                    coded.push(t1);
                    coded.push(t2);
                }
            }
        }
        let ch = if c.bps != 4800 {
            let (rows, cols) = intl_dims(c.bps, long);
            while coded.len() % (rows * cols) != 0 {
                coded.push(0);
            }
            interleave_110(&coded, rows, cols, c.bps)
        } else {
            coded
        };
        let (d1, d2) = if long { (m.d1l, m.d2l) } else { (m.d1s, m.d2s) };
        syms = preamble110(d1, d2, if long { 24 } else { 3 });
        let mut scr = Scr110::new();
        let ch_syms = bits_to_sym110(&ch, &m);
        if c.bps == 75 {
            let excep_every = if long { 360 } else { 45 };
            for (i, &v) in ch_syms.iter().enumerate() {
                let t = sym75((v / 2) as usize, (i + 1) % excep_every == 0);
                for tk in t {
                    syms.push((tk + scr.next()) % 8);
                }
            }
        } else {
            let cyc = m.u + m.k;
            let block_syms = if long { 11520 } else { 1440 };
            let cyc_per_block = block_syms / cyc;
            let mut pos = 0;
            let mut cyc_idx = 0;
            while pos < ch_syms.len() {
                for _ in 0..m.u {
                    let v = ch_syms.get(pos).copied().unwrap_or(0);
                    pos += 1;
                    syms.push((v + scr.next()) % 8);
                }
                let from_end = cyc_per_block - 1 - cyc_idx % cyc_per_block;
                let pat = if from_end == 1 {
                    d1
                } else if from_end == 0 {
                    d2
                } else {
                    -1
                };
                for k in 0..m.k {
                    let v = if pat >= 0 && k < 16 {
                        pre_tribit(pat, k)
                    } else {
                        0
                    };
                    syms.push((v + scr.next()) % 8);
                }
                cyc_idx += 1;
            }
        }
    } else {
        let sy = sync4285();
        let scr = scr4285();
        let Some(p) = P4285
            .iter()
            .find(|q| {
                q.bps == c.bps && q.coded == c.coded && (!c.coded || (q.j >= 12) == c.long_intl)
            })
            .copied()
        else {
            return Vec::new();
        };
        let mut msg: Vec<u8> = Vec::new();
        if c.coded {
            for i in (0..32).rev() {
                msg.push(((SOM >> i) & 1) as u8);
            }
        }
        msg.extend_from_slice(data_bits);
        let tx = if c.coded {
            for i in (0..32).rev() {
                msg.push(((EOM >> i) & 1) as u8);
            }
            msg.extend(std::iter::repeat_n(0, 32 * 32 * p.j + 200));
            let mut e = Enc::default();
            let mut coded = Vec::new();
            for &b in &msg {
                let (t1, t2) = e.bit(b);
                for _ in 0..p.rep {
                    coded.push(t1);
                    coded.push(t2);
                }
            }
            while coded.len() % 32 != 0 {
                coded.push(0);
            }
            // each input bit n goes to row 9n mod 32, delayed j * row cycles
            let mut rows: Vec<VecDeque<u8>> = (0..32)
                .map(|r| VecDeque::from(vec![0u8; p.j * r]))
                .collect();
            let mut tx = Vec::new();
            for n in (0..coded.len()).step_by(32) {
                let mut cyc = [0u8; 32];
                for i in 0..32 {
                    let r = (i * 9) % 32;
                    rows[r].push_back(coded[n + i]);
                    cyc[r] = rows[r].pop_front().unwrap_or(0);
                }
                for (r, &v) in cyc.iter().enumerate() {
                    if p.phy_bits == 3 && r % 4 == 3 {
                        continue;
                    }
                    tx.push(v);
                }
            }
            tx
        } else {
            msg
        };
        let mut pos = 0;
        while pos < tx.len() {
            for &s in &sy {
                syms.push(s * 4);
            }
            for (k, &sc) in scr.iter().enumerate() {
                let mut v = 0;
                if is_data4285(k) {
                    let mut bit = || {
                        let b = tx.get(pos).copied().unwrap_or(0) as usize;
                        pos += 1;
                        b
                    };
                    v = match p.phy_bits {
                        1 => bit() as i32 * 4,
                        2 => {
                            let (b0, b1) = (bit(), bit());
                            [0, 2, 6, 4][b0 * 2 + b1]
                        }
                        _ => {
                            let (b0, b1, b2) = (bit(), bit(), bit());
                            K3BIT4285[b0 * 4 + b1 * 2 + b2]
                        }
                    };
                }
                syms.push((v + sc) % 8);
            }
        }
    }
    let h = rrc();
    let sps = 10;
    let mut bb = vec![C::default(); (c.lead_sec * BASE_RATE) as usize];
    let base = bb.len();
    bb.resize(base + syms.len() * sps + h.len(), C::default());
    for (k, &s) in syms.iter().enumerate() {
        let v = tribit(s);
        for (i, &hv) in h.iter().enumerate() {
            bb[base + k * sps + i] += v * hv;
        }
    }
    bb.extend(std::iter::repeat_n(
        C::default(),
        (c.tail_sec * BASE_RATE) as usize,
    ));
    let mut ph = 0.0f64;
    let step = 2.0 * PI * CARRIER / BASE_RATE;
    for v in bb.iter_mut() {
        *v *= C::new(ph.cos() as f32, ph.sin() as f32);
        ph = (ph + step) % (2.0 * PI);
    }
    bb
}

// ---- Receiver ----
/// What the receiver found since the last `take`.
#[derive(Default, Debug)]
pub struct SerialOut {
    /// Decoded user bits as text (printable characters, the rest as [XX]).
    pub text: String,
    pub events: Vec<String>,
    pub pdus: Vec<D5066>,
    /// Whole messages (start to end of message), as text.
    pub messages: Vec<(String, String)>,
}

#[derive(Clone, Debug, Default)]
pub struct SerialStatus {
    /// 0 searching, 1 signal found, 2 decoding.
    pub state: i32,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub mode: String,
    pub frames: u64,
    pub blocks: u64,
    pub bits_out: u64,
}

/// Bits to text, held back by 32 bits so that an end-of-message word never reaches the text.
#[derive(Default)]
pub(super) struct BitText {
    pub(super) hold: VecDeque<u8>,
    pub(super) cur: u8,
    pub(super) nbits: u32,
    pub(super) msg: String,
    pub(super) stopped: bool,
}

pub(super) const NF: usize = 33;
pub(super) const NB: usize = 12;

#[derive(Clone)]
pub(super) struct Hyp {
    pub(super) p: Prof4285,
    pub(super) d: Delay4285,
    pub(super) v: Viterbi,
    pub(super) partial: Vec<f32>,
    pub(super) reg: u32,
    pub(super) som_seen: bool,
    pub(super) rep: Vec<f32>,
    pub(super) pend: VecDeque<(f32, f32)>,
    pub(super) enc: u32,
    pub(super) agree: f64,
    pub(super) cmp: f64,
}

pub(super) enum Pre {
    Fail,
    Wait,
    Ok,
}

pub struct SerialRx {
    pub(super) std: SerialStd,
    pub(super) force: i32,
    pub(super) h: Vec<f32>,
    pub(super) xfir: Vec<C>,
    pub(super) xpos: usize,
    pub(super) dcount: usize,
    pub(super) ph: f64,
    pub(super) x: Vec<C>,
    pub(super) since_pump: usize,
    pub(super) cursor: usize,
    pub(super) st: SerialStatus,
    pub(super) total_in: u64,
    // equaliser
    pub(super) w: [C; NF],
    pub(super) b: [C; NB],
    pub(super) hist: [C; NB],
    pub(super) eq_sigma2: f64,
    pub(super) ph_eq: f64,
    pub(super) nu: f64,
    // decode state: 0 search, 2 110 data, 3 4285 tracking
    pub(super) mode: i32,
    pub(super) pos: usize,
    pub(super) cfo_rad: f64,
    pub(super) cfo_phase: f64,
    // 110
    pub(super) m: Mil110Mode,
    pub(super) long_intl: bool,
    pub(super) scr: Scr110,
    pub(super) cyc_idx: usize,
    pub(super) vit: Viterbi,
    pub(super) d1: i32,
    pub(super) d2: i32,
    pub(super) soft_ch: Vec<f32>,
    pub(super) eom_reg: u32,
    pub(super) bad_blocks: i32,
    pub(super) set_count: usize,
    pub(super) eom_hit: bool,
    pub(super) known288: Vec<C>,
    // 4285
    pub(super) scr4: Vec<i32>,
    pub(super) known80: Vec<C>,
    pub(super) hyps: Vec<Hyp>,
    pub(super) locked: i32,
    pub(super) som_ever: bool,
    pub(super) frame_missed: i32,
    // output
    pub(super) p5066: Parser5066,
    pub(super) bt: BitText,
    pub(super) out: SerialOut,
}
