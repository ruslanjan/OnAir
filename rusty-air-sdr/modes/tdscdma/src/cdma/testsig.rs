// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! cdma2000 / IS-95 test transmitter (nothing is transmitted): the pilot (W0), the Sync Channel (W32, the real coding
//! chain and Sync Channel Messages), a paging channel and other code channels with random symbols (W1, W8 - W15),
//! each base station at its own PN offset. The built-in signal: two base stations (PN 168 and PN 12) of one system,
//! 2 s (75 whole PN periods) looped, white noise at a stated SNR over the whole band.

use super::CDMA2000;
use super::phy::{
    Bits, ConvEnc, FS, OFFSET_UNIT, PN_LEN, SyncMsg, encapsulate, encode_sync_pdu, interleave_addr,
    pn_i, pn_q, walsh_bit,
};
use crate::util::{LoopGen, Rng, rrc_taps, shape_chips};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

const SYM_CHIPS: i64 = 256;
/// A message every 3 superframes (9 frames: 8 carry it).
const GROUP_FRAMES: i64 = 9;

/// One test base station.
#[derive(Clone, Debug)]
pub struct TxCell {
    /// `pilot_pn` sets the PN offset; `sys_time` is advanced every message.
    pub msg: SyncMsg,
    pub amp: f64,
    /// Channel powers relative to the cell's total, dB.
    pub pilot_db: f64,
    pub sync_db: f64,
    pub paging_db: f64,
    pub other_db: f64,
}

impl Default for TxCell {
    fn default() -> Self {
        TxCell {
            msg: SyncMsg::default(),
            amp: 1.0,
            pilot_db: -7.0,
            sync_db: -16.0,
            paging_db: -12.0,
            other_db: -2.0,
        }
    }
}

/// The Sync Channel modulation symbols (bits) of frames f0 .. f0 + nf - 1 of one cell, the encoder running from
/// frame f0 - 2.
fn sync_symbols(base: &SyncMsg, f0: i64, nf: i64) -> Bits {
    let mut out = Bits::new();
    let mut enc = ConvEnc::default();
    for f in f0 - 2..f0 + nf {
        let g = f.div_euclid(GROUP_FRAMES);
        let q = f - g * GROUP_FRAMES;
        let mut m = base.clone();
        // 4 superframes after the message's last one
        m.sys_time = ((base.sys_time as i64 + 3 * g + 7) as u64) & ((1u64 << 36) - 1);
        let cap = encapsulate(&encode_sync_pdu(&m));
        let mut fb = [0u8; 32];
        fb[0] = u8::from(q == 0);
        if q < 8 {
            for i in 0..31 {
                let k = (31 * q + i) as usize;
                fb[i as usize + 1] = cap.get(k).copied().unwrap_or(0);
            }
        }
        let mut code = Bits::new();
        for &b in &fb {
            enc.push(b, &mut code);
        }
        if f < f0 {
            continue;
        }
        let mut rep = [0u8; 128];
        for i in 0..64 {
            rep[2 * i] = code[i];
            rep[2 * i + 1] = code[i];
        }
        out.extend((0..128).map(|i| rep[interleave_addr(i, 7, 1)]));
    }
    out
}

/// One cell's complex baseband at `FS` (root raised cosine 0.2 chips; no carrier offset, no noise). `start_chip`:
/// where in system time the capture begins (chips after an even second).
pub fn generate_cell(c: &TxCell, samples: usize, start_chip: i64, seed: u64) -> Vec<Complex32> {
    let mut rng = Rng::new(seed);
    let n_chips = samples / 2 + 16;
    let frame = PN_LEN as i64;
    let off = OFFSET_UNIT as i64 * i64::from(c.msg.pilot_pn & 511);
    let l0 = start_chip - off; // the cell's own chip count at the first chip
    let f0 = l0.div_euclid(frame);
    let nf = (n_chips as i64 + (l0 - f0 * frame)) / frame + 2;
    let sy = sync_symbols(&c.msg, f0, nf);
    let gp = 10f64.powf(c.pilot_db / 20.0);
    let gs = 10f64.powf(c.sync_db / 20.0);
    let gg = 10f64.powf(c.paging_db / 20.0);
    let go = 10f64.powf(c.other_db / 20.0) / 8f64.sqrt();
    let (pi, pq) = (pn_i(), pn_q());
    let mut chips = vec![Complex32::new(0.0, 0.0); n_chips];
    let mut pag = 1.0;
    let mut oth = [1.0f64; 8];
    for (j, ch) in chips.iter_mut().enumerate() {
        let l = l0 + j as i64;
        let lp = l.rem_euclid(frame) as usize;
        let w = lp & 63;
        if w == 0 {
            pag = if rng.next_u32() & 1 != 0 { 1.0 } else { -1.0 };
            for v in oth.iter_mut() {
                *v = if rng.next_u32() & 1 != 0 { 1.0 } else { -1.0 };
            }
        }
        let sym = ((l - f0 * frame) / SYM_CHIPS) as usize;
        let ds = if sy.get(sym).copied().unwrap_or(0) != 0 {
            -1.0
        } else {
            1.0
        };
        let sign = |b: bool| if b { -1.0 } else { 1.0 };
        let mut a = gp + gs * ds * sign(walsh_bit(32, w)) + gg * pag * sign(walsh_bit(1, w));
        for (k, o) in oth.iter().enumerate() {
            a += go * o * sign(walsh_bit(8 + k, w));
        }
        let ii = if pi[lp] != 0 { -1.0 } else { 1.0 };
        let qq = if pq[lp] != 0 { -1.0 } else { 1.0 };
        *ch = Complex32::new(ii, qq) * (a * c.amp / 2f64.sqrt()) as f32;
    }
    shape_chips(&chips, &rrc_taps(12, 0.2, 2.0), samples)
}

/// The base stations of the built-in test signal.
pub fn test_cells() -> Vec<TxCell> {
    let msg = SyncMsg {
        sid: 4139,
        nid: 1,
        pilot_pn: 168,
        cdma_freq: 283,
        ext_cdma_freq: 283,
        sys_time: 18_484_000_000, // late 2026, 80 ms units
        lp_sec: 18,
        ltm_off: 4,
        lc_state: 0x1_2345_6789,
        min_p_rev: 6,
        ..SyncMsg::default()
    };
    vec![
        TxCell {
            msg: msg.clone(),
            ..TxCell::default()
        },
        TxCell {
            msg: SyncMsg {
                pilot_pn: 12,
                ..msg
            },
            amp: 0.6,
            ..TxCell::default()
        },
    ]
}

pub struct CdmaGen(LoopGen);

impl CdmaGen {
    /// `cfo_hz` the carrier offset (the second cell 150 Hz further), `snr_db` over the whole 2.4576 MHz band,
    /// `clock_ppm` the transmitters' clock error.
    pub fn new(cells: &[TxCell], cfo_hz: f64, snr_db: f64, clock_ppm: f64, seed: u64) -> CdmaGen {
        let len = (FS * 2.0) as usize;
        let loops = cells
            .iter()
            .enumerate()
            .map(|(i, c)| {
                (
                    generate_cell(c, len, 5000, seed + i as u64),
                    cfo_hz + 150.0 * i as f64,
                )
            })
            .collect();
        CdmaGen(LoopGen::new(
            loops,
            FS,
            0.22,
            snr_db,
            clock_ppm,
            seed ^ 0xC3,
        ))
    }
}

impl Generator for CdmaGen {
    fn mode(&self) -> ModeId {
        CDMA2000
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.fill(out);
    }
}
