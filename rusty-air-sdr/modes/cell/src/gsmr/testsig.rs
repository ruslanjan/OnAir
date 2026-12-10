// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R test signal: base stations on the railway ARFCNs around 922.8 MHz, each sending FCCH, SCH, the BCCH (SI1,
//! SI2, SI3, SI4, SI2ter on the eight TC positions), CCCH blocks (one paging and one assignment kind, no identities)
//! and dummy bursts, GMSK at 8 samples per symbol, resampled to the output rate.

use super::GSMR;
use super::phy::{
    BURST_SYMS, DUMMY, SYMBOL_RATE, gmsk_burst, normal_burst, sch_encode, sync_burst, xcch_encode,
    xcch_interleave,
};
use super::si::{
    Lai, Si3, encode_paging_kind, encode_si1, encode_si2, encode_si2ter, encode_si3, encode_si4,
    idle_frame,
};
use crate::dsp::Resampler;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

pub const NATIVE_RATE: f64 = 8.0 * SYMBOL_RATE;
pub const TEST_CENTRE_HZ: f64 = 922.8e6;

#[derive(Clone, Debug)]
pub struct CellCfg {
    pub arfcn: u32,
    pub ncc: u32,
    pub bcc: u32,
    pub si: Si3,
    pub cell_alloc: Vec<u32>,
    pub neigh: Vec<u32>,
    pub ncc_permitted: u8,
    pub fn0: u32,
    pub phase: usize,
    pub amp: f32,
    pub ccch_load: bool,
}

/// The two cells of the default test signal: (ARFCN, NCC, BCC, LAC, cell, phase, first frame, amplitude).
pub fn test_cells() -> Vec<CellCfg> {
    [
        (960, 1, 2, 4711, 12001, 3100, 100, 0.30f32),
        (968, 1, 5, 4711, 12002, 7777, 1900, 0.22),
    ]
    .iter()
    .map(|&(arfcn, ncc, bcc, lac, cell, phase, fn0, amp)| CellCfg {
        arfcn,
        ncc,
        bcc,
        si: Si3 {
            cell_id: cell,
            lai: Lai {
                mcc: 1,
                mnc: 1,
                mnc_digits: 2,
                lac,
            },
            t3212: 10,
            rx_lev_access_min: 12,
            resel_hyst_db: 4,
            ..Si3::default()
        },
        cell_alloc: vec![arfcn - 2, arfcn, arfcn + 2],
        neigh: [955, 958, 961, 967, 970, 973]
            .into_iter()
            .filter(|&n| n != arfcn)
            .collect(),
        ncc_permitted: 0xFF,
        fn0,
        phase,
        amp,
        ccch_load: true,
    })
    .collect()
}

pub fn arfcn_hz(n: u32) -> f64 {
    (935.0 + 0.2 * (n as f64 - 1024.0)) * 1e6
}

const FRAME8: usize = 10_000;
const SLOT8: usize = 1250;

/// n frames of one base station at 8 samples per symbol (10000 a frame) from frame number fn0.
pub fn bts_frames(c: &CellCfg, fn0: u32, n_frames: usize) -> Vec<Complex32> {
    let base = 64usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); n_frames * FRAME8 + 128 + (BURST_SYMS + 4) * 8];
    let mut place = |burst: &[u8], frame: usize, slot: usize| {
        let g = gmsk_burst(burst, 8);
        let at = base + frame * FRAME8 + slot * SLOT8 - 16;
        for (i, v) in g.iter().enumerate() {
            if let Some(b) = buf.get_mut(at + i) {
                *b += v;
            }
        }
    };
    let s = &c.si;
    let sched = [
        encode_si1(&c.cell_alloc, s),
        encode_si2(&c.neigh, c.ncc_permitted, s),
        encode_si3(s),
        encode_si4(s),
        encode_si2ter(),
        idle_frame(),
        encode_si3(s),
        encode_si4(s),
    ];
    let bsic = (c.ncc << 3) | c.bcc;
    for f in 0..n_frames {
        let fnum = (fn0 + f as u32) % (26 * 51 * 2048);
        let m = (fnum % 51) as usize;
        let tc = ((fnum / 51) % 8) as usize;
        for sl in 1..8 {
            place(&DUMMY, f, sl);
        }
        if m.is_multiple_of(10) && m <= 40 {
            place(&[0u8; 148], f, 0);
        } else if m % 10 == 1 && m <= 41 {
            place(&sync_burst(&sch_encode(bsic, fnum)), f, 0);
        } else if m == 50 {
            place(&DUMMY, f, 0);
        } else {
            let b0 = [2, 6, 12, 16, 22, 26, 32, 36, 42, 46]
                .into_iter()
                .rfind(|&st| m >= st && m < st + 4)
                .unwrap_or(2);
            let mf = fnum / 51;
            let fr = if b0 == 2 {
                sched[tc]
            } else if !c.ccch_load {
                idle_frame()
            } else if b0 == 6 {
                encode_paging_kind(0x21)
            } else if b0 == 12 && mf & 1 == 0 {
                encode_paging_kind(0x3F)
            } else {
                idle_frame()
            };
            let blk = xcch_interleave(&xcch_encode(&fr));
            place(&normal_burst(&blk[m - b0], c.bcc as usize, 1), f, 0);
        }
    }
    buf[base..base + n_frames * FRAME8].to_vec()
}

struct Bts {
    c: CellCfg,
    off_hz: f64,
    pos: f64,
    ph: f64,
    skip: usize,
    fnum: u32,
    buf: Vec<Complex32>,
}

pub struct GsmrGen {
    rate: f64,
    cfo: f64,
    cph: f64,
    noise: f64,
    rs: Resampler,
    bts: Vec<Bts>,
    rng: Rng,
    tmp: Vec<Complex32>,
    clock: f64,
}

impl GsmrGen {
    /// `rate`: output rate, centred on `TEST_CENTRE_HZ`; `snr_db` of the strongest cell in 200 kHz (>= 99: no noise);
    /// `cfo_hz`: offset of the whole signal; `clock_ppm`: the base stations' clock error.
    pub fn new(
        cells: Vec<CellCfg>,
        rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> GsmrGen {
        let pmax = cells
            .iter()
            .map(|c| (c.amp * c.amp) as f64)
            .fold(0.0, f64::max);
        let noise = if snr_db >= 99.0 {
            0.0
        } else {
            (pmax * (rate / 200e3) / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
        };
        let bts = cells
            .into_iter()
            .map(|c| Bts {
                off_hz: arfcn_hz(c.arfcn) - TEST_CENTRE_HZ,
                pos: 0.0,
                ph: 0.0,
                skip: c.phase,
                fnum: c.fn0,
                buf: Vec::new(),
                c,
            })
            .collect();
        GsmrGen {
            rate,
            cfo: cfo_hz,
            cph: 0.0,
            noise,
            rs: Resampler::new((0.5 * rate / NATIVE_RATE).min(0.5) * 0.95, 0),
            bts,
            rng: Rng::new(seed),
            tmp: Vec::new(),
            clock: 1.0 + clock_ppm * 1e-6,
        }
    }

    fn step(&self) -> f64 {
        NATIVE_RATE / self.rate * self.clock
    }
}

impl Generator for GsmrGen {
    fn mode(&self) -> ModeId {
        GSMR
    }

    fn generate(&mut self, o: &mut [Complex32]) {
        let n = o.len();
        o.iter_mut().for_each(|v| *v = Complex32::new(0.0, 0.0));
        self.tmp.resize(n, Complex32::new(0.0, 0.0));
        let step = self.step();
        let h = self.rs.half_len() as f64;
        for b in self.bts.iter_mut() {
            let mut done = 0;
            while done < n {
                if b.pos + h + 2.0 >= b.buf.len() as f64 {
                    let keep = (b.pos.floor() - h - 2.0).max(0.0) as usize;
                    if keep > 0 {
                        b.buf.drain(..keep.min(b.buf.len()));
                        b.pos -= keep as f64;
                    }
                    let f = bts_frames(&b.c, b.fnum, 51);
                    b.fnum = (b.fnum + 51) % (26 * 51 * 2048);
                    let from = std::mem::take(&mut b.skip).min(f.len());
                    b.buf.extend_from_slice(&f[from..]);
                    continue;
                }
                let fit = ((b.buf.len() as f64 - h - 2.0 - b.pos) / step).floor() as usize + 1;
                let m = (n - done).min(fit);
                self.rs
                    .run(&b.buf, b.pos, step, &mut self.tmp[done..done + m]);
                b.pos += step * m as f64;
                done += m;
            }
            let w = 2.0 * PI * b.off_hz / self.rate;
            for i in 0..n {
                o[i] +=
                    self.tmp[i] * b.c.amp * Complex32::new(b.ph.cos() as f32, b.ph.sin() as f32);
                b.ph = (b.ph + w) % (2.0 * PI);
            }
        }
        let wc = 2.0 * PI * self.cfo / self.rate;
        for v in o.iter_mut() {
            if self.cfo != 0.0 {
                *v *= Complex32::new(self.cph.cos() as f32, self.cph.sin() as f32);
                self.cph = (self.cph + wc) % (2.0 * PI);
            }
            *v += self.rng.noise(self.noise);
        }
    }
}
