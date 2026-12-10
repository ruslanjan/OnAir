// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NB-IoT test signal: one cell (NPSS, NSSS, NRS, NPBCH with the MIB-NB, SIB1-NB on the NPDSCH, other users' data,
//! and for in-band cells the LTE carrier's reference signals) at 1.92 Msps, resampled to the output rate with a
//! carrier offset (plus the cell's raster offset), a sample-clock error and noise at a stated SNR per resource element.
//! It uses the test network code 001-01. Nothing is transmitted.

use super::NBIOT;
use super::phy::*;
use crate::dsp::Resampler;
use crate::fec::{CRC24A, append_crc, conv_encode, conv_rate_match, gold};
use crate::lte::asn::Plmn;
use crate::lte::phy::{qpsk, txd_encode};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const ZERO: Complex32 = Complex32::new(0.0, 0.0);

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub pci: usize,
    /// NRS antenna ports 1, 2.
    pub ports: usize,
    pub mib: Mib,
    pub sib1: Sib1,
    /// In-band: the LTE cell's CRS ports and v_shift.
    pub crs_ports: usize,
    pub crs_shift: usize,
    pub sfn0: usize,
    /// The Rel-14 NPBCH symbol rotation.
    pub rot14: bool,
    pub amp: f64,
    pub load: bool,
    pub seed: u64,
}

/// The test cells: 0 standalone (1 port), 1 guard band (2 ports), 2 in-band same PCI (2 ports), 3 in-band other PCI.
/// Returns the cell and its raster offset in Hz.
pub fn test_cell(scene: usize) -> (GenCfg, f64) {
    let (pci, ports, mode, sched, band, tac, cell_id, raster) = [
        (100, 1, STANDALONE, 1, 8, 0x1A2B, 0x0123456, 2),
        (250, 2, GUARDBAND, 2, 20, 0x2B3C, 0x0234567, 0),
        (17, 2, INBAND_SAME, 0, 3, 0x3C4D, 0x0345678, 1),
        (400, 1, INBAND_DIFF, 4, 20, 0x4D5E, 0x0456789, 3),
    ][scene.min(3)];
    let cfg = GenCfg {
        pci,
        ports,
        mib: Mib {
            sched,
            value_tag: 5,
            hsfn_lsb: 1,
            mode,
            raster,
            crs_seq: 9,
            num_crs: u32::from(scene == 3),
            ..Mib::default()
        },
        sib1: Sib1 {
            hsfn_msb: 3,
            plmns: vec![Plmn {
                mcc: 1,
                mnc: 1,
                mnc_digits: 2,
                reserved: false,
            }],
            tac,
            cell_id,
            barred: false,
            intra_freq_resel: true,
            q_rx_lev_min_dbm: -128,
            q_qual_min_db: -20,
            p_max: Some(23),
            band,
        },
        crs_ports: if mode == INBAND_DIFF { 4 } else { ports },
        crs_shift: if mode == INBAND_DIFF {
            (pci + 2) % 6
        } else {
            pci % 6
        },
        sfn0: 37 * (scene + 1),
        rot14: scene % 2 == 1,
        amp: 0.3,
        load: true,
        seed: 5 + pci as u64,
    };
    let off = [2.5e3, -7.5e3, -2.5e3, 7.5e3][scene.min(3)];
    (cfg, off)
}

/// The frames of one cell at 1.92 Msps.
pub struct FrameGen {
    c: GenCfg,
    nf: usize,
    rng: Rng,
    tti: Option<usize>,
    npbch: Vec<u8>,
    sib1e: Vec<u8>,
    nb_bits: usize,
    inband: bool,
    pb_res: Vec<(usize, usize)>,
    pd_res: Vec<(usize, usize)>,
    a: f32,
}

impl FrameGen {
    pub fn new(c: GenCfg) -> FrameGen {
        let inband = c.mib.mode == INBAND_SAME || c.mib.mode == INBAND_DIFF;
        let pd_res = npdsch_res(c.pci, c.ports, inband, c.crs_ports, c.crs_shift);
        let nb_bits = pd_res.len() * 2;
        let tbs = sib1_tbs(c.mib.sched);
        let mut tb = sib1_encode(&c.sib1, tbs);
        tb.resize(tbs, 0);
        append_crc(&mut tb, CRC24A, 24, 0);
        FrameGen {
            nf: c.sfn0 & 1023,
            rng: Rng::new(c.seed),
            tti: None,
            npbch: Vec::new(),
            sib1e: conv_rate_match(&conv_encode(&tb), nb_bits * 8),
            nb_bits,
            inband,
            pb_res: npbch_res(c.pci),
            pd_res,
            a: (c.amp / 12f64.sqrt()) as f32,
            c,
        }
    }

    fn qpsk_r(&mut self) -> Complex32 {
        let r = self.rng.next_u32();
        qpsk((r & 1) as u8, ((r >> 1) & 1) as u8)
    }

    fn put(
        &self,
        g: &mut [Grid],
        res: &[(usize, usize)],
        d: &[Complex32],
        rot: Option<&[Complex32]>,
    ) {
        let y = txd_encode(d, self.c.ports);
        for (p, yp) in y.iter().enumerate() {
            for (j, (&(l, k), &v)) in res.iter().zip(yp).enumerate() {
                let t = rot.map_or(Complex32::new(1.0, 0.0), |r| r[j]);
                g[p][l][k] += v * t * self.a;
            }
        }
    }

    fn nrs(&self, g: &mut [Grid], sf: usize) {
        for (p, gp) in g.iter_mut().enumerate() {
            for l in [5, 6, 12, 13] {
                if let Some(base) = nrs_base(p, l, self.c.pci) {
                    for m in 0..2 {
                        gp[l][base + 6 * m] = nrs_value(self.c.pci, sf, l, m) * self.a;
                    }
                }
            }
        }
    }

    fn crs(&mut self, g: &mut [Grid]) {
        if !self.inband {
            return;
        }
        for p in 0..self.c.crs_ports {
            for l in 0..SYMS {
                if let Some(base) = crs_base(p, l, self.c.crs_shift) {
                    for k in (base..SC).step_by(6) {
                        let v = self.qpsk_r() * self.a;
                        g[p.min(self.c.ports - 1)][l][k] = v;
                    }
                }
            }
        }
    }

    /// The SIB1-NB subframe index 0 .. 7 of this frame and the first frame of its repetition.
    fn sib1_index(&self, frame: usize) -> Option<(usize, usize)> {
        let reps = sib1_reps(self.c.mib.sched);
        if reps == 0 {
            return None;
        }
        let (pos, step, s0) = (frame % 256, 256 / reps, sib1_start_frame(reps, self.c.pci));
        (0..reps).find_map(|r| {
            let d = pos as i64 - (s0 + step * r) as i64;
            ((0..=14).contains(&d) && d % 2 == 0).then(|| (d as usize / 2, frame - d as usize))
        })
    }

    pub fn next_frame(&mut self) -> Vec<Complex32> {
        let f = self.nf;
        let mut out = vec![ZERO; FRAME];
        if self.tti != Some(f / 64) {
            self.tti = Some(f / 64);
            let mib = Mib {
                sfn_msb: ((f / 64) & 15) as u32,
                ..self.c.mib
            };
            self.npbch = npbch_code(&mib, self.c.ports, self.c.pci);
        }
        let ports = self.c.ports;
        for sf in 0..10 {
            let mut g = vec![empty_grid(); ports];
            let mut nrs_on = false;
            let mut data = false;
            if sf == 0 {
                let seg = (f % 64) / 8;
                let d: Vec<Complex32> = (0..100)
                    .map(|i| {
                        qpsk(
                            self.npbch[200 * seg + 2 * i],
                            self.npbch[200 * seg + 2 * i + 1],
                        )
                    })
                    .collect();
                let rot = self.c.rot14.then(|| npbch_rotation(self.c.pci, f));
                self.put(&mut g, &self.pb_res.clone(), &d, rot.as_deref());
                nrs_on = true;
                self.crs(&mut g);
            } else if sf == 4 {
                if let Some((idx, first)) = self.sib1_index(f) {
                    let cinit = (0xFFFFu32 << 14)
                        + (((first & 1) as u32) << 13)
                        + (4 << 9)
                        + self.c.pci as u32;
                    let sc = gold(cinit, self.nb_bits * 8);
                    let d: Vec<Complex32> = (0..self.nb_bits / 2)
                        .map(|i| {
                            let b = idx * self.nb_bits + 2 * i;
                            qpsk(self.sib1e[b] ^ sc[b], self.sib1e[b + 1] ^ sc[b + 1])
                        })
                        .collect();
                    self.put(&mut g, &self.pd_res.clone(), &d, None);
                    nrs_on = true;
                    self.crs(&mut g);
                } else {
                    data = self.c.load;
                }
            } else if sf == 5 {
                let d = npss_seq();
                for l in 3..SYMS {
                    for k in 0..11 {
                        g[0][l][k] = d[k] * npss_cover(l) * self.a;
                    }
                }
            } else if sf == 9 && f.is_multiple_of(2) {
                let d = nsss_seq(self.c.pci, (f / 2) % 4);
                for (n, &v) in d.iter().enumerate() {
                    g[0][3 + n / 12][n % 12] = v * self.a;
                }
            } else {
                data = self.c.load;
            }
            if data {
                nrs_on = true;
                let d: Vec<Complex32> = (0..self.pd_res.len()).map(|_| self.qpsk_r()).collect();
                self.put(&mut g, &self.pd_res.clone(), &d, None);
                self.crs(&mut g);
            }
            if nrs_on {
                self.nrs(&mut g, sf);
            }
            let mut tot = empty_grid();
            for (p, gp) in g.iter().enumerate() {
                let gain = if p == 0 {
                    Complex32::new(1.0, 0.0)
                } else {
                    Complex32::from_polar(0.8, 0.6)
                };
                for l in 0..SYMS {
                    for k in 0..SC {
                        tot[l][k] += gp[l][k] * gain;
                    }
                }
            }
            modulate(&tot, &mut out[sf * SUBFRAME..(sf + 1) * SUBFRAME]);
        }
        self.nf = (self.nf + 1) & 1023;
        out
    }
}

pub struct NbiotGen {
    fg: FrameGen,
    rs: Resampler,
    buf: Vec<Complex32>,
    pos: f64,
    step: f64,
    out_rate: f64,
    cfo: f64,
    ph: f64,
    sigma: f64,
    rng: Rng,
}

impl NbiotGen {
    /// `snr_db` per resource element (>= 99: none); `cfo_hz` added to the cell's raster offset.
    pub fn new(
        scene: usize,
        out_rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> NbiotGen {
        let (cfg, raster) = test_cell(scene);
        let sig = cfg.amp * cfg.amp;
        NbiotGen {
            fg: FrameGen::new(cfg),
            rs: Resampler::new((0.5 * out_rate / FS).min(0.5) * 0.94, 0),
            buf: Vec::new(),
            pos: 0.0,
            step: FS / out_rate * (1.0 + clock_ppm * 1e-6),
            out_rate,
            cfo: cfo_hz + raster,
            ph: 0.0,
            sigma: if snr_db < 99.0 {
                (sig * out_rate / 180e3 / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
            } else {
                0.0
            },
            rng: Rng::new(seed),
        }
    }
}

impl Generator for NbiotGen {
    fn mode(&self) -> ModeId {
        NBIOT
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let h = self.rs.half_len() as f64;
        let mut done = 0;
        while done < out.len() {
            if self.pos + h + 2.0 >= self.buf.len() as f64 {
                let keep = (self.pos - h - 2.0).floor();
                if keep > 0.0 {
                    let k = (keep as usize).min(self.buf.len());
                    self.buf.drain(..k);
                    self.pos -= k as f64;
                }
                let f = self.fg.next_frame();
                self.buf.extend(f);
                continue;
            }
            let fit =
                ((self.buf.len() as f64 - h - 2.0 - self.pos) / self.step).floor() as usize + 1;
            let m = (out.len() - done).min(fit);
            self.rs
                .run(&self.buf, self.pos, self.step, &mut out[done..done + m]);
            self.pos += self.step * m as f64;
            done += m;
        }
        let w = 2.0 * PI * self.cfo / self.out_rate;
        for o in out.iter_mut() {
            *o *= Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph = (self.ph + w) % (2.0 * PI);
            *o += self.rng.noise(self.sigma);
        }
    }
}
