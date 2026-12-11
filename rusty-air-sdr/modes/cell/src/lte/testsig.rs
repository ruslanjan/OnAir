// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LTE test signal: eNodeB carriers with their broadcast channels (PSS / SSS, reference signals, PBCH, PCFICH, PDCCH
//! and PDSCH on SI-RNTI with SIB1, a P-RNTI DCI the receiver must ignore, other users' data), built from the same
//! tables the receiver reads, each resampled to the output rate with its offset, delay and level; a common carrier
//! offset, a sample-clock error and white noise at a stated SNR inside the first carrier. It uses the test network
//! code 001-01. Nothing is transmitted.

use super::LTE;
use super::asn::{Plmn, Sib1, sib1_encode};
use super::phy::{
    CFI_CODE, CellCfg, DciSi, Grid, MAX_RB, SI_RNTI, control, crc_mask, crs_seq, crs_shift,
    dci_build, nfft_for, ofdm_mod, pbch_res, pdsch_res, prbs, pss, qpsk, rb_to_bw_index, sss, tbs,
    txd_encode,
};
use crate::dsp::Resampler;
use crate::fec::{
    CRC16, CRC24A, append_crc, conv_encode, conv_rate_match, gold, turbo_encode, turbo_rate_match,
    turbo_size_for,
};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const ZERO: Complex32 = Complex32::new(0.0, 0.0);

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub cell: CellCfg,
    pub cfi: usize,
    pub sfn0: usize,
    /// The SIB1 message (BCCH-DL-SCH bits), sent in subframe 5 of even frames.
    pub sib1: Vec<u8>,
    /// MIB bits 14 - 23 as sent (spare / LTE-M).
    pub mib_tail: u32,
    pub paging_dci: bool,
    pub load: bool,
    pub seed: u64,
}

/// The SIB1 of the test cells: 001-01, TAC 0x1234, cell id `cell_id`, band 3.
pub fn test_sib1(cell_id: u32) -> Sib1 {
    Sib1 {
        plmns: vec![Plmn {
            mcc: 1,
            mnc: 1,
            mnc_digits: 2,
            reserved: false,
        }],
        tac: 0x1234,
        cell_id,
        barred: false,
        intra_freq_resel: true,
        csg: false,
        q_rx_lev_min_dbm: -124,
        p_max: Some(23),
        band: 3,
        sched: vec![(16, vec![3]), (32, vec![4, 5])],
        tdd: None,
        si_window_ms: 20,
        value_tag: 5,
    }
}

pub fn test_cell(pci: usize, n_rb: usize, ports: usize, cell_id: u32) -> GenCfg {
    GenCfg {
        cell: CellCfg {
            pci,
            n_rb,
            ports,
            phich_dur: 0,
            phich_res: 1,
        },
        cfi: if n_rb <= 10 { 2 } else { 1 },
        sfn0: 100,
        sib1: sib1_encode(&test_sib1(cell_id)),
        mib_tail: 0,
        paging_dci: true,
        load: true,
        seed: 3 + pci as u64,
    }
}

struct Dci {
    d: DciSi,
    rnti: u32,
    tb: Vec<u8>,
    cce: usize,
    l: usize,
}

pub fn pbch_block(c: &CellCfg, sfn: usize, mib_tail: u32) -> Vec<u8> {
    let mut mib = Vec::with_capacity(40);
    let mut put = |v: usize, n: usize| {
        for i in (0..n).rev() {
            mib.push(((v >> i) & 1) as u8);
        }
    };
    put(rb_to_bw_index(c.n_rb), 3);
    put(c.phich_dur, 1);
    put(c.phich_res, 2);
    put((sfn >> 2) & 0xFF, 8);
    put(mib_tail as usize & 0x3FF, 10);
    append_crc(&mut mib, CRC16, 16, crc_mask(c.ports));
    let mut e = conv_rate_match(&conv_encode(&mib), 1920);
    let cs = gold(c.pci as u32, 1920);
    for (x, s) in e.iter_mut().zip(cs) {
        *x ^= s;
    }
    e
}

fn modbits(b: &[u8]) -> Vec<Complex32> {
    b.chunks_exact(2).map(|p| qpsk(p[0], p[1])).collect()
}

fn map_txd(port: &mut [Grid], ports: usize, d: &[Complex32], res: &[(usize, usize)]) {
    let y = txd_encode(d, ports);
    for (p, yp) in y.iter().enumerate() {
        for (&(l, k), &v) in res.iter().zip(yp) {
            port[p].set(l, k, v);
        }
    }
}

fn subframe(g: &GenCfg, rng: &mut Rng, sfn: usize, sf: usize, dcis: &[Dci]) -> Vec<Grid> {
    let c = &g.cell;
    let nsc = 12 * c.n_rb;
    let mut port: Vec<Grid> = (0..c.ports).map(|_| Grid::new(nsc)).collect();
    let kc = 6 * c.n_rb - 31;
    if sf == 0 || sf == 5 {
        let p = pss(c.pci % 3);
        let s = sss(c.pci / 3, c.pci % 3, sf);
        for n in 0..62 {
            port[0].set(6, kc + n, p[n]);
            port[0].set(5, kc + n, Complex32::new(s[n], 0.0));
        }
    }
    for p in 0..c.ports {
        for lsf in 0..14 {
            let Some(sh) = crs_shift(c.pci, lsf, p) else {
                continue;
            };
            let r = crs_seq(c.pci, 2 * sf + lsf / 7, lsf % 7);
            for k in (sh..nsc).step_by(6) {
                port[p].set(lsf, k, r[k / 6 + MAX_RB - c.n_rb]);
            }
        }
    }
    if sf == 0 {
        let blk = pbch_block(c, sfn, g.mib_tail);
        let seg = sfn % 4;
        map_txd(
            &mut port,
            c.ports,
            &modbits(&blk[seg * 480..seg * 480 + 480]),
            &pbch_res(c.pci, c.n_rb),
        );
    }
    let ctl = control(c, g.cfi);
    {
        let cs = gold(
            ((sf as u32 + 1) * (2 * c.pci as u32 + 1) * 512) + c.pci as u32,
            32,
        );
        let b: Vec<u8> = CFI_CODE[g.cfi - 1]
            .iter()
            .zip(&cs)
            .map(|(a, s)| a ^ s)
            .collect();
        let res: Vec<(usize, usize)> = ctl
            .pcfich
            .iter()
            .flat_map(|rg| rg.k.iter().map(move |&k| (rg.l, k)))
            .collect();
        map_txd(&mut port, c.ports, &modbits(&b), &res);
    }
    let m = ctl.pdcch_quad.len();
    let mut bits: Vec<i8> = vec![-1; m * 8];
    for x in dcis {
        let mut p = dci_build(&x.d, c.n_rb);
        append_crc(&mut p, CRC16, 16, x.rnti);
        let e = conv_rate_match(&conv_encode(&p), 72 * x.l);
        for (i, &b) in e.iter().enumerate() {
            if let Some(v) = bits.get_mut(72 * x.cce + i) {
                *v = b as i8;
            }
        }
    }
    let cs = gold(sf as u32 * 512 + c.pci as u32, m * 8);
    for (q, rg) in ctl.pdcch_quad.iter().enumerate() {
        if bits[8 * q] < 0 {
            continue;
        }
        let dq: Vec<Complex32> = (0..4)
            .map(|i| {
                let j = 8 * q + 2 * i;
                qpsk(bits[j] as u8 ^ cs[j], bits[j + 1] as u8 ^ cs[j + 1])
            })
            .collect();
        let res: Vec<(usize, usize)> = rg.k.iter().map(|&k| (rg.l, k)).collect();
        map_txd(&mut port, c.ports, &dq, &res);
    }
    let mut used = vec![false; c.n_rb];
    for x in dcis {
        let (p0, p1) = prbs(&x.d, c.n_rb);
        for &v in p0.iter().chain(&p1) {
            used[v] = true;
        }
        let res = pdsch_res(c, sf, g.cfi, &p0, &p1);
        let mut tb = x.tb.clone();
        append_crc(&mut tb, CRC24A, 24, 0);
        let k = turbo_size_for(tb.len());
        let f = k - tb.len();
        let mut cb = vec![0u8; f];
        cb.extend_from_slice(&tb);
        let nl = if c.ports > 1 { 2 } else { 1 };
        let e_len = (nl * 2) * (res.len() * 2 / (nl * 2));
        let mut e = turbo_rate_match(&turbo_encode(&cb), k, f, e_len, x.d.rv);
        let cs = gold((x.rnti << 14) + ((sf as u32) << 9) + c.pci as u32, e.len());
        for (b, s) in e.iter_mut().zip(cs) {
            *b ^= s;
        }
        map_txd(&mut port, c.ports, &modbits(&e), &res);
    }
    if g.load {
        let free: Vec<usize> = (0..c.n_rb).filter(|&v| !used[v]).collect();
        let res = pdsch_res(c, sf, g.cfi, &free, &free);
        let d: Vec<Complex32> = (0..res.len())
            .map(|_| {
                let b = rng.next_u32();
                qpsk((b & 1) as u8, ((b >> 1) & 1) as u8)
            })
            .collect();
        map_txd(&mut port, c.ports, &d, &res);
    }
    port
}

/// One radio frame (10 subframes) at 15 kHz x nfft, the ports summed, rms about 0.2.
pub fn frame(g: &GenCfg, rng: &mut Rng, sfn: usize) -> Vec<Complex32> {
    let c = &g.cell;
    let nfft = nfft_for(c.n_rb);
    let mut out = vec![ZERO; 150 * nfft];
    let scale = 0.2 / ((12 * c.n_rb) as f32).sqrt();
    let ctl = control(c, g.cfi);
    for sf in 0..10 {
        let mut dcis = Vec::new();
        let mut cce = 0;
        if sf == 5 && sfn.is_multiple_of(2) && !g.sib1.is_empty() {
            let need = g.sib1.len();
            if let Some((i, col)) = (0..27)
                .flat_map(|i| [(i, 2), (i, 3)])
                .find(|&(i, cc)| tbs(i, cc) >= need)
            {
                let t = tbs(i, col);
                let per_prb = [128, 116, 104][c.ports / 2] * 2;
                let l = ((t + 24) * 3 / per_prb + 1).max(2).min(c.n_rb.min(16));
                let k = (sfn / 2) % 4;
                let mut tb = g.sib1.clone();
                tb.resize(t, 0);
                dcis.push(Dci {
                    d: DciSi {
                        rb_start: c.n_rb.saturating_sub(l + 1),
                        l_crb: l,
                        mcs: i,
                        rv: (3 * k).div_ceil(2) % 4,
                        n_prb_1a: col,
                        tbs: t,
                        ..DciSi::default()
                    },
                    rnti: SI_RNTI,
                    tb,
                    cce,
                    l: 4,
                });
                cce += 4;
            }
        }
        if g.paging_dci && sf == 9 {
            let t = tbs(2, 2);
            dcis.push(Dci {
                d: DciSi {
                    rb_start: 1,
                    l_crb: 3,
                    mcs: 2,
                    n_prb_1a: 2,
                    tbs: t,
                    ..DciSi::default()
                },
                rnti: 0xFFFE,
                tb: (0..t).map(|_| (rng.next_u32() & 1) as u8).collect(),
                cce,
                l: 4,
            });
        }
        dcis.retain(|d| d.cce + d.l <= ctl.n_cce);
        let ports = subframe(g, rng, sfn, sf, &dcis);
        // the ports reach the receiver through one flat channel each: port 1 at another phase and level
        let mut tx = Vec::with_capacity(15 * nfft);
        if ports.len() == 1 {
            ofdm_mod(&ports[0], c.n_rb, nfft, &mut tx);
        } else {
            let gains = [
                Complex32::new(1.0, 0.0),
                Complex32::from_polar(0.8, 0.6),
                Complex32::from_polar(0.7, 2.0),
                Complex32::from_polar(0.9, -1.1),
            ];
            let mut mix = Grid::new(12 * c.n_rb);
            for (p, g) in ports.iter().zip(gains) {
                for (a, b) in mix.v.iter_mut().zip(&p.v) {
                    *a += b * g;
                }
            }
            ofdm_mod(&mix, c.n_rb, nfft, &mut tx);
        }
        for (o, v) in out[sf * 15 * nfft..].iter_mut().zip(tx) {
            *o = v * scale;
        }
    }
    out
}

/// One carrier of a test signal: its set-up, offset from the channel centre, delay and level.
#[derive(Clone, Debug)]
pub struct Placed {
    pub cfg: GenCfg,
    pub off_hz: f64,
    pub delay_sec: f64,
    pub gain_db: f64,
}

/// The default scene: a 10 MHz cell with 2 ports (PCI 101) and, 2.3 ms later and 6 dB weaker, a 5 MHz cell with
/// 4 ports (PCI 302) on the same centre.
pub fn default_scene() -> Vec<Placed> {
    vec![
        Placed {
            cfg: test_cell(101, 50, 2, 0x1A2B301),
            off_hz: 0.0,
            delay_sec: 0.0,
            gain_db: 0.0,
        },
        Placed {
            cfg: test_cell(302, 25, 4, 0x1A2B402),
            off_hz: 0.0,
            delay_sec: 0.0023,
            gain_db: -6.0,
        },
    ]
}

struct Src {
    cfg: GenCfg,
    off: f64,
    amp: f32,
    step: f64,
    pos: f64,
    ph: f64,
    sfn: usize,
    rs: Resampler,
    rng: Rng,
    buf: Vec<Complex32>,
}

pub struct LteGen {
    src: Vec<Src>,
    out_rate: f64,
    cfo: f64,
    sigma: f64,
    rng: Rng,
    tmp: Vec<Complex32>,
}

impl LteGen {
    /// `snr_db` inside the first carrier (>= 99: none); `cfo_hz` common; `clock_ppm` the sample clock error.
    pub fn new(
        cells: Vec<Placed>,
        out_rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> LteGen {
        let bw = cells
            .first()
            .map_or(1e6, |p| 12.0 * p.cfg.cell.n_rb as f64 * 15e3);
        let src: Vec<Src> = cells
            .into_iter()
            .map(|p| {
                let native = 15e3 * nfft_for(p.cfg.cell.n_rb) as f64;
                let cut = (0.5 * out_rate / native).min(0.5) * 0.97;
                Src {
                    off: p.off_hz,
                    amp: 10f64.powf(p.gain_db / 20.0) as f32,
                    step: native / out_rate * (1.0 + clock_ppm * 1e-6),
                    pos: -p.delay_sec * native,
                    ph: 0.0,
                    sfn: p.cfg.sfn0,
                    rs: Resampler::new(cut, 0),
                    rng: Rng::new(p.cfg.seed),
                    buf: Vec::new(),
                    cfg: p.cfg,
                }
            })
            .collect();
        let sigma = if snr_db < 99.0 {
            (0.04 * out_rate / bw / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
        } else {
            0.0
        };
        LteGen {
            src,
            out_rate,
            cfo: cfo_hz,
            sigma,
            rng: Rng::new(seed),
            tmp: Vec::new(),
        }
    }
}

impl Generator for LteGen {
    fn mode(&self) -> ModeId {
        LTE
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        out.fill(ZERO);
        self.tmp.resize(n, ZERO);
        for s in &mut self.src {
            let h = s.rs.half_len() as f64;
            let mut done = 0;
            while done < n {
                if s.pos + h + 2.0 >= s.buf.len() as f64 {
                    let keep = (s.pos - h - 2.0).floor();
                    if keep > 0.0 {
                        let k = (keep as usize).min(s.buf.len());
                        s.buf.drain(..k);
                        s.pos -= k as f64;
                    }
                    let f = frame(&s.cfg, &mut s.rng, s.sfn);
                    s.buf.extend(f);
                    s.sfn = (s.sfn + 1) & 1023;
                    continue;
                }
                let fit = ((s.buf.len() as f64 - h - 2.0 - s.pos) / s.step).floor() as usize + 1;
                let m = (n - done).min(fit);
                let o = &mut self.tmp[done..done + m];
                if s.step == 1.0 && s.pos >= 0.0 && s.pos.fract() == 0.0 {
                    let p = s.pos as usize;
                    o.copy_from_slice(&s.buf[p..p + m]);
                } else {
                    s.rs.run(&s.buf, s.pos, s.step, o);
                }
                s.pos += s.step * m as f64;
                done += m;
            }
            let w = 2.0 * PI * (s.off + self.cfo) / self.out_rate;
            for (i0, chunk) in self.tmp.chunks(4096).enumerate() {
                let (mut rr, mut ri) = (s.ph.cos(), s.ph.sin());
                let (sr, si) = (w.cos(), w.sin());
                for (k, v) in chunk.iter().enumerate() {
                    out[i0 * 4096 + k] += v * Complex32::new(rr as f32, ri as f32) * s.amp;
                    let nr = rr * sr - ri * si;
                    ri = rr * si + ri * sr;
                    rr = nr;
                }
                s.ph = (s.ph + w * chunk.len() as f64) % (2.0 * PI);
            }
        }
        if self.sigma > 0.0 {
            self.rng.add_noise(out, self.sigma);
        }
    }
}
