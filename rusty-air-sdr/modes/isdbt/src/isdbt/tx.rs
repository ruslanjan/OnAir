// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T / ISDB-TSB transmitter (port of `core/src/isdbt/isdbt_gen.cpp`): transport packets per layer in,
//! baseband at the IFFT rate out. ARIB STD-B31 chapter 3: Reed-Solomon, energy dispersal per frame, byte delay
//! adjustment and interleaving, convolutional coding, bit interleaving and its delay adjustment, mapping
//! (DQPSK, QPSK, 16-QAM, 64-QAM), time interleaving with its delay adjustment, frequency interleaving, pilots,
//! TMCC and AC, IFFT with the guard interval.

use super::core::*;
use super::fec::{ConvInterleaver, InnerEncoder, Prbs, RS};
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Fills one 188-byte packet for a layer (0..2).
pub type PacketSource = Box<dyn FnMut(usize, &mut [u8; 188]) + Send>;

/// Packets with a counter and a pseudo-random payload, PID 0x100 + layer: the receiver can check them exactly.
pub fn counting_source(seed: u32) -> PacketSource {
    let mut n = [0u32; 3];
    Box::new(move |layer, pkt| {
        let l = layer.min(2);
        let c = n[l];
        n[l] = n[l].wrapping_add(1);
        counting_packet(l, c, seed, pkt);
    })
}

/// The packet `c` of layer `l` of [`counting_source`].
pub fn counting_packet(l: usize, c: u32, seed: u32, pkt: &mut [u8; 188]) {
    let pid = 0x100 + l as u32;
    pkt[0] = 0x47;
    pkt[1] = (pid >> 8) as u8;
    pkt[2] = pid as u8;
    pkt[3] = 0x10 | (c & 15) as u8;
    pkt[4..8].copy_from_slice(&c.to_be_bytes());
    let mut x = c
        .wrapping_mul(2654435761)
        .wrapping_add(seed)
        .wrapping_add(l as u32 * 97);
    for b in pkt[8..].iter_mut() {
        x = x.wrapping_mul(1664525).wrapping_add(1013904223);
        *b = (x >> 24) as u8;
    }
}

/// (layer, counter) of a packet of [`counting_source`].
pub fn check_counting_packet(pkt: &[u8]) -> Option<(usize, u32)> {
    if pkt.len() < 188 || pkt[0] != 0x47 {
        return None;
    }
    let pid = (((pkt[1] & 0x1F) as u32) << 8) | pkt[2] as u32;
    if !(0x100..=0x102).contains(&pid) {
        return None;
    }
    Some((
        (pid - 0x100) as usize,
        u32::from_be_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]),
    ))
}

/// A null packet.
pub fn null_packet(pkt: &mut [u8; 188]) {
    pkt.fill(0xFF);
    pkt[0] = 0x47;
    pkt[1] = 0x1F;
    pkt[2] = 0xFF;
    pkt[3] = 0x10;
}

const BRANCH_DELAY: [[usize; 6]; 4] = [
    [0, 120, 0, 0, 0, 0],
    [0, 120, 0, 0, 0, 0],
    [0, 40, 80, 120, 0, 0],
    [0, 24, 48, 72, 96, 120],
];

/// The receive side's bit branch delays (the sum with the transmitter's is 120 cells everywhere).
pub fn branch_delay(modulation: u8, branch: usize) -> usize {
    BRANCH_DELAY[(modulation & 3) as usize][branch.min(5)]
}

/// A delay line over blocks: `x` comes out `h.len()` positions later.
fn delay_in_place<T: Copy>(x: &mut [T], h: &mut Vec<T>) {
    let d = h.len();
    if d == 0 {
        return;
    }
    let mut all = Vec::with_capacity(d + x.len());
    all.extend_from_slice(h);
    all.extend_from_slice(x);
    let n = x.len();
    x.copy_from_slice(&all[..n]);
    h.clear();
    h.extend_from_slice(&all[n..]);
}

struct LayerTx {
    cfg: Layer,
    nc: usize,
    packets: usize,
    ci: ConvInterleaver,
    enc: InnerEncoder,
    ring: Vec<Vec<u8>>,
    dq: Vec<Complex32>,
    byte_delay: Vec<u8>,
    bit_delay: Vec<u8>,
    sym_delay: Vec<Complex32>,
    prbs: Vec<u8>,
    lut: Vec<Complex32>,
}

impl LayerTx {
    fn new(mode: u8, l: Layer, two_symbols: bool) -> Self {
        let m = bits_per_cell(l.modulation);
        let nc = data_per_segment(mode) * l.segments as usize;
        let packets = packets_per_frame(mode, &l);
        let n = packets * 204;
        let mut prbs = vec![0u8; n];
        let mut g = Prbs::default();
        g.reset();
        for (j, v) in prbs.iter_mut().enumerate() {
            let x = g.byte();
            if j % 204 != 203 {
                *v = x;
            }
        }
        LayerTx {
            cfg: l,
            nc,
            packets,
            ci: ConvInterleaver::new(false),
            enc: InnerEncoder::new(l.rate),
            ring: (0..m)
                .map(|r| vec![0u8; BRANCH_DELAY[l.modulation as usize][r]])
                .collect(),
            dq: vec![Complex32::new(1.0, 0.0); nc],
            byte_delay: vec![0; packets.saturating_sub(11) * 204],
            bit_delay: vec![
                0;
                ((if two_symbols { 2 } else { SYMBOLS_PER_FRAME }) * nc)
                    .saturating_sub(120)
                    * m
            ],
            sym_delay: vec![Complex32::new(0.0, 0.0); time_interleave_adjust(mode, l.ti) * nc],
            prbs,
            lut: (0..(1u32 << m))
                .map(|i| map_label(l.modulation, i))
                .collect(),
        }
    }

    /// `pk`: packets * 188 bytes; the cells of the frame (204 * nc) out.
    fn encode_frame(&mut self, pk: &[u8], cells: &mut Vec<Complex32>) {
        let k = self.packets;
        let n = k * 204;
        let mut rs = vec![0u8; n + 1];
        for i in 0..k {
            RS.encode(&pk[i * 188..i * 188 + 188], &mut rs[i * 204..i * 204 + 204]);
        }
        rs[n] = 0x47;
        // the frame starts at the byte after the first synchronisation byte
        let s = &mut rs[1..];
        for (b, p) in s.iter_mut().zip(self.prbs.iter()) {
            *b ^= *p;
        }
        delay_in_place(s, &mut self.byte_delay);
        let mut bits = Vec::with_capacity(n * 8);
        for b in s.iter() {
            let v = self.ci.push(*b);
            for j in 0..8 {
                bits.push((v >> (7 - j)) & 1);
            }
        }
        let mut coded = Vec::with_capacity(n * 16);
        self.enc.set_phase(0);
        self.enc.encode(&bits, &mut coded);
        let m = bits_per_cell(self.cfg.modulation);
        let total = SYMBOLS_PER_FRAME * self.nc;
        cells.clear();
        if coded.len() != total * m {
            cells.resize(total, Complex32::new(0.0, 0.0));
            return;
        }
        delay_in_place(&mut coded, &mut self.bit_delay);
        for r in 0..m {
            if self.ring[r].is_empty() {
                continue;
            }
            let mut col: Vec<u8> = (0..total).map(|i| coded[i * m + r]).collect();
            delay_in_place(&mut col, &mut self.ring[r]);
            for i in 0..total {
                coded[i * m + r] = col[i];
            }
        }
        if self.cfg.modulation == DQPSK {
            let p4 = std::f32::consts::FRAC_PI_4;
            let theta = [p4, -p4, 3.0 * p4, -3.0 * p4];
            let rot: Vec<Complex32> = theta
                .iter()
                .map(|&t| Complex32::from_polar(1.0, t))
                .collect();
            for k in 0..total {
                let idx = (coded[k * m] * 2 + coded[k * m + 1]) as usize;
                let st = &mut self.dq[k % self.nc];
                *st *= rot[idx];
                let mag = st.norm();
                if mag > 0.0 {
                    *st /= mag;
                }
                cells.push(*st);
            }
        } else {
            for k in 0..total {
                let mut label = 0usize;
                for r in 0..m {
                    label = (label << 1) | coded[k * m + r] as usize;
                }
                cells.push(self.lut[label]);
            }
        }
        delay_in_place(cells, &mut self.sym_delay);
    }
}

#[derive(Clone, Copy)]
struct Ctrl {
    idx: usize,
    tmcc: bool,
}

#[derive(Default)]
struct SegPlan {
    used: bool,
    layer: usize,
    local: usize,
    src: Vec<usize>,
    w: Vec<u8>,
    tmpl: [Vec<Complex32>; 4],
    data_idx: [Vec<usize>; 4],
    ctrl: [Vec<Ctrl>; 4],
}

/// The transmitter.
pub struct Generator {
    p: Params,
    n: usize,
    g: usize,
    k: usize,
    seg: [SegmentInfo; SEGMENTS],
    src: PacketSource,
    tx: Vec<Option<LayerTx>>,
    fifo: Vec<Vec<Complex32>>,
    fifo_pos: Vec<usize>,
    chain: Vec<u8>,
    ifft: Arc<dyn Fft<f32>>,
    plan: Vec<SegPlan>,
    kmap: Vec<usize>,
    frames: u64,
    pub tmcc: Tmcc,
}

impl Generator {
    /// None when the parameters are not valid.
    pub fn new(p: Params, src: PacketSource) -> Option<Generator> {
        p.check().ok()?;
        let seg = segment_layout(&p)?;
        let mode = p.mode;
        let dec = tsb_decimation(p.tsb);
        let n = fft_n(mode) / dec;
        let g = guard_samples(mode, p.guard) / dec;
        let k = total_carriers(mode);
        let dps = data_per_segment(mode);
        let cps = carriers_per_segment(mode);
        let tx = (0..3)
            .map(|i| {
                p.layer[i]
                    .used()
                    .then(|| LayerTx::new(mode, p.layer[i], p.bit_delay_two_symbols))
            })
            .collect();
        let mut fifo = vec![Vec::new(); SEGMENTS * dps];
        let mut max_i = 0;
        for s in 0..SEGMENTS {
            let Some(li) = seg[s].layer else { continue };
            let ii = interleaving_length(mode, p.layer[li].ti);
            max_i = max_i.max(ii);
            for i in 0..dps {
                fifo[s * dps + i] = vec![Complex32::new(0.0, 0.0); ii * ((i * 5) % 96)];
            }
        }
        let rand: &[u16] = match mode {
            1 => &super::tables::RANDOMIZING1,
            2 => &super::tables::RANDOMIZING2,
            _ => &super::tables::RANDOMIZING3,
        };
        let mut plan: Vec<SegPlan> = (0..SEGMENTS).map(|_| SegPlan::default()).collect();
        let mut first_seg = [0usize; 3];
        for s in (0..SEGMENTS).rev() {
            if let Some(li) = seg[s].layer {
                first_seg[li] = s;
            }
        }
        for grp in 0..3 {
            let members: Vec<usize> = (0..SEGMENTS)
                .filter(|&s| seg[s].layer.is_some() && seg[s].group == grp)
                .collect();
            let nm = members.len();
            for (kk, &ms) in members.iter().enumerate() {
                let mut srcv = vec![0usize; dps];
                for i in 0..dps {
                    let j = (i + kk) % dps;
                    let flat = if grp == 0 {
                        ms * dps + j
                    } else {
                        let q = j * nm + kk;
                        members[q / dps] * dps + q % dps
                    };
                    srcv[rand[i] as usize] = flat;
                }
                plan[ms].src = srcv;
            }
        }
        let mut roles = vec![0u8; cps];
        for s in 0..SEGMENTS {
            let Some(li) = seg[s].layer else { continue };
            let sp = &mut plan[s];
            sp.used = true;
            sp.layer = li;
            sp.local = s - first_seg[li];
            sp.w = prbs_w(mode, s).to_vec();
            for ph in 0..4 {
                segment_roles(mode, s, seg[s].diff, ph, &mut roles);
                sp.tmpl[ph] = vec![Complex32::new(0.0, 0.0); cps];
                for i in 0..cps {
                    match roles[i] {
                        ROLE_DATA => sp.data_idx[ph].push(i),
                        ROLE_SP | ROLE_CP => {
                            sp.tmpl[ph][i] = Complex32::new(pilot_value(sp.w[i]), 0.0)
                        }
                        r => sp.ctrl[ph].push(Ctrl {
                            idx: i,
                            tmcc: r == ROLE_TMCC,
                        }),
                    }
                }
            }
        }
        let kc = center_carrier(mode) as i64;
        let kmap = (0..k)
            .map(|c| (c as i64 - kc).rem_euclid(n as i64) as usize)
            .collect();
        let mut g0 = Generator {
            p,
            n,
            g,
            k,
            seg,
            src,
            tx,
            fifo_pos: vec![0; fifo.len()],
            fifo,
            chain: vec![0; k],
            ifft: FftPlanner::new().plan_fft_inverse(n),
            plan,
            kmap,
            frames: 0,
            tmcc: tmcc_from_params(&p),
        };
        let adj = (0..3)
            .filter(|&i| p.layer[i].used())
            .map(|i| time_interleave_adjust(mode, p.layer[i].ti))
            .max()
            .unwrap_or(0);
        let warm = (95 * max_i + adj + 2 * 204) / SYMBOLS_PER_FRAME + 4;
        for _ in 0..warm {
            g0.produce(None);
        }
        g0.frames = 0;
        Some(g0)
    }

    pub fn params(&self) -> &Params {
        &self.p
    }
    pub fn symbol_samples(&self) -> usize {
        self.n + self.g
    }
    pub fn frame_samples(&self) -> usize {
        self.symbol_samples() * SYMBOLS_PER_FRAME
    }
    /// The IFFT rate.
    pub fn sample_rate(&self) -> f64 {
        sample_rate_for(self.p.bw_mhz) / tsb_decimation(self.p.tsb) as f64
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }

    /// One frame (204 symbols with guard), unit mean power, appended to `out`.
    pub fn next_frame(&mut self, out: &mut Vec<Complex32>) {
        self.produce(Some(out));
    }

    fn produce(&mut self, mut out: Option<&mut Vec<Complex32>>) {
        let mode = self.p.mode;
        let dps = data_per_segment(mode);
        let cps = carriers_per_segment(mode);
        let mut cells: [Vec<Complex32>; 3] = Default::default();
        for li in 0..3 {
            let Some(tx) = self.tx[li].as_mut() else {
                continue;
            };
            let mut pk = vec![0u8; tx.packets * 188];
            let mut one = [0u8; 188];
            for i in 0..tx.packets {
                (self.src)(li, &mut one);
                pk[i * 188..i * 188 + 188].copy_from_slice(&one);
            }
            tx.encode_frame(&pk, &mut cells[li]);
        }
        let even = self.frames.is_multiple_of(2);
        let info = tmcc_pack(&self.tmcc);
        let tb_diff = tmcc_frame_bits(&info, even, true);
        let tb_sync = tmcc_frame_bits(&info, even, false);
        let k_edge = edge_carrier(mode, self.p.tsb);
        let k_first = first_position(self.p.tsb) * cps;
        let scale = 1.0 / (((k_edge - k_first + 1) as f32) * 1.04).sqrt();
        let mut time_inter = vec![Complex32::new(0.0, 0.0); SEGMENTS * dps];
        let mut car = vec![Complex32::new(0.0, 0.0); self.k];
        let mut x = vec![Complex32::new(0.0, 0.0); self.n];
        let mut scratch = vec![Complex32::new(0.0, 0.0); self.ifft.get_inplace_scratch_len()];
        for sym in 0..SYMBOLS_PER_FRAME {
            // time interleaving
            for s in 0..SEGMENTS {
                let sp = &self.plan[s];
                if !sp.used {
                    continue;
                }
                let nc = self.tx[sp.layer].as_ref().map_or(0, |t| t.nc);
                let base = sym * nc + sp.local * dps;
                for i in 0..dps {
                    let v = cells[sp.layer].get(base + i).copied().unwrap_or_default();
                    let f = &mut self.fifo[s * dps + i];
                    let o = &mut time_inter[s * dps + i];
                    if f.is_empty() {
                        *o = v;
                        continue;
                    }
                    let pos = &mut self.fifo_pos[s * dps + i];
                    *o = f[*pos];
                    f[*pos] = v;
                    *pos += 1;
                    if *pos == f.len() {
                        *pos = 0;
                    }
                }
            }
            // frequency interleaving and the frame structure
            car.fill(Complex32::new(0.0, 0.0));
            for pos in 0..SEGMENTS {
                let s = SEGMENT_AT_POSITION[pos];
                let sp = &self.plan[s];
                if !sp.used {
                    continue;
                }
                let diff = self.seg[s].diff;
                let ph = if diff { 0 } else { sym % 4 };
                let c0 = &mut car[pos * cps..pos * cps + cps];
                c0.copy_from_slice(&sp.tmpl[ph]);
                for (q, &di) in sp.data_idx[ph].iter().enumerate() {
                    c0[di] = time_inter[sp.src[q]];
                }
                let tb = if diff { &tb_diff } else { &tb_sync };
                for cc in &sp.ctrl[ph] {
                    let c = &mut self.chain[pos * cps + cc.idx];
                    if sym == 0 {
                        *c = sp.w[cc.idx];
                    } else {
                        *c ^= if cc.tmcc { tb[sym] } else { 1 };
                    }
                    c0[cc.idx] = Complex32::new(if *c != 0 { -PILOT_AMP } else { PILOT_AMP }, 0.0);
                }
            }
            car[k_edge] = Complex32::new(edge_carrier_value(mode, self.p.tsb), 0.0);
            if let Some(o) = out.as_deref_mut() {
                x.fill(Complex32::new(0.0, 0.0));
                for kk in k_first..=k_edge {
                    x[self.kmap[kk]] = car[kk];
                }
                self.ifft.process_with_scratch(&mut x, &mut scratch);
                let start = o.len();
                o.resize(start + self.g + self.n, Complex32::new(0.0, 0.0));
                let d = &mut o[start..];
                for i in 0..self.n {
                    d[self.g + i] = x[i] * scale;
                }
                for i in 0..self.g {
                    d[i] = d[self.n + i];
                }
            }
        }
        self.frames += 1;
    }
}
