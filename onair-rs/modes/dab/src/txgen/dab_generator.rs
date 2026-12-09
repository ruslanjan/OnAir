// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DabGenerator {
    pub fn new() -> Self {
        Self::with_services(default_services())
    }

    pub fn with_services(services: Vec<TxService>) -> Self {
        let mut subs = Vec::new();
        let mut start = 0;
        for svc in services {
            let Some(size) = eep_size(svc.bitrate, 0, 2) else {
                continue;
            };
            let prot = Protection {
                eep: true,
                option: 0,
                level: 2,
                uep_index: 0,
            };
            let Some(c) = sub_coding(size, prot) else {
                continue;
            };
            if start + size > CIF_CU {
                continue;
            }
            let (aac, mp2) = if svc.dab_plus {
                (Some(aacenc::AacEncoder::new(2)), None)
            } else {
                match mp2enc::Mp2Encoder::new(svc.bitrate, svc.tones.0, 0.8) {
                    Some(m) => (None, Some(m)),
                    None => continue,
                }
            };
            let pad = if svc.pad { pad_items() } else { Vec::new() };
            subs.push(Sub {
                svc,
                start,
                size,
                kept: c.kept,
                info_bits: c.info_bits,
                frames: VecDeque::new(),
                coded: VecDeque::new(),
                aac,
                mp2,
                sample: 0,
                pad,
                pad_pos: 0,
            });
            start += size;
        }
        let mut fill = vec![0u8; 511];
        scramble(&mut fill);
        DabGenerator {
            subs,
            fic_kept: kept_positions(&fic_blocks(), 3096).unwrap_or_default(),
            fft: FftPlanner::new().plan_fft_inverse(TU),
            carrier: freq_interleaver(),
            prs: phase_reference(),
            frame: 0,
            pending: Vec::new(),
            pos: 0,
            fill,
        }
    }

    pub(super) fn fig(typ: u8, body: &[u8]) -> Vec<u8> {
        let mut f = vec![(typ << 5) | body.len() as u8];
        f.extend_from_slice(body);
        f
    }

    pub(super) fn label(b: &mut Vec<u8>, l: &str) {
        for i in 0..16 {
            b.push(l.as_bytes().get(i).copied().unwrap_or(b' '));
        }
        b.extend_from_slice(&[0xFF, 0x00]);
    }

    pub(super) fn fibs(&self, m: u64) -> Vec<[u8; 32]> {
        let mut figs: Vec<(usize, Vec<u8>)> = Vec::new();
        let cif = (4 * m) % 5000;
        let mut b = vec![0x00];
        b.extend_from_slice(&EID.to_be_bytes());
        b.push((cif / 250) as u8);
        b.push((cif % 250) as u8);
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x01];
        for s in &self.subs {
            b.push((s.svc.sub_id << 2) | (s.start >> 8) as u8);
            b.push(s.start as u8);
            b.push(0x80 | (2 << 2) | (s.size >> 8) as u8); // long form, option A, level 3-A
            b.push(s.size as u8);
        }
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x02];
        for s in &self.subs {
            b.extend_from_slice(&s.svc.sid.to_be_bytes());
            b.push(0x01);
            b.push(if s.svc.dab_plus { 63 } else { 0 });
            b.push((s.svc.sub_id << 2) | 0x02);
        }
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x00];
        b.extend_from_slice(&EID.to_be_bytes());
        Self::label(&mut b, ENSEMBLE_LABEL);
        figs.push((1, Self::fig(1, &b)));
        for s in &self.subs {
            let mut b = vec![0x01];
            b.extend_from_slice(&s.svc.sid.to_be_bytes());
            Self::label(&mut b, s.svc.label);
            figs.push((1, Self::fig(1, &b)));
        }
        let mut fib: Vec<Vec<u8>> = vec![Vec::new(); 12];
        for (from, f) in figs {
            if let Some(x) = fib.iter_mut().skip(from).find(|x| x.len() + f.len() <= 30) {
                x.extend_from_slice(&f);
            }
        }
        fib.iter()
            .map(|x| {
                let mut o = [0u8; 32];
                o[..x.len()].copy_from_slice(x);
                if x.len() < 30 {
                    o[x.len()] = 0xFF;
                }
                let c = crc16(&o[..30]).to_be_bytes();
                o[30] = c[0];
                o[31] = c[1];
                o
            })
            .collect()
    }

    /// One transmission frame (196608 samples).
    pub fn next_frame(&mut self, out: &mut Vec<Complex32>) {
        let m = self.frame;
        self.frame += 1;
        let mut bits = vec![0u8; (SYMBOLS - 1) * 2 * CARRIERS];
        let fibs = self.fibs(m);
        for c in 0..4 {
            let mut fb = Vec::with_capacity(96);
            for f in &fibs[3 * c..3 * c + 3] {
                fb.extend_from_slice(f);
            }
            let mut b = bytes_to_bits(&fb);
            scramble(&mut b);
            let mother = conv_encode(&b);
            for (k, &p) in self.fic_kept.iter().enumerate() {
                bits[c * 2304 + k] = mother[p as usize];
            }
        }
        for c in 0..4 {
            let n = 4 * m + c as u64;
            let cif = &mut bits[FIC_BITS + c * CIF_BITS..FIC_BITS + (c + 1) * CIF_BITS];
            let rot = (37 * (n % 511)) as usize;
            for (i, v) in cif.iter_mut().enumerate() {
                *v = self.fill[(i + rot) % 511];
            }
            for s in self.subs.iter_mut() {
                s.code_next();
                let dst = &mut cif[s.start * CU_BITS..(s.start + s.size) * CU_BITS];
                for (i, d) in dst.iter_mut().enumerate() {
                    if let Some(f) = s.coded.get(DELAY[i & 15]) {
                        *d = f.get(i).copied().unwrap_or(0);
                    }
                }
            }
        }
        out.clear();
        out.resize(FRAME, Complex32::new(0.0, 0.0));
        let scale = 0.2 / (CARRIERS as f32).sqrt();
        let mut sym = self.prs.clone();
        let mut t = vec![Complex32::new(0.0, 0.0); TU];
        let r = std::f32::consts::FRAC_1_SQRT_2;
        for l in 0..SYMBOLS {
            if l > 0 {
                let p = &bits[(l - 1) * 2 * CARRIERS..l * 2 * CARRIERS];
                for n in 0..CARRIERS {
                    let b = bin_of(self.carrier[n]);
                    let q = Complex32::new(
                        r * (1.0 - 2.0 * p[n] as f32),
                        r * (1.0 - 2.0 * p[n + CARRIERS] as f32),
                    );
                    sym[b] *= q;
                }
            }
            t.copy_from_slice(&sym);
            self.fft.process(&mut t);
            let dst = &mut out[TNULL + l * TS..TNULL + (l + 1) * TS];
            for i in 0..TG {
                dst[i] = t[TU - TG + i] * scale;
            }
            for i in 0..TU {
                dst[TG + i] = t[i] * scale;
            }
        }
    }
}
