// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoding of a burst at a found peak: header, channel estimate, pilots and blocks.

use super::*;

impl BurstRx {
    pub(super) fn decode_at_peak(&mut self) -> Option<RxBurst> {
        let step = SPS as f64;
        let pos0 = self.peak as f64 + self.frac;
        let kn = PRE_SYMS + HDR_SYMS;
        let kc = (kn / 2) as f64;
        let wh = self.wh;
        let at = |s: &Self, k: usize| -> Cd {
            c64(s.sym_at(pos0 + step * k as f64))
                * Cd::from_polar(1.0, -wh * (k as f64 - ZC_LEN as f64))
        };
        let r: Vec<Cd> = (0..kn).map(|k| at(self, k)).collect();
        let pre: Vec<Cd> = frame::preamble().iter().map(|&v| c64(v)).collect();
        let (mut s1, mut s2) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
        for k in 0..ZC_LEN {
            s1 += r[k] * pre[k].conj();
        }
        for k in ZC_LEN..PRE_SYMS {
            s2 += r[k] * pre[k].conj();
        }
        let omega0 = (s2 * s1.conj()).arg() / ZC_LEN as f64;
        let d_om = 2.0 * PI * 10.0 / SYM_RATE;
        let mut hdr = None;
        let mut omega = omega0;
        for t in [0, 1, -1, 2, -2, 3, -3] {
            let om = omega0 + f64::from(t) * d_om;
            let mut acc = Cd::new(0.0, 0.0);
            for k in 0..PRE_SYMS {
                acc += r[k] * pre[k].conj() * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64));
            }
            let a = acc.norm() / PRE_SYMS as f64;
            if a.is_nan() || a < 1e-9 {
                continue;
            }
            let ph = acc.arg();
            let mut nv = 0.0;
            for k in 0..PRE_SYMS {
                let y = r[k] * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64) - ph);
                nv += (y - pre[k] * a).norm_sqr();
            }
            nv /= PRE_SYMS as f64;
            let n0 = (nv / (a * a)).max(1e-3);
            let mut comb = vec![0f32; HDR_CODED];
            for i in 0..HDR_SYMS {
                let k = PRE_SYMS + i;
                let y = r[k] * Cd::from_polar(1.0, -om * (k as f64 - ZC_LEN as f64) - ph);
                comb[i % HDR_CODED] += (4.0 * (y.re / a) / n0) as f32;
            }
            let bits = kris::viterbi(0, &comb, true);
            if bits.len() < HDR_INFO {
                continue;
            }
            if let Some(h) = frame::parse_header_bits(&bits)
                && frame::header_plausible(&h)
            {
                hdr = Some(h);
                omega = om;
                break;
            }
        }
        let Some(hdr) = hdr else {
            self.stats.header_fail += 1;
            self.have_peak = false;
            self.scan = self.peak + 10;
            return None;
        };
        let p = frame::profile(hdr.profile)?;
        let nb = hdr.blocks;
        let spb = p.symbols_per_block();
        let ptot = p.payload_symbols(nb);
        let last_pos = pos0 + step * (kn + ptot + 2) as f64;
        self.need_mf = last_pos as usize + 4;
        if self.mf.len() < self.need_mf {
            return None; // wait for the payload; the header work is repeated then
        }
        self.stats.header_ok += 1;
        let mut known = pre.clone();
        known.extend(frame::header_symbols(&hdr).iter().map(|&v| c64(v)));
        let power = |om: f64| -> f64 {
            let mut acc = Cd::new(0.0, 0.0);
            let mut ph = Cd::new(1.0, 0.0);
            let rot = Cd::from_polar(1.0, -om);
            for k in 0..kn {
                acc += r[k] * known[k].conj() * ph;
                ph *= rot;
            }
            acc.norm_sqr()
        };
        {
            let d_step = 2.0 * PI / SYM_RATE;
            const J: i32 = 24;
            let pw: Vec<f64> = (-J..=J)
                .map(|j| power(omega + f64::from(j) * d_step))
                .collect();
            let mut bj = 0i32;
            for j in -J..=J {
                if pw[(j + J) as usize] > pw[(bj + J) as usize] {
                    bj = j;
                }
            }
            let mut off = 0.0;
            if bj > -J && bj < J {
                let (ym, y0, yp) = (
                    pw[(bj - 1 + J) as usize],
                    pw[(bj + J) as usize],
                    pw[(bj + 1 + J) as usize],
                );
                let d = ym - 2.0 * y0 + yp;
                if d < 0.0 {
                    off = (0.5 * (ym - yp) / d).clamp(-0.5, 0.5);
                }
            }
            omega += (f64::from(bj) + off) * d_step;
        }
        let mut a = Cd::new(0.0, 0.0);
        for k in 0..kn {
            a += r[k] * known[k].conj() * Cd::from_polar(1.0, -omega * (k as f64 - kc));
        }
        a /= kn as f64;
        let mut nv = 0.0;
        for k in 0..kn {
            let y = r[k] * Cd::from_polar(1.0, -omega * (k as f64 - kc));
            nv += (y - a * known[k]).norm_sqr();
        }
        nv /= kn as f64;
        let a2 = a.norm_sqr().max(1e-12);
        let snr = 10.0 * (a2 / nv.max(1e-12)).log10();
        let n0 = (nv / a2).max(2e-4);
        let rp: Vec<Cd> = (0..ptot)
            .map(|i| {
                let k = kn + i;
                at(self, k) * Cd::from_polar(1.0, -omega * (k as f64 - kc)) / a
            })
            .collect();
        // pilots: global residual frequency, then a sliding mean for phase and gain
        let np = (ptot + 1) / PILOT_PERIOD;
        let mut theta = 0.0;
        let mut g = vec![Cd::new(1.0, 0.0); np.max(1)];
        if np > 0 {
            let q: Vec<Cd> = (0..np)
                .map(|j| rp[PILOT_PERIOD * j + PILOT_GROUP])
                .collect();
            if np >= 8 {
                let sstep = (0.001f64).min(0.25 * 2.0 * PI / np as f64);
                let m = (0.02 / sstep).ceil() as i64;
                let mut best = -1.0;
                for mi in -m..=m {
                    let th = mi as f64 * sstep;
                    let mut acc = Cd::new(0.0, 0.0);
                    let mut ph = Cd::new(1.0, 0.0);
                    let rot = Cd::from_polar(1.0, -th);
                    for v in &q {
                        acc += v * ph;
                        ph *= rot;
                    }
                    if acc.norm_sqr() > best {
                        best = acc.norm_sqr();
                        theta = th;
                    }
                }
            }
            let mut pref = vec![Cd::new(0.0, 0.0); np + 1];
            for j in 0..np {
                pref[j + 1] = pref[j] + q[j] * Cd::from_polar(1.0, -theta * j as f64);
            }
            let kk = match p.bits_per_sym() {
                1 | 2 => 48,
                4 => 16,
                6 => 8,
                _ => 5,
            };
            for (j, gj_out) in g.iter_mut().enumerate().take(np) {
                let lo = j.saturating_sub(kk);
                let hi = np.min(j + kk + 1);
                let mut gj = (pref[hi] - pref[lo]) / (hi - lo) as f64;
                if gj.norm() < 1e-3 {
                    gj = Cd::new(1.0, 0.0);
                }
                *gj_out = gj;
            }
        }
        let mut ds = Vec::with_capacity(p.data_symbols(nb));
        for (i, v) in rp.iter().enumerate() {
            if i % PILOT_PERIOD == PILOT_GROUP {
                continue;
            }
            let pp = (i as f64 - PILOT_GROUP as f64) / PILOT_PERIOD as f64;
            let mut gg = Cd::new(1.0, 0.0);
            if np > 0 {
                gg = if pp <= 0.0 {
                    g[0]
                } else if pp >= (np - 1) as f64 {
                    g[np - 1]
                } else {
                    let j = pp.floor() as usize;
                    let f = pp - j as f64;
                    g[j] * (1.0 - f) + g[j + 1] * f
                };
            }
            let e = v * Cd::from_polar(1.0, -theta * pp) / gg;
            ds.push(Complex32::new(e.re as f32, e.im as f32));
        }
        let mut out = RxBurst {
            callsign: hdr.callsign.clone(),
            profile: hdr.profile,
            seq: hdr.seq,
            flags: hdr.flags,
            n_blocks: nb,
            snr_db: snr as f32,
            cfo_hz: ((omega + wh) * SYM_RATE / (2.0 * PI)) as f32,
            ..RxBurst::default()
        };
        let stride = (ds.len() / 400).max(1);
        out.symbols = ds.iter().step_by(stride).take(400).copied().collect();
        out.block_ok = vec![false; nb];
        out.payload = vec![0u8; nb * p.payload_bytes];
        let k = p.info_bits();
        let dm = Demapper::new(p.modulation);
        let mut llr = Vec::new();
        let mut info = vec![0u8; k];
        for b in 0..nb {
            if (b + 1) * spb > ds.len() {
                break;
            }
            dm.demap(&ds[b * spb..(b + 1) * spb], n0 as f32, &mut llr);
            for (l, s) in llr.iter_mut().zip(frame::scrambler(b, BLOCK_N)) {
                if s != 0 {
                    *l = -*l;
                }
            }
            info.fill(0);
            kris::ldpc_decode(BLOCK_N, p.rate, &llr[..BLOCK_N], &mut info, 50);
            let bytes = kris::pack_bits(&info[..p.payload_bytes * 8]);
            let rx_crc = info[p.payload_bytes * 8..p.payload_bytes * 8 + 16]
                .iter()
                .fold(0u16, |c, &b| (c << 1) | u16::from(b & 1));
            if kris::crc16(&bytes) == rx_crc {
                out.block_ok[b] = true;
                out.payload[b * p.payload_bytes..(b + 1) * p.payload_bytes].copy_from_slice(&bytes);
                self.stats.blocks_ok += 1;
            } else {
                self.stats.blocks_bad += 1;
            }
        }
        self.stats.bursts += 1;
        self.scan =
            (self.raw.len()).min((pos0 + step * (kn + ptot + frame::RAMP) as f64) as usize + 1);
        self.have_peak = false;
        Some(out)
    }
}
