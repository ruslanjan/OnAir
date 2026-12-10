// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TrafficRx {
    pub(super) fn reassemble(&mut self, k: usize, seq: u32, data: Vec<u8>) {
        let eom = (seq >> 16) & 1 == 1;
        let som = (seq >> 15) & 1 == 1;
        let v = (seq & 0x7FFF) as usize;
        let r = &mut self.reasm[k];
        if eom && som {
            return;
        }
        if som {
            *r = Reasm::default();
            if v + 1 > REASM_MAX {
                return;
            }
            r.total = v + 1;
            r.parts.insert(0, data);
        } else if r.total == 0 {
            return;
        } else if eom {
            r.last_bytes = Some(v);
            r.parts.insert(r.total - 1, data);
        } else if v < r.total {
            r.parts.insert(r.total - 1 - v, data);
        }
        let Some(lb) = r.last_bytes else { return };
        if r.parts.len() != r.total {
            return;
        }
        let total = r.total;
        let mut all = Vec::new();
        for (&i, p) in &r.parts {
            if i == total - 1 {
                all.extend_from_slice(&p[..p.len().min(lb)]);
            } else {
                all.extend_from_slice(p);
            }
        }
        *r = Reasm::default();
        let t = format!(
            "{} datagram complete, {total} packets, {} bytes: {}",
            if k == 1 { "LDL" } else { "HDL" },
            all.len(),
            bytes_text(&all)
        );
        self.emit(if k == 1 { 3 } else { 2 }, "datagram", t, true, all);
    }

    /// After the TLC/AGC sequence: a BW2 preamble (its FTcount found from the PN sequence), else the BW4 data.
    pub(super) fn progress_tlc(&mut self) -> bool {
        let pre = self.pend.t + (N_TLC2 * SPS) as f64;
        if self.pend.stage == 0 {
            if !self.have(pre + (N_PRE2 * SPS) as f64) {
                return false;
            }
            let z: Vec<Cf> = (0..N_PRE2)
                .map(|k| self.at(pre + (k * SPS) as f64))
                .collect();
            let e: f32 = z.iter().map(|v| v.norm()).sum();
            let (mut best, mut second, mut best_ft, mut best_c) =
                (0.0f32, 0.0f32, 0u32, Cf::default());
            for ft in 0..128 {
                let pn = bw2_pn(ft, N_PRE2);
                let c: Cf = z.iter().zip(&pn).map(|(v, &q)| v * psk8(q).conj()).sum();
                let m = if e > 0.0 { c.norm() / e } else { 0.0 };
                if m > best {
                    second = best;
                    best = m;
                    best_ft = ft;
                    best_c = c;
                } else if m > second {
                    second = m;
                }
            }
            if best > 0.55 && best > 1.6 * second {
                self.pend.id = 2;
                self.pend.ft = best_ft;
                self.pend.stage = 0;
                self.pend.h_known_prev = best_c / N_PRE2 as f32;
                return true;
            }
            self.pend.stage = 1;
        }
        let d0 = self.pend.t + (N_TLC * SPS) as f64;
        if !self.have(d0 + (N_DATA4 * SPS) as f64) {
            return false;
        }
        self.pend.id = 4;
        true
    }

    pub(super) fn progress_bw4(&mut self) -> bool {
        let d0 = self.pend.t + (N_TLC * SPS) as f64;
        let mut met = [0.0f64; 4];
        let mut en = 0.0f64;
        for s in 0..20 {
            for f in 0..self.pend.nf {
                let mut a = [Cf::default(); 4];
                for i in 64 * s..64 * (s + 1) {
                    let z =
                        self.at(d0 + (i * SPS) as f64 + self.pend.f_off[f]) * psk8(PN4[i]).conj();
                    en += z.norm_sqr() as f64;
                    for (h, ah) in a.iter_mut().enumerate() {
                        *ah += if walsh_chip(h as u32, (i & 3) as u32) != 0 {
                            -z
                        } else {
                            z
                        };
                    }
                }
                for h in 0..4 {
                    met[h] += a[h].norm_sqr() as f64;
                }
            }
        }
        let mut b = 0;
        for h in 1..4 {
            if met[h] > met[b] {
                b = h;
            }
        }
        let second = (0..4)
            .filter(|&h| h != b)
            .map(|h| met[h])
            .fold(0.0, f64::max);
        let m = if en > 0.0 { met[b] / (64.0 * en) } else { 0.0 };
        // noise alone gives about 1/64; below this a wrong word becomes likely
        if m > 0.1 && met[b] > 4.0 * second {
            const T: [&str; 4] = [
                "NAK, datagram not complete",
                "NAK, datagram complete",
                "ACK, datagram not complete",
                "ACK, datagram complete",
            ];
            let s = format!(
                "bits {}{}: {}{}",
                (b >> 1) & 1,
                b & 1,
                T[b],
                if b == 3 {
                    " (from the data sender: LDL_EOM, end of the datagram)"
                } else {
                    ""
                }
            );
            self.emit(4, "LDL_ACK", s, true, Vec::new());
            self.finish(d0 + (N_DATA4 * SPS) as f64, true);
        } else {
            // a TLC/AGC sequence of another burst (BW0, BW1), or noise
            self.finish(0.0, false);
        }
        true
    }

    pub(super) fn progress_bw2(&mut self) -> bool {
        let d0 = self.pend.t + ((N_TLC2 + N_PRE2) * SPS) as f64;
        let ft = self.pend.ft;
        let pn = bw2_pn(ft, N_PRE2 + 960 * 24);
        loop {
            if self.pend.stage == 1 {
                // after 3, 6 or 12 packets: the end of the forward transmission, or known symbols go on
                let np = self.pend.packets;
                let nx = d0 + (960 * np * SPS) as f64;
                if !self.have(nx + 48.0 * SPS as f64) {
                    return false;
                }
                let (mut c, mut e) = (Cf::default(), 0.0f64);
                for i in 32..48 {
                    let v = self.at(nx + (i * SPS) as f64);
                    c += v * psk8(pn[N_PRE2 + 960 * np + i]).conj();
                    e += v.norm_sqr() as f64;
                }
                self.pend.stage = 0;
                if e <= 0.0 || c.norm_sqr() as f64 / (16.0 * e) < 0.3 {
                    break;
                }
            }
            let k = self.pend.packets;
            let p_end = d0 + (960 * (k + 1) * SPS) as f64;
            if !self.have(p_end) {
                return false;
            }
            // the channel from the 16 known symbols of each frame, interpolated over the 32 data symbols
            let mut soft = Vec::with_capacity(1920);
            for fr in 0..20 {
                let i0 = 960 * k + 48 * fr;
                let fp = d0 + (i0 * SPS) as f64;
                let mut hk = Cf::default();
                for i in 32..48 {
                    hk += self.at(fp + (i * SPS) as f64) * psk8(pn[N_PRE2 + i0 + i]).conj();
                }
                hk /= 16.0;
                // the frequency from the phase change between known blocks (20 ms)
                let dph = (hk * self.pend.h_known_prev.conj()).arg() as f64;
                let here = fp + 40.0 * SPS as f64;
                let h_prev = self.pend.h_known_prev;
                self.set_cfo(self.cfo + 0.2 * dph / (2.0 * PI * 0.02), here);
                let nz: f64 = (32..48)
                    .map(|i| {
                        (self.at(fp + (i * SPS) as f64) - hk * psk8(pn[N_PRE2 + i0 + i])).norm_sqr()
                            as f64
                    })
                    .sum();
                self.pend.noise = 0.8 * self.pend.noise + 0.2 * (nz / 16.0).max(1e-9);
                for i in 0..32 {
                    let u = (i as f32 + 8.5) / 48.0;
                    let hc = h_prev * (1.0 - u) + hk * u;
                    let z = self.at(fp + (i * SPS) as f64) * psk8(pn[N_PRE2 + i0 + i]).conj();
                    let mut b0 = [1e30f32; 3];
                    let mut b1 = [1e30f32; 3];
                    for mm in 0..8u32 {
                        let dd = (z - hc * psk8(bw2_label(mm, ft))).norm_sqr();
                        for j in 0..3 {
                            if (mm >> (2 - j)) & 1 == 1 {
                                b1[j] = b1[j].min(dd);
                            } else {
                                b0[j] = b0[j].min(dd);
                            }
                        }
                    }
                    for j in 0..3 {
                        soft.push(((b1[j] - b0[j]) / self.pend.noise as f32).clamp(-50.0, 50.0));
                    }
                }
                self.pend.h_known_prev = hk;
            }
            let mut s4 = vec![0.0f32; 4 * 1920];
            for i in 0..1920 {
                s4[4 * i + (ft % 4) as usize] = soft[i];
            }
            let d = viterbi(&CODE8, &s4, false);
            let ok =
                d.len() == 1920 && crc_bits(&d[..1881], CRC32, 32) as u64 == get_bits(&d, 1881, 32);
            self.pend.packets += 1;
            let np = self.pend.packets;
            if ok {
                self.pend.good += 1;
                let data: Vec<u8> = (0..HDL_PAYLOAD_BYTES)
                    .map(|i| get_bits(&d, 8 * i, 8) as u8)
                    .collect();
                let seq = get_bits(&d, 1864, 17) as u32;
                let mut shown = data.clone();
                if (seq >> 16) & 1 == 1 {
                    shown.truncate((seq & 0x1FF) as usize);
                }
                let t = format!(
                    "packet {np} (forward transmission {ft}), {}: {}",
                    seq_text(seq),
                    bytes_text(&shown)
                );
                self.emit(2, "HDL_DATA", t, true, shown);
                self.reassemble(0, seq, data);
            } else if self.pend.snr >= 3.0 {
                self.emit(
                    2,
                    "HDL_DATA",
                    format!("packet {np} (forward transmission {ft}): CRC bad"),
                    false,
                    Vec::new(),
                );
            }
            if np == 24 {
                break;
            }
            if np == 3 || np == 6 || np == 12 {
                self.pend.stage = 1;
            }
        }
        let (np, good) = (self.pend.packets, self.pend.good);
        let t = format!("forward transmission {ft}: {np} packets, {good} with a good CRC");
        self.emit(2, "HDL_DATA", t, good > 0, Vec::new());
        if good > 0 {
            self.good -= 1; // the summary is not a PDU of its own
        }
        self.finish(d0 + (960 * np * SPS) as f64, true);
        true
    }
}
