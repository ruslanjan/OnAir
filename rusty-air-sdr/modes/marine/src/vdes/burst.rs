// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// VDES (ITU-R M.2092): ASM messages on channels 2027 / 2028 (161.950 / 162.000 MHz, GMSK 9.6 kbit/s with the AIS
// framing, CRC checked) decoded, AIS-like ones with their position; VDE-TER bursts on the 100 kHz channels of
// 157.2 and 161.8 MHz detected with bandwidth (25 / 50 / 100 kHz from the 25 kHz sub-channels they occupy), level,
// carrier offset and modulation class (pi/4-QPSK, 8PSK or 16QAM from the symbol statistics); VDE-TER content is
// not decoded. Port of core/src/vdes (vdes_rx.cpp, vdes_gen.cpp); the ASM physical layer is the AIS one (gmsk.rs).
//
// Input: 480 kHz complex centred on the tuned frequency (161.9 MHz by default: the ASM channels at +50 and +100
// kHz, the 161.8 MHz VDE-TER channel at -100 kHz). Channels outside the span are skipped.

use super::*;

impl VdesReceiver {
    pub(super) fn on_asm(
        &mut self,
        ch: usize,
        bits: &[u8],
        snr: f64,
        cfo: f64,
        out: &mut RxOutput,
    ) {
        let letter = self.asm[ch].letter;
        let hex = hex_of(bits);
        let mut d = Decode::new(
            ID,
            format!(
                "ASM channel {} ({:.3} MHz): {} bits",
                letter,
                ASM_HZ[ch] / 1e6,
                bits.len()
            ),
        )
        .field("channel", letter)
        .field("bits", bits.len())
        .field("hex", &hex)
        .field("snr_db", format!("{snr:.1}"))
        .field("cfo_hz", format!("{cfo:+.0}"));
        let mut m = Msg::default();
        let decoded = decode_message(bits, &mut m);
        if acceptable_ais(m.typ, m.valid != 0, m.mmsi, decoded) {
            d.summary = format!(
                "ASM channel {letter}: AIS-like message {} from MMSI {:09}",
                m.typ, m.mmsi
            );
            d = d
                .field("ais_type", m.typ)
                .field("mmsi", format!("{:09}", m.mmsi));
            let s = to_nmea(bits, letter, self.nmea_seq);
            if s.len() > 1 {
                self.nmea_seq = (self.nmea_seq + 1) % 10;
            }
            for v in s {
                d = d.field("nmea", v);
            }
            if m.has_pos != 0
                && m.lat.is_finite()
                && m.lon.is_finite()
                && m.lat.abs() <= 90.0
                && m.lon.abs() <= 180.0
            {
                d = d
                    .field("sog_kn", format!("{:.1}", m.sog))
                    .field("cog", format!("{:.1}", m.cog))
                    .at(m.lat, m.lon);
            }
        }
        self.asm_ok[ch] += 1;
        self.last_snr = Some(snr);
        let row = vec![
            format!("{:.2}", self.now()),
            letter.to_string(),
            bits.len().to_string(),
            format!("{snr:.1}"),
            hex.chars().take(48).collect(),
        ];
        self.asms.push_front(row);
        self.asms.truncate(200);
        out.decodes.push(d);
        out.tables.push(TableOut {
            key: "vdes_asm".into(),
            title: "ASM frames".into(),
            columns: ["Time (s)", "Channel", "Bits", "SNR dB", "Data"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows: self.asms.iter().cloned().collect(),
        });
    }

    pub(super) fn on_frame(&mut self, b: usize, out: &mut RxOutput) {
        let per = 1.0 / (NF as f64 * self.w_norm);
        let mut w: Vec<Complex32> = {
            let bd = &self.band[b];
            bd.pend
                .iter()
                .take(NF)
                .zip(&self.win)
                .map(|(v, &h)| *v * h)
                .collect()
        };
        self.fft.run(&mut w);
        let mut p = [0.0f64; 4];
        let pk: Vec<f64> = w.iter().map(|v| f64::from(v.norm_sqr())).collect();
        for k in 0..NF {
            if let Some(s) = sub_of_bin(k) {
                p[s] += pk[k] * per;
            }
        }
        let bd = &mut self.band[b];
        bd.frame += 1;
        let tot: f64 = p.iter().sum();
        bd.level += 0.02 * (tot - bd.level);
        if !bd.nf_known {
            for s in 0..4 {
                bd.warm[s] += p[s];
            }
            bd.warm_n += 1;
            if bd.warm_n >= WARM_FRAMES {
                let mut mn = f64::INFINITY;
                for s in 0..4 {
                    bd.warm[s] /= bd.warm_n as f64;
                    mn = mn.min(bd.warm[s]);
                }
                for s in 0..4 {
                    bd.nf[s] = bd.warm[s].min(mn * 1.26).max(1e-30);
                }
                bd.nf_known = true;
            }
            return;
        }
        let mut any = false;
        for s in 0..4 {
            if p[s] < bd.nf[s] {
                bd.nf[s] += 0.2 * (p[s] - bd.nf[s]);
            } else if !bd.sub_on[s] && p[s] < 2.5 * bd.nf[s] {
                bd.nf[s] += 0.004 * (p[s] - bd.nf[s]);
            }
            bd.nf[s] = bd.nf[s].max(1e-30);
            if !bd.sub_on[s] && p[s] > ON_RATIO * bd.nf[s] {
                bd.sub_on[s] = true;
            } else if bd.sub_on[s] && p[s] < OFF_RATIO * bd.nf[s] {
                bd.sub_on[s] = false;
            }
            any |= bd.sub_on[s];
        }
        if any {
            if !bd.burst {
                bd.burst = true;
                bd.b0 = bd.frame - 1;
                bd.quiet = 0;
                bd.frames = 0;
                bd.n_acc = 0;
                bd.sum_p = [0.0; 4];
                bd.sum_n = [0.0; 4];
                bd.act = [0; 4];
                bd.bacc.iter_mut().for_each(|v| *v = 0.0);
            }
            bd.quiet = 0;
        } else if bd.burst {
            bd.quiet += 1;
        }
        if bd.burst {
            if any {
                bd.n_acc += 1;
                bd.frames = (bd.frame - bd.b0) as i32;
                for s in 0..4 {
                    bd.sum_p[s] += p[s];
                    bd.sum_n[s] += bd.nf[s];
                    if bd.sub_on[s] {
                        bd.act[s] += 1;
                    }
                }
                for k in 0..NF {
                    bd.bacc[k] += pk[k];
                }
            }
            if bd.quiet >= END_FRAMES || (bd.frame - bd.b0) as i32 >= MAX_FRAMES {
                self.end_burst(b, out);
            }
        }
    }

    pub(super) fn end_burst(&mut self, b: usize, out: &mut RxOutput) {
        let bd = &mut self.band[b];
        let frames = bd.frames;
        let n_acc = bd.n_acc.max(1);
        bd.burst = false;
        if frames < MIN_FRAMES {
            return;
        }
        let need = 2.max((0.4 * f64::from(n_acc)) as i32);
        let occ: Vec<usize> = (0..4).filter(|&s| bd.act[s] >= need).collect();
        let (Some(&first), Some(&last)) = (occ.first(), occ.last()) else {
            return;
        };
        let span = last - first + 1;
        let bw: u32 = match span {
            1 => 25,
            2 => 50,
            _ => 100,
        };
        let centre = if bw == 100 {
            0.0
        } else {
            ((first + last) as f64 / 2.0 - 1.5) * 25_000.0
        };
        let (mut pp, mut nn) = (0.0, 0.0);
        for s in first..=last {
            pp += bd.sum_p[s];
            nn += bd.sum_n[s];
        }
        let act = f64::from(n_acc);
        let nb = (0..NF)
            .filter(|&k| sub_of_bin(k).is_some_and(|s| s >= first && s <= last))
            .count()
            .max(1);
        let nbin = nn / act / nb as f64;
        let lim = f64::from(bw) / 2.0 * 1000.0 * 1.15;
        let (mut sw, mut sx) = (0.0, 0.0);
        for k in 0..NF {
            let f = if k < NF / 2 {
                k as f64
            } else {
                k as f64 - NF as f64
            } * DF;
            if (f - centre).abs() > lim {
                continue;
            }
            let val = bd.bacc[k] / act / NF as f64 / self.w_norm - nbin;
            if val > 0.0 {
                sw += val;
                sx += val * (f - centre);
            }
        }
        let cfo = if sw > 0.0 { sx / sw } else { 0.0 };
        let mut v = VdeBurst {
            band: b,
            time: bd.b0 as f64 * HOP as f64 / WORK,
            bw_khz: bw,
            centre_mhz: (VDE_BAND_HZ[b] + centre + cfo) / 1e6,
            cfo_hz: cfo,
            rssi_db: 10.0 * (pp / act).max(1e-12).log10(),
            snr_db: if nn > 0.0 {
                10.0 * ((pp - nn) / nn).max(1e-3).log10()
            } else {
                0.0
            },
            dur_ms: f64::from(frames) * HOP as f64 / WORK * 1000.0,
            modulation: 0,
            cv: 0.0,
            psi: 0.0,
            n_sym: 0,
        };
        let s0 = bd.b0 * HOP as u64;
        let s1 = (bd.b0 + frames as u64) * HOP as u64 + NF as u64;
        self.classify(b, s0, s1, centre + cfo, bw, &mut v);
        self.vde += 1;
        self.vde_by_mod[v.modulation] += 1;
        let mut d = Decode::new(
            ID,
            format!(
                "VDE-TER burst {:.1} MHz: {} kHz, {}, {:.1} ms, SNR {:.1} dB",
                VDE_BAND_HZ[b] / 1e6,
                v.bw_khz,
                MOD_NAMES[v.modulation],
                v.dur_ms,
                v.snr_db
            ),
        )
        .field("kind", "VDE-TER burst")
        .field("band_mhz", format!("{:.1}", VDE_BAND_HZ[b] / 1e6))
        .field("bandwidth_khz", v.bw_khz)
        .field("modulation", MOD_NAMES[v.modulation])
        .field("centre_mhz", format!("{:.4}", v.centre_mhz))
        .field("cfo_hz", format!("{:+.0}", v.cfo_hz))
        .field("duration_ms", format!("{:.1}", v.dur_ms))
        .field("snr_db", format!("{:.1}", v.snr_db))
        .field("rssi_db", format!("{:.1}", v.rssi_db));
        d = d
            .field("symbols", v.n_sym)
            .field("cv", format!("{:.3}", v.cv))
            .field("psi", format!("{:.3}", v.psi));
        out.decodes.push(d);
        self.bursts.push_front(v);
        self.bursts.truncate(300);
        out.tables.push(TableOut {
            key: "vdes_vde".into(),
            title: "VDE-TER bursts".into(),
            columns: [
                "Time (s)",
                "MHz",
                "kHz",
                "Modulation",
                "ms",
                "SNR dB",
                "Offset Hz",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: self
                .bursts
                .iter()
                .map(|v| {
                    vec![
                        format!("{:.2}", v.time),
                        format!("{:.4}", v.centre_mhz),
                        v.bw_khz.to_string(),
                        MOD_NAMES[v.modulation].into(),
                        format!("{:.1}", v.dur_ms),
                        format!("{:.1}", v.snr_db),
                        format!("{:+.0}", v.cfo_hz),
                    ]
                })
                .collect(),
        });
    }

    pub(super) fn classify(
        &self,
        b: usize,
        s0: u64,
        s1: u64,
        centre_hz: f64,
        bw: u32,
        out: &mut VdeBurst,
    ) {
        let bd = &self.band[b];
        if s1 <= s0 + 64 || bd.total < s1 || bd.total - s0 > VRING as u64 {
            return;
        }
        let bi = match bw {
            25 => 0,
            50 => 1,
            _ => 2,
        };
        let sps = WORK / (SYM_RATE_25 * f64::from(1 << bi));
        let n = (s1 - s0) as usize;
        let w = -2.0 * PI * centre_hz / WORK;
        let x: Vec<Complex32> = (0..n)
            .map(|i| {
                let v = bd.ring[((s0 + i as u64) % VRING as u64) as usize];
                let a = w * i as f64;
                v * Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let h = &self.mf[bi];
        let nt = h.len();
        if n < nt + (8.0 * sps) as usize {
            return;
        }
        let y: Vec<Complex32> = (0..=n - nt)
            .map(|i| {
                let mut acc = Complex32::default();
                for k in 0..nt {
                    acc += x[i + k] * h[k];
                }
                acc
            })
            .collect();
        let mut lo = (2.0 * sps) as usize;
        let mut hi = y.len().saturating_sub((2.0 * sps) as usize);
        let wl = (4.0 * sps) as usize;
        if y.len() > 3 * wl {
            let mut sm = vec![0.0f64; y.len() - wl + 1];
            let mut acc: f64 = y[..wl].iter().map(|v| f64::from(v.norm_sqr())).sum();
            let mut pk = 0.0f64;
            for i in 0..sm.len() {
                sm[i] = acc;
                pk = pk.max(acc);
                if i + wl < y.len() {
                    acc += f64::from(y[i + wl].norm_sqr()) - f64::from(y[i].norm_sqr());
                }
            }
            let (mut f, mut l) = (0, sm.len() - 1);
            while f < l && sm[f] < 0.5 * pk {
                f += 1;
            }
            while l > f && sm[l] < 0.5 * pk {
                l -= 1;
            }
            lo = lo.max(f + wl);
            hi = hi.min(l);
        }
        if hi <= lo + (30.0 * sps) as usize {
            return;
        }
        let (mut er, mut ei) = (0.0f64, 0.0f64);
        for i in lo..hi {
            let p = f64::from(y[i].norm_sqr());
            let a = 2.0 * PI * i as f64 / sps;
            er += p * a.cos();
            ei -= p * a.sin();
        }
        let th = ei.atan2(er);
        let mut first = -th / (2.0 * PI) * sps;
        while first < 0.0 {
            first += sps;
        }
        while first < lo as f64 {
            first += sps;
        }
        let mut s = Vec::new();
        let mut pos = first;
        while pos + 2.0 < hi as f64 {
            let i0 = pos as usize;
            if i0 >= 1 && i0 + 2 < y.len() {
                let u = (pos - i0 as f64) as f32;
                let (p0, p1, p2, p3) = (y[i0 - 1], y[i0], y[i0 + 1], y[i0 + 2]);
                s.push(
                    p1 + ((p2 - p0)
                        + ((p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3)
                            + ((p1 - p2) * 3.0 + p3 - p0) * u)
                            * u)
                        * (0.5 * u),
                );
            }
            pos += sps;
        }
        let (m, cv, psi) = classify_symbols(&s);
        out.modulation = m;
        out.cv = cv;
        out.psi = psi;
        out.n_sym = s.len();
    }

    pub(super) fn feed_band(&mut self, b: usize, x: &[Complex32], out: &mut RxOutput) {
        {
            let bd = &mut self.band[b];
            let mut m = std::mem::take(&mut bd.buf);
            bd.mix.process(x, &mut m);
            let mut y = Vec::new();
            bd.dec.process(&m, &mut y);
            bd.buf = m;
            for v in y {
                bd.ring[(bd.total % VRING as u64) as usize] = v;
                bd.total += 1;
                bd.pend.push_back(v);
            }
        }
        while self.band[b].pend.len() >= NF {
            self.on_frame(b, out);
            self.band[b].pend.drain(..HOP);
        }
    }
}
