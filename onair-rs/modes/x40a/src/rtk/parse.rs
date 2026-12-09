// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder: symbols, frames and RTCM3 message parsing.

use super::*;

impl RtkDec {
    pub(super) fn sample(&mut self, z: C32, out: &mut Sink) {
        self.cnt += 1;
        let p = z.norm_sqr();
        self.pw += (p - self.pw) * (1.0 / (0.02 * self.rate)) as f32;
        if self.cnt > (0.05 * self.rate) as u64 {
            self.floor = (self.floor * (1.0 + 1e-6)).min(self.pw);
        }
        let y = (z * self.prev.conj()).arg();
        self.prev = z;
        for c in 0..2 {
            let ch = &mut self.ch[c];
            ch.acc += y - ch.ring[ch.pos];
            ch.ring[ch.pos] = y;
            ch.pos += 1;
            if ch.pos == ch.box_n {
                ch.pos = 0;
            }
            let v = ch.acc / ch.box_n as f32;
            ch.mid += (v - ch.mid) * self.am as f32;
            ch.absd += ((v - ch.mid).abs() - ch.absd) * self.am as f32;
            for ph in 0..PHASES {
                let ch = &mut self.ch[c];
                ch.ph[ph] += 1.0;
                if ch.ph[ph] >= ch.sps {
                    ch.ph[ph] -= ch.sps;
                    self.symbol(c, ph, v, out);
                }
            }
        }
    }

    pub(super) fn symbol(&mut self, c: usize, ph: usize, v: f32, out: &mut Sink) {
        let (m, a) = (self.ch[c].mid, self.ch[c].absd);
        self.emit(c, ph, 0, (v > m) as u8, out);
        if c != 0 {
            return;
        }
        let lvl = if v > m + a {
            3
        } else if v > m {
            1
        } else if v > m - a {
            -1
        } else {
            -3
        };
        let da = match lvl {
            3 => 1,
            1 => 0,
            -1 => 2,
            _ => 3,
        };
        let db = match lvl {
            3 => 3,
            1 => 2,
            -1 => 0,
            _ => 1,
        };
        self.emit(c, ph, 1, da >> 1, out);
        self.emit(c, ph, 1, da & 1, out);
        self.emit(c, ph, 2, db >> 1, out);
        self.emit(c, ph, 2, db & 1, out);
    }

    pub(super) fn emit(&mut self, c: usize, ph: usize, pipe: usize, bit: u8, out: &mut Sink) {
        let idx = if c == 0 { pipe } else { 3 };
        let mut found = std::mem::take(&mut self.found);
        let mut fb = std::mem::take(&mut self.frame_buf);
        self.ch[c].pipe[ph][if c == 0 { pipe } else { 0 }].bit(bit, &mut fb, &mut found);
        self.frame_buf = fb;
        for (var, f) in found.drain(..) {
            self.on_frame(idx, var, &f, out);
        }
        self.found = found;
    }

    pub(super) fn describe(id: usize) -> String {
        const KIND: [&str; PIPES] = [
            "2-level (GMSK / 2-FSK) 9600 bit/s",
            "4-FSK 19200 bit/s (9600 baud, mapping A)",
            "4-FSK 19200 bit/s (9600 baud, mapping B)",
            "2-level (GMSK / 2-FSK) 19200 bit/s",
        ];
        format!("{}, {}", KIND[id / VARIANTS], CODING[id % VARIANTS])
    }

    pub(super) fn best_link(&self) -> Option<usize> {
        let mut best = None;
        let mut bn = 0;
        for (i, &s) in self.score.iter().enumerate() {
            if s > bn {
                bn = s;
                best = Some(i);
            }
        }
        best
    }

    pub(super) fn on_frame(&mut self, idx: usize, var: usize, f: &[u8], out: &mut Sink) {
        self.score[idx * VARIANTS + var] += 1;
        let t = self.cnt as f64 / self.rate;
        let k = f.len();
        let crc = (f[k - 3] as u32) << 16 | (f[k - 2] as u32) << 8 | f[k - 1] as u32;
        while self.recent.front().is_some_and(|r| t - r.t > 0.3) {
            self.recent.pop_front();
        }
        if self.recent.iter().any(|r| r.crc == crc && r.len == k) {
            return;
        }
        self.recent.push_back(Rec { crc, len: k, t });
        self.frames += 1;
        self.snr = if self.floor > 0.0 && self.floor < 1e29 {
            to_db(self.pw) - to_db(self.floor)
        } else {
            0.0
        };
        self.cfo = self.ch[0].mid as f64 * self.rate / (2.0 * PI);
        self.parse(&f[3..k - 3], k, out);
        out.good(self.snr, self.cfo);
    }

    pub(super) fn parse(&mut self, p: &[u8], total: usize, out: &mut Sink) {
        if p.len() < 2 {
            return;
        }
        let m = get_bits(p, 0, 12) as u32;
        *self.counts.entry(m).or_insert(0) += 1;
        let mut txt = format!("{}, {} bytes", message_name(m), total);
        let bits = p.len() * 8;
        let with_stn =
            (1001..=1012).contains(&m) || m == 1033 || m == 1029 || (1071..=1137).contains(&m);
        if with_stn && bits >= 24 {
            self.stn = get_bits(p, 12, 12) as i64;
        }
        if (m == 1005 || m == 1006) && bits >= 152 {
            self.xyz = [
                get_signed(p, 34, 38) as f64 * 1e-4,
                get_signed(p, 74, 38) as f64 * 1e-4,
                get_signed(p, 114, 38) as f64 * 1e-4,
            ];
            self.has_pos = true;
            self.geodetic();
            txt += &format!(
                ", ECEF {:.4} {:.4} {:.4}, {:.7} {:.7} {:.2} m",
                self.xyz[0], self.xyz[1], self.xyz[2], self.lat, self.lon, self.h
            );
            if m == 1006 && bits >= 168 {
                self.ant_height = get_bits(p, 152, 16) as f64 * 1e-4;
                txt += &format!(", antenna height {:.4} m", self.ant_height);
            }
        } else if (m == 1007 || m == 1008) && bits >= 32 {
            let mut o = 24;
            let n = get_bits(p, o, 8) as usize;
            o += 8;
            self.ant = text(p, bits, o, n);
            o += n * 8;
            if m == 1008 && o + 16 <= bits {
                o += 8;
                let ns = get_bits(p, o, 8) as usize;
                o += 8;
                self.serial = text(p, bits, o, ns);
            }
            txt += &format!(", {}", self.ant);
        } else if m == 1033 && bits >= 32 {
            let mut o = 24;
            let mut n = get_bits(p, o, 8) as usize;
            o += 8;
            self.ant = text(p, bits, o, n);
            o += n * 8;
            if o + 16 <= bits {
                o += 8;
                n = get_bits(p, o, 8) as usize;
                o += 8;
                let s = text(p, bits, o, n);
                o += n * 8;
                if !s.is_empty() {
                    self.ant += &format!("  serial {s}");
                }
            }
            for k in 0..3 {
                if o + 8 <= bits {
                    n = get_bits(p, o, 8) as usize;
                    o += 8;
                    let s = text(p, bits, o, n);
                    o += n * 8;
                    match k {
                        0 => self.rcv = s,
                        1 => self.fw = s,
                        _ => self.serial = s,
                    }
                }
            }
            txt += &format!(", {}, {}", self.ant, self.rcv);
        } else if (m == 1019 || m == 1020) && bits >= 18 {
            txt += &format!(", satellite {}", get_bits(p, 12, 6));
        } else if (1071..=1137).contains(&m) && (1..=7).contains(&((m - 1071) % 10)) && bits >= 169
        {
            let ns = get_bits(p, 73, 64).count_ones();
            let nsig = get_bits(p, 137, 32).count_ones();
            let s = ((m - 1071) / 10) as usize;
            if s <= 6 {
                self.sats.insert(
                    format!("satellites {}", SYS[s]),
                    format!("{ns} satellites, {nsig} signals (MSM{})", (m - 1071) % 10),
                );
            }
            txt += &format!(", {ns} satellites, {nsig} signals");
        }
        out.row("RTCM3", m.to_string(), txt, to_db(self.pw));
    }

    pub(super) fn geodetic(&mut self) {
        let [x, y, z] = self.xyz;
        let a = 6378137.0;
        let f = 1.0 / 298.257223563;
        let e2 = f * (2.0 - f);
        let r = x.hypot(y);
        self.lon = y.atan2(x).to_degrees();
        let mut lat = z.atan2(r * (1.0 - e2));
        let mut n = a;
        for _ in 0..6 {
            let s = lat.sin();
            n = a / (1.0 - e2 * s * s).sqrt();
            self.h = r / lat.cos() - n;
            lat = z.atan2(r * (1.0 - e2 * n / (n + self.h)));
        }
        self.lat = lat.to_degrees();
        self.h = if lat.abs() < 1.4 {
            r / lat.cos() - n
        } else {
            z / lat.sin() - n * (1.0 - e2)
        };
    }
}
