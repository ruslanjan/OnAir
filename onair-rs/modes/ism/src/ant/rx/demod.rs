// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator: the channel, the sync search and the frame decoding.

use super::*;

impl AntReceiver {
    pub(super) fn rebuild(&mut self) {
        // whole multiples of 4 Msps only (the mode runs at 4 Msps)
        let dec = (self.rate / OUT).round();
        self.ddc = if self.rate.is_finite() && dec >= 1.0 && (dec * OUT - self.rate).abs() < 1.0 {
            let l = ((6.5 * self.rate / 1e6).ceil() as usize).max(15) | 1;
            Some(Ddc::new(
                self.rate,
                0.0,
                dec as usize,
                lowpass(l, 650e3 / self.rate),
            ))
        } else {
            None
        };
        self.prev_y = Complex32::default();
        self.boxv = [0.0; SPS];
        self.box_pos = 0;
        self.box_sum = 0.0;
        self.mean_buf.iter_mut().for_each(|v| *v = 0.0);
        self.mean_pos = 0;
        self.mean_sum = 0.0;
        self.pw_buf.iter_mut().for_each(|v| *v = 0.0);
        self.pw_pos = 0;
        self.pw_sum = 0.0;
        self.noise_floor = 1e30;
        self.fb.clear();
        self.pb.clear();
        self.base = 0;
        self.g = -1;
        self.skip_until = 0;
        self.skip_until_pkt = 0;
        self.cands.clear();
        self.changed = true;
    }

    pub(super) fn at(&self, k: i64) -> f32 {
        let i = k - self.base;
        if i < 0 || i as usize >= self.fb.len() {
            0.0
        } else {
            self.fb[i as usize]
        }
    }

    pub(super) fn now(&self) -> f64 {
        (self.g + 1) as f64 / OUT
    }

    pub(super) fn demod(&mut self, y: Complex32) {
        let z = y * self.prev_y.conj();
        self.prev_y = y;
        let f_hz = (z.im as f64).atan2(z.re as f64) * (OUT / (2.0 * PI));
        self.box_sum += f_hz - self.boxv[self.box_pos];
        self.boxv[self.box_pos] = f_hz;
        self.box_pos = (self.box_pos + 1) % SPS;
        let s = self.box_sum / SPS as f64;
        self.mean_sum += s - self.mean_buf[self.mean_pos];
        self.mean_buf[self.mean_pos] = s;
        self.mean_pos = (self.mean_pos + 1) % MEAN;
        let pw = y.norm_sqr() as f64;
        self.pw_sum += pw - self.pw_buf[self.pw_pos];
        self.pw_buf[self.pw_pos] = pw;
        self.pw_pos = (self.pw_pos + 1) % MEAN;
        let p_avg = self.pw_sum / MEAN as f64;
        if self.g >= MEAN as i64 {
            if p_avg < self.noise_floor {
                self.noise_floor = p_avg;
            } else {
                // creeps up so that a louder band later is not stuck below
                self.noise_floor += (p_avg - self.noise_floor) * 2e-7;
            }
        }
        self.fb.push(s as f32);
        self.pb.push(pw as f32);
        self.g += 1;
        let g = self.g;
        // a sync pattern only counts with a signal under it
        if g >= self.skip_until
            && g >= MEAN as i64
            && p_avg > 6.0 * self.noise_floor
            && self.cands.len() < CAND_MAX
        {
            // the ANT+ sync: correlation of the 24 smoothed bit values with the known pattern
            let mut v = [0f32; 24];
            let mut m = 0f32;
            for k in 0..24 {
                v[k] = self.at(g - (23 - k as i64) * SPS as i64);
                m += v[k];
            }
            m /= 24.0;
            let (mut dot, mut en) = (0f32, 0f32);
            for k in 0..24 {
                let d = v[k] - m;
                dot += if (SYNC_PLUS >> (23 - k)) & 1 != 0 {
                    d
                } else {
                    -d
                };
                en += d.abs();
            }
            if en > 24.0 * 20e3 && dot > 0.72 * en {
                self.cands.push_back((g, true));
                self.skip_until = g + SPS as i64;
                self.hits += 1;
            } else if self.any_net {
                // another network: a clean alternating run of 9 bits (the preamble and the marker's first bit)
                let m9 = v[..9].iter().sum::<f32>() / 9.0;
                let (mut d9, mut e9) = (0f32, 0f32);
                for (k, &x) in v[..9].iter().enumerate() {
                    let d = x - m9;
                    d9 += if k & 1 != 0 { d } else { -d };
                    e9 += d.abs();
                }
                if e9 > 9.0 * 40e3 && d9.abs() > 0.8 * e9 {
                    self.cands.push_back((g, false));
                    self.skip_until = g + SPS as i64;
                }
            }
        }
    }

    pub(super) fn process_cands(&mut self, out: &mut RxOutput) {
        let end = self.base + self.fb.len() as i64;
        while let Some(&(at, plus)) = self.cands.front() {
            if at + NEED >= end {
                break;
            }
            self.cands.pop_front();
            if at < self.skip_until_pkt {
                continue;
            }
            self.decode(at, plus, out);
        }
        let keep_from = self.cands.front().map_or(end, |c| c.0) - HIST;
        if keep_from - self.base > 65536 {
            let drop = (keep_from - self.base) as usize;
            self.fb.drain(..drop);
            self.pb.drain(..drop);
            self.base += drop as i64;
        }
    }

    pub(super) fn decode(&mut self, at: i64, plus: bool, out: &mut RxOutput) {
        let sps = SPS as i64;
        // the known 24 bits: the preamble and marker (for a foreign network the marker bits come from the hard decision)
        let mut known = SYNC_PLUS;
        if !plus {
            let mut m = 0f64;
            let mut n = 0;
            for k in 0..24 {
                let p = at - (23 - k) * sps;
                if p >= self.base {
                    m += self.at(p) as f64;
                    n += 1;
                }
            }
            m /= n.max(1) as f64;
            known = 0;
            for k in 0..24 {
                let p = at - (23 - k) * sps;
                known = known << 1 | u32::from(p >= self.base && self.at(p) as f64 > m);
            }
        }
        // the sample phase with the widest eye over the known bits
        let (mut best, mut best_eye, mut m1b, mut m0b) = (-1i64, f64::MIN, 0.0, 0.0);
        for d in -3..=3 {
            let c = at + d;
            if c - 23 * sps < self.base {
                continue;
            }
            let (mut m1, mut m0, mut n1, mut n0) = (0f64, 0f64, 0, 0);
            for k in 0..24 {
                let v = self.at(c - (23 - k) * sps) as f64;
                if (known >> (23 - k)) & 1 != 0 {
                    m1 += v;
                    n1 += 1;
                } else {
                    m0 += v;
                    n0 += 1;
                }
            }
            if n1 == 0 || n0 == 0 {
                continue;
            }
            m1 /= n1 as f64;
            m0 /= n0 as f64;
            if m1 - m0 > best_eye {
                best_eye = m1 - m0;
                best = c;
                m1b = m1;
                m0b = m0;
            }
        }
        if best < 0 || best_eye < 2.0 * 50e3 {
            return; // no eye: noise that happened to match
        }
        let thr = (m1b + m0b) / 2.0;
        let dev = (m1b - m0b) / 2.0;
        let mut var = 0f64;
        for k in 0..24 {
            let want = if (known >> (23 - k)) & 1 != 0 {
                m1b
            } else {
                m0b
            };
            let v = self.at(best - (23 - k) * sps) as f64 - want;
            var += v * v;
        }
        var /= 24.0;
        // the marker (its two bytes were among the known bits) and the 15 bytes after it; the sync match tolerates a wrong bit,
        // so try one bit later and earlier too and keep the one whose CRC passes
        let mut found: Option<(Frame, bool, i64)> = None;
        for shift in [0i64, 1, -1] {
            let ms = best - 15 * sps + shift * sps;
            if ms - 8 * sps < self.base {
                continue;
            }
            let mut raw = [0u8; FRAME_BYTES];
            for (j, r) in raw.iter_mut().enumerate() {
                for b in 0..8 {
                    if self.at(ms + (8 * j as i64 + b) * sps) as f64 > thr {
                        *r |= 0x80 >> b;
                    }
                }
            }
            let (t, len_ok) = proto::parse_frame(&raw);
            if shift == 0 || (len_ok && t.crc_ok) {
                found = Some((t, len_ok, ms));
            }
            if len_ok && t.crc_ok {
                break;
            }
        }
        let Some((f, len_ok, marker_start)) = found else {
            return;
        };
        if !len_ok {
            return;
        }
        if f.crc_ok && plus && !f.ant_plus() {
            return; // a sync-like pattern in another network's bits
        }
        if f.crc_ok && !f.ant_plus() && !self.any_net {
            return;
        }
        if !f.crc_ok {
            if plus {
                self.bad += 1;
            }
            return;
        }
        if !plus && !f.ant_plus() && f.marker == 0 {
            return;
        }
        let p_end = marker_start + FRAME_BITS * sps;
        self.skip_until_pkt = p_end;
        self.skip_until = self.skip_until.max(p_end);
        let (mut pw, mut np) = (0f64, 0);
        let mut k = self.base.max(marker_start - 8 * sps);
        while k < p_end && k < self.base + self.pb.len() as i64 {
            pw += self.pb[(k - self.base) as usize] as f64;
            np += 1;
            k += 1;
        }
        let rssi = (10.0 * (pw / np.max(1) as f64 + 1e-20).log10()) as f32;
        let snr = if var > 0.0 {
            (10.0 * (dev * dev / var).log10()) as f32
        } else {
            40.0
        };
        self.accept(&f, rssi, snr, thr, marker_start as f64 / OUT, out);
    }
}
