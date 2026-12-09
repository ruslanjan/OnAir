// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl NicamRx {
    pub fn new(fs: f64, carrier: f64, wide: bool) -> NicamRx {
        let dc = Downconv::new(fs, carrier, 0.8);
        let fs1 = dc.out_rate;
        let mut r = NicamRx {
            dc,
            sps: fs1 / NICAM_RATE,
            mf: Vec::new(),
            wide,
            hist: Vec::new(),
            m: Vec::new(),
            a: Vec::new(),
            pos: 4.0,
            s_prev: Complex32::new(1.0, 0.0),
            have_prev: false,
            freq: 0.0,
            amp: 0.0,
            theta: 0.0,
            prbs: nicam_prbs(),
            bits: Vec::new(),
            head: 0,
            locked: false,
            misses: 0,
            frame_no: 0,
            last_c0: -1,
            c0_run: 0,
            mode3_run: 0,
            bad_lock: false,
            abs_bits: 0,
            lock_phase: 0,
            rejected: Vec::new(),
            em: [J17::default(); 2],
            last: [0; 2],
            rs: [
                AudioResampler::new(32_000.0, 48_000.0),
                AudioResampler::new(32_000.0, 48_000.0),
            ],
            a32: [Vec::new(), Vec::new()],
            st: NicamStatus {
                mode: -1,
                ..Default::default()
            },
        };
        r.design();
        r
    }
    pub(super) fn design(&mut self) {
        let b = if self.wide { 1.0 } else { 0.4 };
        let half = (4.0 * self.sps).ceil() as i64;
        let mut e = 0.0;
        let mut v: Vec<f64> = (-half..=half)
            .map(|i| rrc(i as f64 / self.sps, b))
            .collect();
        for x in &v {
            e += x * x;
        }
        let g = 1.0 / e.sqrt();
        v.iter_mut().for_each(|x| *x *= g);
        self.mf = v.into_iter().map(|x| x as f32).collect();
        self.hist = vec![Complex32::new(0.0, 0.0); self.mf.len() - 1];
    }
    pub fn set_carrier(&mut self, hz: f64, wide: bool) {
        self.dc.set_carrier(hz);
        if wide != self.wide {
            self.wide = wide;
            self.design();
        }
    }
    pub fn reset(&mut self) {
        let wide = self.wide;
        self.dc.reset();
        self.m.clear();
        self.pos = 4.0;
        self.have_prev = false;
        self.freq = 0.0;
        self.amp = 0.0;
        self.theta = 0.0;
        self.bits.clear();
        self.head = 0;
        self.abs_bits = 0;
        self.rejected.clear();
        self.locked = false;
        self.misses = 0;
        self.frame_no = 0;
        self.last_c0 = -1;
        self.st = NicamStatus {
            mode: -1,
            ..Default::default()
        };
        self.wide = !wide;
        self.set_carrier(self.dc.carrier, wide);
        for r in &mut self.rs {
            r.reset();
        }
    }
    pub fn audio_valid(&self) -> bool {
        let s = &self.st;
        s.locked && s.frames > 40 && s.error_rate < 0.15 && (0..=2).contains(&s.mode)
    }

    pub(super) fn decode_frame(
        &mut self,
        f: &[u8],
        dual: usize,
        l: &mut Vec<f32>,
        r: &mut Vec<f32>,
    ) {
        let mut s = [0u8; 720];
        for k in 0..720 {
            s[k] = f[8 + k] ^ self.prbs[k];
        }
        let (c0, c1, c2, c3) = (s[0] as i32, s[1], s[2], s[3]);
        if self.last_c0 == 0 && c0 == 1 {
            self.frame_no = 1;
        } else if self.frame_no > 0 {
            self.frame_no = self.frame_no % 16 + 1;
        }
        if c0 == self.last_c0 {
            self.c0_run += 1;
        } else {
            self.c0_run = 1;
        }
        if self.c0_run > 9 {
            self.bad_lock = true;
        }
        self.last_c0 = c0;
        let mode = if c3 != 0 {
            3
        } else {
            match (c1, c2) {
                (0, 0) => 0,
                (0, 1) => 1,
                (1, 0) => 2,
                _ => 3,
            }
        };
        self.st.mode = mode;
        self.st.frames += 1;
        self.mode3_run = if mode == 3 { self.mode3_run + 1 } else { 0 };
        if self.mode3_run >= 8 {
            self.bad_lock = true;
        }
        if mode == 3 || self.frame_no == 0 {
            return;
        }
        let mut fb = [0u8; 704];
        for t in 0..704 {
            fb[interleaved(t)] = s[16 + t];
        }
        let mut val = [0u32; 64];
        let mut par = [0u8; 64];
        for w in 0..64 {
            let mut v = 0u32;
            for b in 0..10 {
                v |= (fb[11 * w + b] as u32) << b;
            }
            val[w] = v;
            par[w] = fb[11 * w + 10] ^ parity6(v);
        }
        let mut sf = [[0u8; 3]; 2];
        let mut rb = [0u8; 64];
        for blk in 0..2 {
            for q in 0..3 {
                let idx = |j: usize| {
                    if mode == 0 {
                        2 * q + blk + 6 * j
                    } else {
                        blk * 27 + q + 3 * j
                    }
                };
                let ones: u32 = (0..9).map(|j| par[idx(j)] as u32).sum();
                sf[blk][q] = (ones >= 5) as u8;
                for j in 0..9 {
                    rb[idx(j)] = sf[blk][q];
                }
            }
        }
        let shift = [
            shift_from_sf(sf[0][0] << 2 | sf[0][1] << 1 | sf[0][2]),
            shift_from_sf(sf[1][0] << 2 | sf[1][1] << 1 | sf[1][2]),
        ];
        let mut out = [0i16; 64];
        let mut ok = [false; 64];
        let mut bad = 0;
        for w in 0..64 {
            ok[w] = par[w] == rb[w];
            let blk = if mode == 0 { w & 1 } else { (w >= 32) as usize };
            let v = if val[w] >= 512 {
                val[w] as i32 - 1024
            } else {
                val[w] as i32
            };
            out[w] = (v << shift[blk]) as i16;
            self.st.samples += 1;
            if !ok[w] {
                self.st.parity_bad += 1;
                bad += 1;
            }
        }
        self.st.error_rate += (bad as f32 / 64.0 - self.st.error_rate) * 0.02;
        self.a32[0].clear();
        self.a32[1].clear();
        if mode == 0 {
            for k in 0..32 {
                for ch in 0..2 {
                    let w = 2 * k + ch;
                    let a = if ok[w] { out[w] } else { self.last[ch] };
                    self.last[ch] = a;
                    let y = self.em[ch].de(a as f32 / 8192.0);
                    self.a32[ch].push(y);
                }
            }
        } else {
            let m1 = self.frame_no & 1 == 1;
            let want = if mode == 2 || dual == 0 { m1 } else { !m1 };
            if !want {
                return;
            }
            for k in 0..64 {
                let a = if ok[k] { out[k] } else { self.last[0] };
                self.last[0] = a;
                let y = self.em[0].de(a as f32 / 8192.0);
                self.a32[0].push(y);
                self.a32[1].push(y);
            }
        }
        let mut o = Vec::new();
        self.rs[0].process(&self.a32[0], &mut o);
        l.extend_from_slice(&o);
        self.rs[1].process(&self.a32[1], &mut o);
        r.extend_from_slice(&o);
    }

    pub(super) fn faw_errors(p: &[u8]) -> usize {
        p.iter().zip(FAW.iter()).filter(|(a, b)| a != b).count()
    }

    pub(super) fn push_bit(&mut self, b: u8, dual: usize, l: &mut Vec<f32>, r: &mut Vec<f32>) {
        self.bits.push(b);
        self.abs_bits += 1;
        let have = self.bits.len() - self.head;
        if self.locked {
            if have >= 728 {
                let f: Vec<u8> = self.bits[self.head..self.head + 728].to_vec();
                if Self::faw_errors(&f[..8]) <= 1 {
                    self.misses = 0;
                    self.decode_frame(&f, dual, l, r);
                } else {
                    self.misses += 1;
                    if self.misses >= 4 {
                        self.bad_lock = true;
                    }
                }
                self.head += 728;
                if self.bad_lock {
                    if self.misses < 4 {
                        self.rejected.push(self.lock_phase);
                        if self.rejected.len() > 12 {
                            self.rejected.remove(0);
                        }
                    }
                    self.bad_lock = false;
                    self.locked = false;
                    self.st.locked = false;
                    self.st.mode = -1;
                    self.frame_no = 0;
                    self.last_c0 = -1;
                    self.c0_run = 0;
                    self.mode3_run = 0;
                    self.misses = 0;
                    self.head = self.bits.len();
                }
            }
        } else if have >= 2 * 728 + 8 {
            let at = self.bits.len() - (2 * 728 + 8);
            let phase = (self.abs_bits - (2 * 728 + 8)) % 728;
            let fa = !self.rejected.contains(&phase)
                && Self::faw_errors(&self.bits[at..at + 8]) == 0
                && Self::faw_errors(&self.bits[at + 728..at + 736]) == 0
                && Self::faw_errors(&self.bits[at + 1456..at + 1464]) == 0;
            if fa {
                self.lock_phase = phase;
                self.locked = true;
                self.misses = 0;
                self.st.locked = true;
                self.st.frames = 0;
                self.st.samples = 0;
                self.st.parity_bad = 0;
                self.st.error_rate = 0.0;
                self.head = at;
                self.frame_no = 0;
                self.last_c0 = -1;
                self.em = [J17::default(); 2];
                while self.bits.len() - self.head >= 728 {
                    let f: Vec<u8> = self.bits[self.head..self.head + 728].to_vec();
                    self.decode_frame(&f, dual, l, r);
                    self.head += 728;
                }
            } else if have > 4000 {
                self.head = self.bits.len() - 2 * 728 - 8;
            }
        }
        if self.head > 8192 {
            self.bits.drain(..self.head);
            self.head = 0;
        }
    }

    pub(super) fn cubic(v: &[Complex32], x: f64) -> Complex32 {
        let i = x.floor() as usize;
        let f = (x - i as f64) as f32;
        let (y0, y1, y2, y3) = (v[i - 1], v[i], v[i + 1], v[i + 2]);
        let c0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
        let c1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
        let c2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
        let c3 = (f + 1.0) * f * (f - 1.0) / 6.0;
        y0 * c0 + y1 * c1 + y2 * c2 + y3 * c3
    }

    /// Appends 48 kHz audio: stereo left/right, or the chosen mono channel on both.
    pub fn process(&mut self, x: &[Complex32], dual: usize, l: &mut Vec<f32>, r: &mut Vec<f32>) {
        let mut a = std::mem::take(&mut self.a);
        self.dc.process(x, &mut a);
        // matched filter
        let nt = self.mf.len();
        for &z in &a {
            self.hist.push(z);
            let w = &self.hist[self.hist.len() - nt..];
            let (mut ar, mut ai) = (0f32, 0f32);
            for (h, s) in self.mf.iter().zip(w) {
                ar += h * s.re;
                ai += h * s.im;
            }
            self.m.push(Complex32::new(ar, ai));
        }
        let keep = nt - 1;
        if self.hist.len() > 4 * keep + 4096 {
            let d = self.hist.len() - keep;
            self.hist.drain(..d);
        }
        self.a = a;
        let sps = self.sps;
        let half = sps / 2.0;
        let (kp, ki) = (0.01, 0.00003);
        while self.pos >= 3.0 && self.pos + 3.0 < self.m.len() as f64 {
            let s0 = Self::cubic(&self.m, self.pos);
            let mid = Self::cubic(&self.m, self.pos - half);
            let ab = s0.norm() as f64;
            self.amp = if self.amp > 0.0 {
                self.amp + (ab - self.amp) * 0.002
            } else {
                ab
            };
            let g = 1.0 / self.amp.max(1e-9) as f32;
            let s = s0 * g;
            let mid = mid * g;
            if self.have_prev {
                let d = s - self.s_prev;
                let e = ((d.re * mid.re + d.im * mid.im) as f64).clamp(-1.0, 1.0);
                self.freq = (self.freq + ki * e).clamp(-0.3, 0.3);
                self.pos += sps * (1.0 - (kp * e + self.freq) / 4.0);
                let dd = s * self.s_prev.conj();
                let ang = (dd.im as f64).atan2(dd.re as f64) - self.theta;
                let q = (ang / (PI / 2.0)).round();
                let res = ang - q * (PI / 2.0);
                self.theta = (self.theta + 0.0005 * res).clamp(-0.6, 0.6);
                let k = (q as i64).rem_euclid(4);
                let (b0, b1) = match k {
                    0 => (0, 0),
                    3 => (0, 1),
                    1 => (1, 0),
                    _ => (1, 1),
                };
                self.push_bit(b0, dual, l, r);
                self.push_bit(b1, dual, l, r);
            } else {
                self.pos += sps;
            }
            self.s_prev = s;
            self.have_prev = true;
        }
        let drop = self.pos.floor() as i64 - 6;
        if drop > 4096 {
            self.m.drain(..drop as usize);
            self.pos -= drop as f64;
        }
    }
}
