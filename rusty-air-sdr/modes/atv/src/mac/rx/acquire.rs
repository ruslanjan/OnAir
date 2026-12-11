// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MacRx {
    pub fn new(id: ModeId, fs: f64) -> MacRx {
        let mut ptab = vec![0f32; PHASES * TAPS];
        let fc = (9.5e6f64).min(0.48 * fs) / fs;
        for p in 0..PHASES {
            let fr = p as f64 / PHASES as f64;
            let mut row = [0f64; TAPS];
            let mut s = 0.0;
            for (t, r) in row.iter_mut().enumerate() {
                let tau = (t as f64 - (TAPS as f64 / 2.0 - 1.0)) - fr;
                *r = 2.0 * fc * sinc(2.0 * fc * tau) * kaiser(tau / (TAPS as f64 / 2.0 + 0.5), 5.0);
                s += *r;
            }
            for t in 0..TAPS {
                ptab[p * TAPS + t] = (row[t] / s) as f32;
            }
        }
        let mut deem = de_emphasis(fs);
        deem.settle(0.0);
        MacRx {
            id,
            fs,
            prev: Complex32::new(1.0, 0.0),
            deem,
            invert: false,
            hz_scale: (fs / (2.0 * PI) / DEV_HZ_PER_V) as f32,
            buf: Vec::new(),
            base: 0,
            ptab,
            mode: Mode::Search,
            variant: Variant::D2,
            o: 0.0,
            step: fs / CLOCK_HZ,
            step_nom: fs / CLOCK_HZ,
            scan_from: 0,
            line_no: None,
            fsw_mismatch: 0,
            gain: 1.0,
            clamp_off: 0.0,
            eye_err: 0.0,
            eye_n: 0,
            lsw_ok_win: 0,
            lsw_win: 0,
            lsw_bad_run: 0,
            last_fsw_line: -100_000,
            line_counter: 0,
            black: 0.0,
            white: 1.0,
            calib: false,
            luma: vec![0.0; (LINES + 1) * LUMA_N],
            chroma: vec![0.5; (LINES + 1) * CHROMA_N],
            have_line: vec![false; LINES + 1],
            pk: [vec![0; PACKET_BITS], vec![0; PACKET_BITS]],
            pk_fill: [0; 2],
            pk_count: [0; 2],
            si: SiAssembler::default(),
            sound_addr: None,
            ecm_addr: None,
            sound_from_si: false,
            sound_cand: BTreeMap::new(),
            last_sound_ci: None,
            j17: {
                let (w1, w2) = (3000.0, 3000.0 * 75f64.sqrt());
                Iir1::shelf(w2 / (2.0 * PI), w1 / (2.0 * PI), 75f64.sqrt(), 32000.0)
            },
            aud: Vec::new(),
            rs: AudioResampler::with_passband(32000.0, 48000.0, 0.45),
            accm: false,
            vconf_wide: None,
            ca_byte: None,
            info: MacInfo::default(),
            frame_n: 0,
            level_db: -120.0,
            decodes: 0,
            pending: Vec::new(),
            images: Vec::new(),
            scratch: Vec::new(),
            tbl_t: 0.0,
            t: 0.0,
        }
    }

    pub(super) fn total(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    pub(super) fn at(&self, x: f64) -> f32 {
        if !x.is_finite() {
            return 0.5;
        }
        let fl = x.floor();
        let mut i0 = fl as i64;
        let mut ph = ((x - fl) * PHASES as f64 + 0.5) as usize;
        if ph >= PHASES {
            ph = 0;
            i0 += 1;
        }
        let s = i0 - TAPS as i64 / 2 + 1 - self.base;
        if s < 0 || s + TAPS as i64 > self.buf.len() as i64 {
            return 0.5;
        }
        let b = &self.buf[s as usize..s as usize + TAPS];
        let h = &self.ptab[ph * TAPS..(ph + 1) * TAPS];
        h.iter().zip(b).map(|(a, b)| a * b).sum()
    }

    pub(super) fn raw(&self, x: f64) -> f32 {
        let i = x.round() as i64 - self.base;
        if i >= 0 && i < self.buf.len() as i64 {
            self.buf[i as usize]
        } else {
            0.5
        }
    }

    pub(super) fn acquire(&mut self) -> bool {
        let line_len = LINE_SAMPLES as f64 * self.step;
        let need = ((ACQ_LINES + 2) as f64 * line_len) as i64 + 64;
        if self.scan_from < self.base + 64 {
            self.scan_from = self.base + 64;
        }
        if self.total() - self.scan_from < need {
            return false;
        }
        let a = self.scan_from as f64 + 16.0;
        let step = self.step;
        let mut th = 0f64;
        let mut thn = 0;
        for l in (0..ACQ_LINES).step_by(3) {
            for s in (0..LINE_SAMPLES).step_by(7) {
                th += (self.raw(a + (l * LINE_SAMPLES + s) as f64 * step) - 0.5).abs() as f64;
                thn += 1;
            }
        }
        let th = (th / thn.max(1) as f64) as f32;
        const PAD: i64 = 8;
        let mut q = vec![0f32; LINE_SAMPLES + 2 * PAD as usize];
        let mut acc = vec![vec![vec![0f64; LINE_SAMPLES]; 2]; 2];
        let vs = [Variant::D2, Variant::D];
        let offs: Vec<[i64; 6]> = vs
            .iter()
            .map(|v| std::array::from_fn(|b| v.bit_sample(b + 1)))
            .collect();
        let tm: [f32; 6] = std::array::from_fn(|b| if lsw_bit(true, b) == 1 { 1.0 } else { -1.0 });
        for l in 0..ACQ_LINES {
            let lb = a + l as f64 * line_len;
            for s in -PAD..LINE_SAMPLES as i64 + PAD {
                q[(s + PAD) as usize] = (self.raw(lb + s as f64 * step) - 0.5).abs() - th;
            }
            let sg = if l & 1 == 1 { -1.0 } else { 1.0 };
            let half = usize::from(l >= ACQ_LINES / 2);
            for v in 0..2 {
                let of = &offs[v];
                let ac = &mut acc[v][half];
                for (k, x) in ac.iter_mut().enumerate() {
                    let base = k as i64 + PAD;
                    let mut c = 0f32;
                    for b in 0..6 {
                        c += tm[b] * q[(base + of[b]) as usize];
                    }
                    *x += sg * c as f64;
                }
            }
        }
        let n = LINE_SAMPLES;
        let (mut best_ratio, mut best_k, mut best_v) = (0f64, 0usize, 0usize);
        for v in 0..2 {
            let (mut mx, mut mean, mut km) = (0f64, 0f64, 0);
            for k in 0..n {
                let mut vb = 0f64;
                for d in -3i64..=3 {
                    vb = vb.max(acc[v][1][((k as i64 + d).rem_euclid(n as i64)) as usize].abs());
                }
                let x = acc[v][0][k].abs() + vb;
                mean += x;
                if x > mx {
                    mx = x;
                    km = k;
                }
            }
            mean /= n as f64;
            let r = mx / (mean + 1e-9);
            if r > best_ratio {
                best_ratio = r;
                best_k = km;
                best_v = v;
            }
        }
        if best_ratio < 5.0 {
            self.scan_from += (ACQ_LINES as f64 * line_len) as i64;
            return true;
        }
        let peak = |v: &[f64], around: usize| -> f64 {
            let (mut km, mut mx) = (around, -1f64);
            for d in -4i64..=4 {
                let k = ((around as i64 + d).rem_euclid(n as i64)) as usize;
                if v[k].abs() > mx {
                    mx = v[k].abs();
                    km = k;
                }
            }
            let y0 = v[(km + n - 1) % n].abs();
            let y2 = v[(km + 1) % n].abs();
            let den = y0 - 2.0 * mx + y2;
            let mut k = km as f64
                + if den < 0.0 {
                    0.5 * (y0 - y2) / den
                } else {
                    0.0
                };
            if k - around as f64 > n as f64 / 2.0 {
                k -= n as f64;
            }
            if around as f64 - k > n as f64 / 2.0 {
                k += n as f64;
            }
            k
        };
        let ka = peak(&acc[best_v][0], best_k);
        let kb = peak(&acc[best_v][1], best_k);
        let drift = (kb - ka) / (ACQ_LINES / 2) as f64;
        if drift.abs() < 0.3 {
            self.step *= 1.0 + drift / n as f64;
            best_k = ((0.5 * (ka + kb) + 0.5 * drift).round() as i64).rem_euclid(n as i64) as usize;
        }
        let v = vs[best_v];
        let nb = v.burst_bits();
        let lm = ACQ_LINES / 2;
        let line_len2 = LINE_SAMPLES as f64 * self.step;
        let pos = |l: usize, fr: f64, i: usize| -> f64 {
            a + l as f64 * line_len2 - lm as f64 * (line_len2 - line_len)
                + (best_k as f64 + fr + v.bit_sample(i) as f64) * self.step
        };
        let (mut m1, mut n1) = (0f64, 0);
        for l in lm..lm + 8 {
            for i in 1..=nb {
                m1 += (self.at(pos(l, 0.0, i)) - 0.5).abs() as f64;
                n1 += 1;
            }
        }
        m1 /= n1.max(1) as f64;
        let (mut amp, mut an) = (0f64, 0);
        for l in lm..lm + 8 {
            for i in 1..=nb {
                let x = (self.at(pos(l, 0.0, i)) - 0.5).abs() as f64;
                if x > m1 {
                    amp += x;
                    an += 1;
                }
            }
        }
        let amp = (amp / an.max(1) as f64).max(0.05);
        let (mut best_d, mut best_frac) = (f64::MAX, 0.0);
        for fi in -4..=4 {
            let fr = fi as f64 * 0.125;
            let mut dsum = 0.0;
            for l in lm..lm + 8 {
                for i in 7..=nb {
                    let y = (self.at(pos(l, fr, i)) - 0.5).abs() as f64 / amp;
                    dsum += y.min((y - 1.0).abs());
                }
            }
            if dsum < best_d {
                best_d = dsum;
                best_frac = fr;
            }
        }
        self.variant = v;
        self.o = a + lm as f64 * line_len + (best_k as f64 + best_frac) * self.step;
        self.gain = (amp / DATA_AMP as f64) as f32;
        self.mode = Mode::Track;
        self.line_no = None;
        self.fsw_mismatch = 0;
        self.lsw_bad_run = 0;
        self.pk_fill = [0; 2];
        self.pk_count = [0; 2];
        true
    }

    pub(super) fn val(&self, s: f64) -> f32 {
        (self.at(self.o + s * self.step) - 0.5 - self.clamp_off) / self.gain + 0.5
    }
}
