// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Burst analysis: the trial of each modem standard.

use super::*;

impl ModemDec {
    /// One trial: demodulate as one standard with a tone shift `off` Hz in one sideband.
    pub(super) fn trial(&self, b: &[C32], st: &Std, off: f64, sgn: f64) -> Trial {
        let mut r = Trial::default();
        let n = b.len();
        let l = ((self.rate / st.baud).round() as usize).max(4);
        let t_bit = self.rate / st.baud;
        let mut d = vec![0f32; n];
        let mut e = vec![0f32; n];
        let wm = -2.0 * PI * sgn * (st.mark + off) / self.rate;
        let ws = -2.0 * PI * sgn * (st.space + off) / self.rate;
        let (sm1, ss1) = (
            C32::new(wm.cos() as f32, wm.sin() as f32),
            C32::new(ws.cos() as f32, ws.sin() as f32),
        );
        let (mut rm, mut rs) = (C32::new(1.0, 0.0), C32::new(1.0, 0.0));
        let mut pm = vec![C32::default(); n];
        let mut ps = vec![C32::default(); n];
        for i in 0..n {
            pm[i] = b[i] * rm;
            ps[i] = b[i] * rs;
            rm *= sm1;
            rs *= ss1;
            if i & 1023 == 1023 {
                rm /= rm.norm();
                rs /= rs.norm();
            }
        }
        let (mut sm, mut ss) = (C32::default(), C32::default());
        for i in 0..n {
            sm += pm[i];
            ss += ps[i];
            if i >= l {
                sm -= pm[i - l];
                ss -= ps[i - l];
            }
            let em = sm.norm_sqr();
            let es = ss.norm_sqr();
            d[i] = (em - es) / (em + es + 1e-20);
            e[i] = em.max(es);
        }
        let mut es2: Vec<f32> = e[n.min(2 * l)..].to_vec();
        let thr = if es2.is_empty() {
            0.0
        } else {
            let k = es2.len() * 8 / 10;
            es2.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
            0.3 * es2[k]
        };
        let mut i = 2 * l;
        while i < n && d[i] < 0.5 {
            i += 1;
        }
        let (mut dsum, mut dn) = (0.0, 0);
        while i + 1 < n {
            if !(d[i - 1] >= 0.0 && d[i] < 0.0) || e[i] < thr {
                i += 1;
                continue;
            }
            let tc = (i - 1) as f64 + d[i - 1] as f64 / (d[i - 1] - d[i]) as f64;
            let mut ok = true;
            let mut v = 0u32;
            let (mut dd, mut cp) = (0.0, 0.0);
            for k in 0..=9 {
                let j = (tc + (k as f64 + 0.5) * t_bit).round() as usize;
                if j >= n || e[j] < thr {
                    ok = false;
                    break;
                }
                if k == 0 {
                    continue;
                }
                let mark = d[j] > 0.0;
                dd += d[j].abs() as f64;
                cp += e[j] as f64;
                if k <= 8 {
                    if mark {
                        v |= 1 << (k - 1);
                    }
                } else if !mark {
                    r.ferr += 1;
                    ok = false;
                }
            }
            if ok {
                r.bytes.push(v as u8);
                dsum += dd / 9.0;
                dn += 1;
                r.cap += cp;
                i = (tc + 9.0 * t_bit).round() as usize;
            } else {
                i = ((tc + t_bit).round() as usize).max(i + 1);
            }
        }
        r.decisive = if dn > 0 { dsum / dn as f64 } else { 0.0 };
        r
    }
    pub(super) fn analyse(&mut self, b: &[C32], dur: f64, out: &mut Sink) {
        const N: usize = 1024;
        let bh = self.rate / N as f64;
        let mut psd = vec![0f64; N];
        let mut segs = 0;
        let mut a = vec![C32::default(); N];
        let mut o = 0;
        while o + N <= b.len() {
            for i in 0..N {
                a[i] = b[o + i] * (0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos()) as f32;
            }
            fftx(&mut a);
            for k in 0..N {
                psd[k] += a[k].norm_sqr() as f64;
            }
            segs += 1;
            o += N / 2;
        }
        if segs < 2 {
            return;
        }
        let fof = |k: usize| if k < N / 2 { k as f64 } else { k as f64 - N as f64 } * bh;
        let mut pw = [0f64; 2];
        let mut nbs = [0f64; 2];
        let mut nz = Vec::new();
        for k in 0..N {
            let f = fof(k);
            let af = f.abs();
            if (600.0..=2700.0).contains(&af) {
                let s = if f > 0.0 { 0 } else { 1 };
                pw[s] += psd[k];
                nbs[s] += 1.0;
            }
            if (3050.0..=3400.0).contains(&af) {
                nz.push(psd[k]);
            }
        }
        if nz.len() < 8 {
            return;
        }
        let m = nz.len() / 2;
        nz.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let kk = (0.7 * segs as f64).max(1.0);
        let noise = (nz[m] / (1.0 - 1.0 / (9.0 * kk)).powi(3).max(0.5)).max(1e-30);
        let ex = [
            (pw[0] - noise * nbs[0]).max(0.0),
            (pw[1] - noise * nbs[1]).max(0.0),
        ];
        let in_band = pw[0] + pw[1];
        if ex[0] + ex[1] < 0.5 * noise * (2100.0 / bh) {
            return;
        }
        let pol = if ex[0] >= ex[1] { 0 } else { 1 };
        if ex[1 - pol] > 0.25 * ex[pol] {
            return;
        }
        let sgn = if pol == 0 { 1.0 } else { -1.0 };
        let stds: Vec<Std> = if self.custom {
            let baud = self.custom_baud.clamp(10.0, 9600.0);
            let shift = self.custom_shift.clamp(10.0, 2000.0);
            vec![Std {
                name: format!("Custom FSK, {baud:.0} baud, {shift:.0} Hz shift"),
                mark: 1700.0 - shift / 2.0,
                space: 1700.0 + shift / 2.0,
                baud,
            }]
        } else {
            STANDARDS
                .iter()
                .map(|s| Std {
                    name: s.0.into(),
                    mark: s.1,
                    space: s.2,
                    baud: s.3,
                })
                .collect()
        };
        let mut pick: Option<usize> = None;
        let (mut best_score, mut best_off) = (0.0, 0.0);
        let mut best_t = Trial::default();
        for (k, st) in stds.iter().enumerate() {
            let mut off = -40.0;
            while off <= 40.0 {
                let half_w = 0.5 * st.baud + 40.0;
                let (mut nm, mut nsp, mut bm, mut bsp) = (0.0, 0.0, 0.0, 0.0);
                for q in 0..N {
                    let f = sgn * fof(q);
                    if f > 0.0 {
                        if (f - (st.mark + off)).abs() < half_w {
                            nm += psd[q];
                            bm += 1.0;
                        }
                        if (f - (st.space + off)).abs() < half_w {
                            nsp += psd[q];
                            bsp += 1.0;
                        }
                    }
                }
                let nm = (nm - noise * bm).max(0.0);
                let nsp = (nsp - noise * bsp).max(0.0);
                if nm >= 0.06 * ex[pol] && nsp >= 0.06 * ex[pol] && nm + nsp >= 0.6 * ex[pol] {
                    let t = self.trial(b, st, off, sgn);
                    if t.bytes.len() >= 4
                        && t.ferr <= (0.15 * t.bytes.len() as f64) as i32
                        && t.decisive >= 0.45
                        && t.cap > best_score
                    {
                        best_score = t.cap;
                        pick = Some(k);
                        best_off = off;
                        best_t = t;
                    }
                }
                off += 10.0;
            }
        }
        let Some(pick) = pick else { return };
        let st = &stds[pick];
        let c0 = best_off;
        let mut off = c0 - 8.0;
        while off <= c0 + 8.0 {
            let t = self.trial(b, st, off, sgn);
            if t.bytes.len() >= best_t.bytes.len() && t.cap > best_score {
                best_score = t.cap;
                best_off = off;
                best_t = t;
            }
            off += 2.0;
        }
        let off = best_off;
        let bytes = &best_t.bytes;
        let r = Res {
            ok: true,
            negative: pol == 1,
            std: st.name.clone(),
            mark: st.mark + off,
            space: st.space + off,
            offset: off,
            dur,
            nbytes: bytes.len(),
            frame_err: best_t.ferr.max(0),
        };
        self.n_msg += 1;
        let mut hex = String::new();
        let mut asc = String::new();
        for &c in bytes.iter().take(48) {
            hex += &format!("{c:02X} ");
            asc.push(if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            });
        }
        if bytes.len() > 48 {
            hex += "...";
            asc += "...";
        }
        let all_hex: String = bytes.iter().map(|c| format!("{c:02X}")).collect();
        out.good(0.0, off);
        out.row_with(
            "Message",
            st.name.clone(),
            format!(
                "{} bytes: {hex}| {asc} | tones {:.0} / {:.0} Hz ({} sideband, offset {off:+.0} Hz), {} framing errors, {dur:.1} s",
                bytes.len(),
                r.mark,
                r.space,
                if r.negative { "lower" } else { "upper" },
                r.frame_err
            ),
            to_db((in_band / noise / (2100.0 / bh)) as f32),
            vec![("bytes_hex".into(), all_hex)],
        );
        self.res = r;
    }
}
