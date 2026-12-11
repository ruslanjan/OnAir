// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Carrier search and the decoding of one carrier.

use super::*;

impl GsmrReceiver {
    pub(super) fn carriers(&self, x: &[Complex32]) -> Vec<Carrier> {
        let fs = self.rate;
        let nfft = pow2_at((fs / 10e3) as usize);
        if nfft < 64 || x.len() < nfft * 8 {
            return Vec::new();
        }
        let p = welch(x, nfft, 300);
        let bin = fs / nfft as f64;
        let half = ((100e3 / bin).round() as usize).max(1);
        let mut w = vec![0f64; nfft];
        let mut s: f64 = p.iter().take(half + 1).map(|&v| v as f64).sum();
        for i in 0..nfft {
            w[i] = s;
            if i + half + 1 < nfft {
                s += p[i + half + 1] as f64;
            }
            if i >= half {
                s -= p[i - half] as f64;
            }
        }
        let mut srt = w.clone();
        srt.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let floor_w = srt[nfft / 4].max(1e-30);
        let edge = (half + 1).max((nfft as f64 * 0.04) as usize);
        let mut cand = Vec::new();
        for i in edge..nfft.saturating_sub(edge) {
            let v = w[i];
            if v < floor_w * 5.0 {
                continue;
            }
            let top = (1..=half).all(|k| w[i + k] <= v && w[i - k] < v);
            if !top {
                continue;
            }
            cand.push(Carrier {
                off: (i as f64 - nfft as f64 / 2.0) * bin,
                level_db: (10.0 * (v / floor_w).log10()) as f32,
                power_db: db(v / (0.375 * nfft as f64)) as f32,
            });
        }
        cand.sort_by(|a, b| {
            b.level_db
                .partial_cmp(&a.level_db)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        cand.truncate(12);
        cand
    }

    pub(super) fn median(mut v: Vec<f64>) -> f64 {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        v[v.len() / 2]
    }

    pub(super) fn decode_carrier(&self, x: &[Complex32], off: f64) -> Decoded {
        let fs = self.rate;
        let mut d = Decoded::default();
        let na = x.len().min((fs * 0.5) as usize);
        let a = channelize(x, fs, off, 0, na);
        let h = find_fcch(&a);
        if h.is_empty() {
            return d;
        }
        let mut refined = off + Self::median(h.iter().map(|f| f.freq_err_hz).collect());
        let mut s = channelize(x, fs, refined, 0, x.len());
        let mut h = find_fcch(&s);
        if h.is_empty() {
            return d;
        }
        let resid = Self::median(h.iter().map(|f| f.freq_err_hz).collect());
        refined += resid;
        if resid.abs() > 150.0 {
            s = channelize(x, fs, refined, 0, x.len());
            h = find_fcch(&s);
            if h.is_empty() {
                return d;
            }
        }
        d.cfo_hz = refined;
        h.sort_by(|p, q| {
            q.coherence
                .partial_cmp(&p.coherence)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut sch_pos = None;
        for f in h.iter().take(16) {
            let f: &FcchHit = f;
            let fcch_start = f.center - 74.0 * SPS as f64;
            let b = demod_burst(&s, fcch_start + FRAME_SAMPLES as f64, 12, &SYNC, 42);
            if !b.ok {
                continue;
            }
            let mut l78 = [0f32; 78];
            l78[..39].copy_from_slice(&b.llr[3..42]);
            l78[39..].copy_from_slice(&b.llr[106..145]);
            if let Some((bsic, fnum)) = sch_decode(&l78) {
                d.synced = true;
                d.bsic = bsic;
                d.fnum = fnum;
                d.snr_db = b.snr_db;
                sch_pos = Some(b.pos);
                break;
            }
        }
        let Some(sch_pos) = sch_pos else { return d };
        let tsc = (d.bsic & 7) as usize;
        let mut drift = 0.0;
        let fr = FRAME_SAMPLES as f64;
        d.fn0 = d.fnum as i64 - (sch_pos / fr).round() as i64;
        let fn_first = d.fnum as i64 - (sch_pos / fr).floor() as i64 - 1;
        let fn_last = d.fnum as i64 + ((s.len() as f64 - sch_pos) / fr).floor() as i64 + 1;
        for f0 in fn_first..=fn_last {
            let t51 = f0.rem_euclid(51);
            let ccch_blk = matches!(t51, 6 | 12 | 16 | 22 | 26 | 32 | 36 | 42 | 46);
            if t51 != 2 && !ccch_blk {
                continue;
            }
            let first = sch_pos + (f0 - d.fnum as i64) as f64 * fr;
            if first < -200.0 || first + 3.0 * fr + 700.0 > s.len() as f64 {
                continue;
            }
            let mut soft = [[0f32; 114]; 4];
            let mut all = true;
            for (b, v) in soft.iter_mut().enumerate() {
                let pred = first + b as f64 * fr + drift;
                let br = demod_burst(&s, pred, if b == 0 { 10 } else { 6 }, &TSC[tsc], 61);
                if !br.ok {
                    all = false;
                } else {
                    drift = br.pos - (first + b as f64 * fr);
                    v[..57].copy_from_slice(&br.llr[3..60]);
                    v[57..].copy_from_slice(&br.llr[88..145]);
                }
            }
            let l456 = xcch_deinterleave(&soft);
            let m = xcch_decode(&l456);
            if ccch_blk {
                match m {
                    Some(m) => d.ccch.add_frame(&m),
                    None if all => d.ccch.bad += 1,
                    None => {}
                }
                continue;
            }
            match m {
                Some(m) => {
                    if let Some(bc) = parse_bcch(&m) {
                        d.msgs.push(bc);
                    }
                }
                None if all => d.bad += 1,
                None => {}
            }
        }
        d
    }

    pub(super) fn process_block(&mut self, out: &mut RxOutput) {
        let x = std::mem::take(&mut self.acc);
        let sec = self.total as f64 / self.rate;
        let car = self.carriers(&x);
        self.carriers_seen.clear();
        let mut found = Vec::new();
        for c in car {
            let d = self.decode_carrier(&x, c.off);
            let tuned = if self.tuned_hz > 0.0 {
                self.tuned_hz
            } else {
                0.0
            };
            self.carriers_seen.push((
                tuned + if d.synced { d.cfo_hz } else { c.off },
                c.level_db,
                d.synced,
            ));
            if d.synced {
                found.push((c, d));
            }
        }
        self.blocks += 1;
        // A very strong base station is heard again, far weaker, on other frequencies of the capture (images of the
        // radio or of a resampler): the same station colour and the same frame number at the same instant.
        let image: Vec<bool> = found
            .iter()
            .map(|(c, d)| {
                found.iter().any(|(c2, d2)| {
                    d2.bsic == d.bsic && d2.fn0 == d.fn0 && c2.power_db > c.power_db + 35.0
                })
            })
            .collect();
        let found = found.into_iter().zip(image).filter(|f| !f.1).map(|f| f.0);
        for (c, d) in found {
            self.merge(&c, &d, sec, out);
        }
        self.cells.sort_by(|a, b| {
            b.last_sec
                .partial_cmp(&a.last_sec)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        self.cells.truncate(MAX_CELLS);
        self.tables(out);
        self.acc = x;
        self.acc.clear();
    }
}
