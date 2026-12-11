// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DJI drone receiver (port of `core/src/dji/dji_rx.cpp`). Receive only; the encrypted video link is never decoded.
//
// A power envelope in 10 us steps against a running noise floor cuts the input into bursts. Each burst's spectrum (1024-point
// FFTs, the idle noise spectrum taken off) gives up to three signals 3 MHz or wider; each is mixed to the centre, resampled to
// 15.36 Msps (30.72 for a wide one), its on-time measured and its cyclic-prefix correlation (OFDM-likeness at 15 kHz spacing)
// taken. Bursts are gathered into tracks by frequency and width, and a track is classified from its width, burst period,
// duty cycle and OFDM-likeness as OcuSync-like, Lightbridge-like or unknown wideband OFDM: a guess from the signal's shape,
// with a confidence. A burst of DroneID's length and width is handed to the DroneID receiver (proto.rs): when its two
// Zadoff-Chu symbols are found and the CRC-24 holds, the drone's serial number, position, home point and pilot position are
// read as sent in the clear.

use super::*;

impl DjiReceiver {
    pub(super) fn copy_out(&self, from: u64, n: usize) -> Vec<Complex32> {
        let r = self.ring.len() as u64;
        (0..n as u64)
            .map(|i| self.ring[((from + i) % r) as usize])
            .collect()
    }

    pub(super) fn process_bin(&mut self, p: f64, end: u64) {
        if !self.nf_ready {
            self.warm.push(p);
            if self.warm.len() >= 64 {
                self.warm.sort_by(f64::total_cmp);
                let h = self.warm.len() / 2;
                self.nf = self.warm[..h].iter().sum::<f64>() / h as f64 * 1.1;
                self.nf_ready = true;
            }
            return;
        }
        let bl = self.bin_len as u64;
        if !self.in_burst {
            if p > self.nf * 2.5 {
                self.in_burst = true;
                self.off_bins = 0;
                self.burst_start = end.saturating_sub(bl);
            } else if p < self.nf * 0.6 {
                self.nf += 0.2 * (p - self.nf);
            } else if p < self.nf * 1.6 {
                self.nf += 0.01 * (p - self.nf);
            } else {
                self.nf += 1e-4 * (p - self.nf);
            }
        } else {
            if p < self.nf * 1.8 {
                self.off_bins += 1;
            } else {
                self.off_bins = 0;
            }
            if self.off_bins >= 3 {
                self.in_burst = false;
                let e = end.saturating_sub(3 * bl);
                if e > self.burst_start + 2 * bl {
                    self.pending.push_back((self.burst_start, e));
                }
            } else if (end - self.burst_start) as f64 > MAX_BURST_SEC * self.fs {
                // a continuous signal: close it, and take it for the floor from now on
                self.in_burst = false;
                self.pending.push_back((self.burst_start, end));
                self.nf = self.nf.max(p * 0.9);
            }
        }
        if self.nf <= 0.0 {
            self.nf = 1e-20;
        }
    }

    pub(super) fn noise_block(&mut self) {
        if self.in_burst || !self.pending.is_empty() || !self.nf_ready {
            return;
        }
        if self.total < self.next_noise_at || self.total < PSD as u64 {
            return;
        }
        self.next_noise_at = self.total + (0.0005 * self.fs) as u64;
        let mut blk = self.copy_out(self.total - PSD as u64, PSD);
        let p: f64 = blk.iter().map(|v| f64::from(v.norm_sqr())).sum();
        if p / PSD as f64 > self.nf * 1.5 {
            return;
        }
        for (v, h) in blk.iter_mut().zip(&self.hann) {
            *v *= *h;
        }
        self.fft.forward(&mut blk);
        let a = if self.noise_blocks < 16 {
            1.0 / f64::from(self.noise_blocks + 1)
        } else {
            0.05
        };
        for (np, v) in self.noise_psd.iter_mut().zip(&blk) {
            *np += a * (f64::from(v.norm_sqr()) - *np);
        }
        self.noise_blocks += 1;
    }

    /// The signals in a burst's spectrum: (offset Hz, width Hz, clipped), up to three, strongest first.
    pub(super) fn measure(
        &mut self,
        seg: &[Complex32],
        n0: usize,
        n1: usize,
    ) -> Vec<(f64, f64, bool)> {
        let mut out = Vec::new();
        if self.noise_blocks < 8 || seg.len() < PSD {
            return out;
        }
        let mut pw = vec![0f64; PSD];
        let mut nseg = 0;
        let (mut a, mut b) = (n0 as i64 + 8, n1 as i64 - 8);
        if b - a < PSD as i64 {
            let mid = (a + b) / 2;
            a = mid - PSD as i64 / 2;
            b = a + PSD as i64;
        }
        a = a.min(seg.len() as i64 - PSD as i64).max(0);
        b = (seg.len() as i64).min(b.max(a + PSD as i64));
        let mut s = a;
        while s + PSD as i64 <= b && nseg < 48 {
            let mut blk: Vec<Complex32> = (0..PSD)
                .map(|i| seg[s as usize + i] * self.hann[i])
                .collect();
            self.fft.forward(&mut blk);
            for (p, v) in pw.iter_mut().zip(&blk) {
                *p += f64::from(v.norm_sqr());
            }
            nseg += 1;
            s += PSD as i64 / 2;
        }
        if nseg == 0 {
            return out;
        }
        let e: Vec<f64> = (0..PSD)
            .map(|k| {
                let src = (k + PSD / 2) % PSD;
                (pw[src] / f64::from(nseg) - self.noise_psd[src]).max(0.0)
            })
            .collect();
        let hw = 8usize;
        let mut sm = vec![0f64; PSD];
        let mut run = 0.0;
        for k in 0..PSD + hw {
            if k < PSD {
                run += e[k];
            }
            if k > 2 * hw {
                run -= e[k - 2 * hw - 1];
            }
            if k >= hw && k - hw < PSD {
                sm[k - hw] = run / (2 * hw + 1) as f64;
            }
        }
        let mut sorted = sm.clone();
        sorted.sort_by(f64::total_cmp);
        let l = sorted[(PSD as f64 * 0.97) as usize];
        if l <= 0.0 {
            return out;
        }
        let thr = l * 0.1;
        // clusters of bins above the threshold, gaps of up to 24 bins bridged
        let mut cl: Vec<(usize, usize, f64)> = Vec::new();
        let mut cur: Option<(usize, usize, f64)> = None;
        for k in 0..PSD {
            if sm[k] > thr {
                if let Some(c) = cur
                    && k - c.1 > 24
                {
                    cl.push(c);
                    cur = None;
                }
                let c = cur.get_or_insert((k, k, 0.0));
                c.1 = k;
                c.2 += sm[k];
            }
        }
        if let Some(c) = cur {
            cl.push(c);
        }
        cl.sort_by(|x, y| y.2.total_cmp(&x.2));
        let bin_w = self.fs / PSD as f64;
        for (ca, cb, _) in cl {
            if out.len() >= 3 {
                break;
            }
            let bw = (cb - ca + 1) as f64 * bin_w;
            if bw < MIN_BW_MHZ * 1e6 {
                continue;
            }
            let off = ((ca + cb) as f64 / 2.0 - (PSD / 2) as f64) * bin_w;
            out.push((off, bw, ca <= 6 || cb >= PSD - 7));
        }
        out
    }

    pub(super) fn associate(&mut self, off: f64, bw: f64, t: f64) -> usize {
        let mut best = None;
        let mut bd = 1e18;
        for (i, k) in self.tracks.iter().enumerate() {
            let r = bw / (k.bw_mhz * 1e6).max(1.0);
            let d = (k.offset_hz - off).abs();
            if d < 1.5e6 && r > 0.7 && r < 1.43 && d < bd {
                bd = d;
                best = Some(i);
            }
        }
        if let Some(i) = best {
            return i;
        }
        if self.tracks.len() >= TRACKS_MAX
            && let Some(old) = self
                .tracks
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|x| x.0)
        {
            self.tracks.remove(old);
        }
        self.tracks.push(Track {
            id: self.next_track_id,
            first_sec: t,
            ..Track::default()
        });
        self.next_track_id += 1;
        self.tracks.len() - 1
    }

    pub(super) fn classify(k: &mut Track, center_hz: f64) {
        let n = k.obs.len();
        k.period_ms = 0.0;
        k.period_q = 0.0;
        k.duty = 0.0;
        k.dur_us = median(k.obs.iter().map(|o| o.1).collect()) * 1e6;
        k.ofdm = median(k.obs.iter().map(|o| f64::from(o.2)).collect()) as f32;
        if n >= 3 {
            let d: Vec<f64> = (1..n).map(|i| k.obs[i].0 - k.obs[i - 1].0).collect();
            let m = median(d.clone());
            let good = d
                .iter()
                .filter(|&&v| {
                    let mult = ((v / m).round() as i64).max(1);
                    m > 0.0 && mult <= 8 && (v / mult as f64 - m).abs() < 0.06 * m
                })
                .count();
            k.period_ms = m * 1e3;
            k.period_q = good as f32 / d.len() as f32;
            let on: f64 = k.obs.iter().map(|o| o.1).sum();
            let span = k.obs[n - 1].0 + k.obs[n - 1].1 - k.obs[0].0;
            k.duty = if span > 0.0 {
                (on / span).min(1.0) as f32
            } else {
                0.0
            };
        }
        let bw = k.bw_mhz;
        let bw10 = (8.0..=11.8).contains(&bw);
        let bw20 = (16.0..=21.5).contains(&bw);
        let wide = k.clipped && bw >= 14.0;
        let ofdm = k.ofdm >= if bw > 12.0 { 0.6 } else { 0.35 };
        let f_ofdm = ((f64::from(k.ofdm) - 0.2) / 0.4).clamp(0.0, 1.0) as f32;
        let f_n = (n as f32 / 10.0).min(1.0);
        let mut note: String;
        if k.zc {
            k.cls = Class::DroneId;
            k.conf = if k.decoded > 0 { 0.99 } else { 0.9 };
            note = if k.decoded > 0 {
                "DroneID packet decoded (the CRC-24 passed): an identification, not a guess".into()
            } else {
                "the two DroneID Zadoff-Chu symbols were found; the packet did not pass its CRC yet"
                    .into()
            };
        } else if n >= 3 && ofdm && (bw10 || bw20 || wide) && k.period_q >= 0.6 {
            let f_bw = if bw10 || bw20 { 1.0 } else { 0.6 };
            k.conf =
                (0.15 + 0.35 * f_ofdm + 0.25 * k.period_q + 0.15 * f_bw + 0.10 * f_n).min(0.95);
            if (k.period_ms - 1.0).abs() <= 0.06 {
                k.cls = Class::Lightbridge;
                note = "OFDM bursts every 1 ms, 10 or 20 MHz wide".into();
            } else if (0.3..=25.0).contains(&k.period_ms) {
                k.cls = Class::Ocusync;
                note = "periodic OFDM bursts, 10 or 20 MHz wide, 15 kHz-type spacing".into();
            } else {
                k.cls = Class::UnknownOfdm;
                k.conf = k.conf.min(0.4);
                note = "OFDM bursts with a period outside the OcuSync / Lightbridge range".into();
            }
        } else if n >= 2 && ofdm && bw >= 5.0 {
            k.cls = Class::UnknownOfdm;
            k.conf = (0.1 + 0.3 * f_ofdm * f_n + 0.1 * k.period_q).min(0.4);
            note = "wideband OFDM-like bursts, not regular enough to tell more".into();
        } else {
            k.cls = Class::Other;
            k.conf = 0.0;
            note = if n < 3 {
                "not enough bursts yet".into()
            } else {
                "wideband bursts that do not look like 15 / 30 kHz OFDM (Wi-Fi and the like)".into()
            };
        }
        let fmhz = if center_hz > 0.0 {
            (center_hz + k.offset_hz) / 1e6
        } else {
            0.0
        };
        if k.cls != Class::DroneId
            && center_hz > 0.0
            && (8.0..=11.8).contains(&bw)
            && near_drone_id_freq(fmhz)
            && k.cls >= Class::UnknownOfdm
        {
            note += "; near a frequency reported for DroneID";
        }
        k.note = note;
    }
}
