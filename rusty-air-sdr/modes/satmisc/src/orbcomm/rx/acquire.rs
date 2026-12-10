// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
// the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
// the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
// about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
// 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
// filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
// packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;

impl OrbcommRx {
    pub fn new(rate: f64) -> OrbcommRx {
        let r = if rate.is_finite() && rate >= 60e3 {
            rate
        } else {
            1e6
        };
        let d_a = ((r / 200e3).floor() as usize).max(1);
        let fs_a = r / d_a as f64;
        let d_b = ((fs_a / 48e3).floor() as usize).max(1);
        let fs1 = fs_a / d_b as f64;
        let sps = fs1 / SYMBOL_RATE;
        let pass = 14e3;
        let taps_a = if d_a > 1 {
            let tr = (fs_a - 2.0 * pass).max(20e3);
            let n = ((5.5 * r / tr).ceil() as usize) | 1;
            lowpass(n.max(9), 0.5 * fs_a / r)
        } else {
            Vec::new()
        };
        let tr = (fs1 - 2.0 * pass).max(8e3);
        let n = ((5.5 * fs_a / tr).ceil() as usize) | 1;
        let taps_b = lowpass(n.max(9), (0.5 * fs1 / fs_a).min(0.45));
        let m = (4.0 * sps).round() as i64;
        let taps_r: Vec<f32> = (0..=2 * m)
            .map(|i| super::super::tx::rrc_at((i - m) as f64 / sps) as f32)
            .collect();
        let mut nd = 1usize;
        while (nd as f64) < r / 60.0 {
            nd <<= 1;
        }
        OrbcommRx {
            r,
            center: 137.5e6,
            max_ch: 2,
            fs1,
            sps,
            d_a,
            d_b,
            taps_a,
            taps_b,
            taps_r,
            nd,
            dec: [Dec::default(), Dec::default()],
            n_in: 0,
            dbuf: vec![Complex32::new(0.0, 0.0); nd],
            dwork: vec![Complex32::new(0.0, 0.0); nd],
            psd: vec![0.0; nd],
            win: hann(nd),
            dpos: 0,
            dblocks: 0,
            dacc: 0,
            fft_d: FwdFft::new(nd),
            fft_a: FwdFft::new(ACQ_FFT),
            black: Vec::new(),
            sats: BTreeMap::new(),
            type_count: [0; TYPE_SLOTS],
            messages: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            msg_parts: BTreeMap::new(),
            next_pub: 0,
            level: 0.0,
            decodes: Vec::new(),
            log: String::new(),
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.r
    }

    pub fn set_max_channels(&mut self, n: usize) {
        self.max_ch = n.clamp(1, CHANNELS);
    }

    pub fn sats(&self) -> &BTreeMap<i32, OrbcommSat> {
        &self.sats
    }

    pub fn messages(&self) -> u64 {
        self.messages
    }

    pub fn blocks(&self) -> (u64, u64) {
        (self.blocks_ok, self.blocks_bad)
    }

    pub fn type_count(&self, t: PktType) -> u64 {
        self.type_count[t as usize]
    }

    pub(super) fn abs_hz(&self, d: &Dec) -> f64 {
        self.center + d.fc + d.fd
    }

    pub(super) fn nominal_hz(&self, a: f64) -> f64 {
        if self.center > 0.0 {
            raster_hz(a)
        } else {
            (a / RASTER_HZ).round() * RASTER_HZ
        }
    }

    pub fn channels(&self) -> Vec<OrbcommChannel> {
        self.dec
            .iter()
            .map(|d| {
                let f = self.abs_hz(d);
                OrbcommChannel {
                    state: d.state,
                    offset_hz: d.fc + d.fd,
                    freq_hz: f,
                    doppler_hz: f - self.nominal_hz(f),
                    snr_db: if d.state >= DecState::Tracking {
                        db(1.0 / d.var.max(1e-4)) as f32
                    } else {
                        0.0
                    },
                    sat: d.sat,
                    clock_ppm: d.sps_avg / self.sps * -1e6,
                    pkt_ok: d.pkt_ok,
                    pkt_bad: d.pkt_bad,
                    frames: d.frames,
                }
            })
            .collect()
    }

    pub(super) fn start_dec(&mut self, i: usize, off: f64) {
        let now = self.now();
        let d = &mut self.dec[i];
        *d = Dec::default();
        d.state = DecState::Acquiring;
        d.fc = off;
        d.step_a = Complex64::from_polar(1.0, -2.0 * PI * off / self.r);
        d.fa = (self.d_a > 1).then(|| Fir::new(&self.taps_a, self.d_a));
        d.fb = Fir::new(&self.taps_b, self.d_b);
        d.rrc = Fir::new(&self.taps_r, 1);
        d.acq.reserve(ACQ_N);
        d.start_track = now;
        d.last_good = now;
    }

    pub(super) fn release(&mut self, i: usize, blacklist: bool) {
        if blacklist {
            self.black.push((self.dec[i].fc, self.now() + 10.0));
        }
        for s in self.sats.values_mut() {
            if s.chan == i as i32 {
                s.chan = -1;
            }
        }
        self.dec[i].state = DecState::Free;
        self.dec[i].acq = Vec::new();
    }

    pub(super) fn detect(&mut self) {
        let nmax = self.max_ch;
        if !self.dec[..nmax].iter().any(|d| d.state == DecState::Free) {
            return;
        }
        let nd = self.nd;
        let bin = self.r / nd as f64;
        let mut p: Vec<f32> = (0..nd).map(|i| self.psd[(i + nd / 2) % nd]).collect();
        // the DC spike of the radio
        let fill = p[(nd / 2 + 8).min(nd - 1)];
        for v in p.iter_mut().take((nd / 2 + 4).min(nd)).skip(nd / 2 - 3) {
            *v = fill;
        }
        let w = ((5e3 / bin).round() as usize).max(1);
        let mut cs = vec![0f64; nd + 1];
        for i in 0..nd {
            cs[i + 1] = cs[i] + f64::from(p[i]);
        }
        let sm: Vec<f32> = (0..nd)
            .map(|i| {
                let a = i.saturating_sub(w / 2);
                let b = (i + w / 2 + 1).min(nd);
                ((cs[b] - cs[a]) / (b - a) as f64) as f32
            })
            .collect();
        let mut tmp = sm.clone();
        let (_, fl, _) = tmp.select_nth_unstable_by(nd / 2, |a, b| a.total_cmp(b));
        let floor = fl.max(1e-30);
        let t = self.now();
        self.black.retain(|b| b.1 >= t);
        let mut cand: Vec<(f64, f32)> = Vec::new();
        let edge = self.r / 2.0 - 16e3;
        for i in 1..nd - 1 {
            if !(sm[i] >= sm[i - 1] && sm[i] > sm[i + 1]) || sm[i] < floor * 2.5 {
                continue;
            }
            let (mut a, mut b) = (i, i);
            while a > 0 && sm[a - 1] > sm[i] * 0.5 {
                a -= 1;
            }
            while b < nd - 1 && sm[b + 1] > sm[i] * 0.5 {
                b += 1;
            }
            if (b - a + 1) as f64 * bin > 15e3 {
                continue;
            }
            let (mut s, mut sw) = (0.0, 0.0);
            for k in a..=b {
                let wv = f64::from(sm[k] - floor);
                s += wv * (k as f64 - (nd / 2) as f64) * bin;
                sw += wv;
            }
            let off = if sw > 0.0 {
                s / sw
            } else {
                (i as f64 - (nd / 2) as f64) * bin
            };
            if off.abs() > edge {
                continue;
            }
            if self.center > 0.0 && (self.center + off < 137.15e6 || self.center + off > 137.85e6) {
                continue;
            }
            let skip = self
                .dec
                .iter()
                .any(|d| d.state != DecState::Free && (d.fc + d.fd - off).abs() < 9e3)
                || self.black.iter().any(|bl| (bl.0 - off).abs() < 3e3)
                || cand.iter().any(|c| (c.0 - off).abs() < 9e3);
            if !skip {
                cand.push((off, sm[i]));
            }
        }
        cand.sort_by(|x, y| y.1.total_cmp(&x.1));
        let mut k = 0;
        for i in 0..nmax {
            if k < cand.len() && self.dec[i].state == DecState::Free {
                self.start_dec(i, cand[k].0);
                k += 1;
            }
        }
    }

    pub(super) fn detect_feed(&mut self, x: Complex32) {
        self.dbuf[self.dpos] = x;
        self.dpos += 1;
        if self.dpos < self.nd {
            return;
        }
        self.dpos = 0;
        self.dblocks += 1;
        if !(self.dblocks - 1).is_multiple_of(4) {
            return;
        }
        if !self.dec[..self.max_ch]
            .iter()
            .any(|d| d.state == DecState::Free)
        {
            self.dacc = 0;
            self.psd.iter_mut().for_each(|v| *v = 0.0);
            return;
        }
        for i in 0..self.nd {
            self.dwork[i] = self.dbuf[i] * self.win[i];
        }
        self.fft_d.run(&mut self.dwork);
        for i in 0..self.nd {
            self.psd[i] += self.dwork[i].norm_sqr();
        }
        self.dacc += 1;
        if self.dacc >= 8 {
            self.detect();
            self.dacc = 0;
            self.psd.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    /// The carrier from the square: SDPSK is a BPSK at +-1200 Hz, so the square holds two lines of the same strength
    /// 4800 Hz apart around twice the offset. A decoder that found no frames on a carrier tries the next pair.
    pub(super) fn acquire(&mut self, i: usize) {
        let mut pw = vec![0f64; ACQ_FFT];
        let mut v = vec![Complex32::new(0.0, 0.0); ACQ_FFT];
        for b in 0..ACQ_BLOCKS {
            for k in 0..ACQ_FFT {
                let a = self.dec[i].acq[b * ACQ_FFT + k];
                v[k] = a * a;
            }
            self.fft_a.run(&mut v);
            for k in 0..ACQ_FFT {
                pw[k] += f64::from(v[k].norm_sqr());
            }
        }
        self.dec[i].acq.clear();
        let n = ACQ_FFT as i64;
        let mean = pw.iter().sum::<f64>() / ACQ_FFT as f64;
        let bin = self.fs1 / ACQ_FFT as f64;
        let at = |k: i64| pw[k.rem_euclid(n) as usize];
        let peak = |k: i64| -> (f64, i64) {
            let mut w = k;
            for j in k - 1..=k + 1 {
                if at(j) > at(w) {
                    w = j;
                }
            }
            (at(w), w)
        };
        let fine = |k: i64| -> f64 {
            let (pm, p0, pp) = (at(k - 1), at(k), at(k + 1));
            let den = pm - 2.0 * p0 + pp;
            let mut kk = k as f64
                + if den != 0.0 {
                    (0.5 * (pm - pp) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
            kk = kk.rem_euclid(n as f64);
            if kk >= (n / 2) as f64 {
                kk -= n as f64;
            }
            kk * bin
        };
        let sep = (SYMBOL_RATE / bin).round() as i64;
        let (mut best_score, mut best_fd) = (0.0, 0.0);
        for k in 0..n {
            let (pa, wa) = peak(k);
            let (pb, wb) = peak(k + sep);
            if wa != k {
                continue;
            }
            let score = pa.min(pb);
            if score <= best_score {
                continue;
            }
            let (fa, fb) = (fine(wa), fine(wb));
            let mid = fa + ieee_rem(fb - fa, self.fs1) / 2.0;
            let fdc = ieee_rem(mid, self.fs1) / 2.0;
            if self.dec[i].tried.iter().any(|t| (t - fdc).abs() < 300.0) {
                continue;
            }
            best_score = score;
            best_fd = fdc;
        }
        if best_score < 5.0 * mean {
            self.dec[i].attempts += 1;
            if self.dec[i].attempts >= 4 {
                self.release(i, true);
            }
            return;
        }
        let now = self.now();
        let sps = self.sps;
        let d = &mut self.dec[i];
        d.fd = best_fd;
        if d.tried.len() < 16 {
            d.tried.push(best_fd);
        }
        d.ph_b = 0.0;
        d.state = DecState::Tracking;
        d.start_track = now;
        d.t_next = d.n_s as f64 + sps;
        d.have_prev = false;
        d.win.clear();
        d.locked = false;
    }

    pub(super) fn frame_bit(&mut self, i: usize, bit: u8) {
        let d = &mut self.dec[i];
        if !d.locked {
            d.win.push_back(bit);
            if d.win.len() > 96 {
                d.win.pop_front();
            }
            if d.win.len() < 96 {
                return;
            }
            for pol in 0..2u8 {
                let mut p = [0u8; PKT_BYTES];
                for (k, &b) in d.win.iter().enumerate() {
                    p[k / 8] |= (b ^ pol) << (k % 8);
                }
                if p[..3] == SYNC && fletcher_ok(&p) {
                    d.locked = true;
                    d.pol = pol;
                    d.pkt_idx = 1;
                    d.bit_count = 0;
                    d.missed = 0;
                    d.state = DecState::Locked;
                    d.win.clear();
                    self.packet(i, &p);
                    return;
                }
            }
            return;
        }
        d.bits[d.bit_count] = bit ^ d.pol;
        d.bit_count += 1;
        if d.bit_count < 96 {
            return;
        }
        d.bit_count = 0;
        let mut p = [0u8; PKT_BYTES];
        for k in 0..96 {
            p[k / 8] |= d.bits[k] << (k % 8);
        }
        let idx = d.pkt_idx;
        d.pkt_idx = (d.pkt_idx + 1) % FRAME_PKTS;
        if idx == 0 {
            let sync = p[..3] == SYNC && fletcher_ok(&p);
            if !sync {
                d.missed += 1;
                if d.missed >= 2 {
                    d.locked = false;
                    d.state = DecState::Tracking;
                    d.start_track = self.n_in as f64 / self.r;
                    d.sync_lost += 1;
                    d.win.clear();
                    return;
                }
            } else {
                d.missed = 0;
            }
        }
        self.packet(i, &p);
    }

    pub(super) fn sat_entry(&mut self, id: i32) -> &mut OrbcommSat {
        self.sats.entry(id).or_insert_with(|| OrbcommSat {
            id,
            chan: -1,
            last_pos_decode: -1e9,
            ..OrbcommSat::default()
        })
    }

    pub(super) fn say(&mut self, s: &str) {
        if self.log.len() < 64 * 1024 {
            self.log += &format!("{:8.2} s  {s}\n", self.now());
        }
    }
}
