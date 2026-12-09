// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bluetooth Classic discovery receiver (port of btc_rx.cpp): a short FFT measures every 1 MHz channel (2402 + k MHz) inside the capture;
// a channel that rises 10 dB over its floor is a burst (a run of five or more adjacent channels at once is wideband, Wi-Fi, and skipped;
// the skirts of a strong narrow signal too). Each burst is mixed to 0 Hz, filtered and brought to 4 Msps, FM-discriminated at four sample
// phases, and searched for an access code (libbtbb's sync word check, at most 2 bit errors). An inquiry response (GIAC with trailer)
// decodes its FHS packet: address, class of device, clock. Receive only.

use super::*;

impl BtcReceiver {
    pub(super) fn frame(&mut self, out: &mut RxOutput) {
        let n = self.n;
        let mut x = std::mem::take(&mut self.fbuf);
        let mut pw = 0f64;
        for i in 0..n {
            pw += x[i].norm_sqr() as f64;
            x[i] *= self.win[i];
        }
        self.level_acc += pw;
        self.level_n += n;
        self.fft.process(&mut x);
        let end = self.total;
        self.frames += 1;
        let learn = self.frames < 40;
        let p: Vec<f32> = self
            .ch
            .iter()
            .map(|q| {
                (q.bins.iter().map(|&b| x[b].norm_sqr() as f64).sum::<f64>() / (n * n) as f64)
                    as f32
            })
            .collect();
        self.fbuf = x;
        let thr = 10f32.powf(THR_DB / 10.);
        let nc = self.ch.len();
        let mut over = vec![false; nc];
        for c in 0..nc {
            if self.frames == 1 {
                self.ch[c].floor = p[c];
            }
            let fl = self.ch[c].floor;
            over[c] = !learn && fl > 0. && p[c] > fl * thr && p[c] > 1e-9;
        }
        let (mut wide, mut real_wide) = (vec![false; nc], vec![false; nc]);
        let mut c = 0;
        while c < nc {
            if !over[c] {
                c += 1;
                continue;
            }
            let mut e = c;
            while e + 1 < nc && over[e + 1] && self.ch[e + 1].k == self.ch[e].k + 1 {
                e += 1;
            }
            if e > c {
                let mut mx = c;
                for j in c..=e {
                    if p[j] > p[mx] {
                        mx = j;
                    }
                }
                let (mut lo, mut hi) = (mx, mx);
                while lo > c && p[lo - 1] >= p[mx] * 0.03 {
                    lo -= 1;
                }
                while hi < e && p[hi + 1] >= p[mx] * 0.03 {
                    hi += 1;
                }
                let is_wide = hi - lo + 1 >= WIDE_CHANNELS;
                for j in c..=e {
                    if is_wide || j != mx {
                        wide[j] = true;
                        real_wide[j] = is_wide;
                    }
                }
            }
            c = e + 1;
        }
        let cap = (CAP * self.rate) as u64;
        for c in 0..nc {
            if wide[c] {
                let q = &mut self.ch[c];
                if q.state == 1 {
                    q.state = 2;
                }
                if q.state == 0 {
                    q.state = 2;
                    if real_wide[c] && (c == 0 || !real_wide[c - 1]) {
                        self.counts.bursts_wide += 1;
                    }
                }
                q.idle = 0;
                continue;
            }
            let mut fire = None;
            let q = &mut self.ch[c];
            match q.state {
                0 => {
                    if over[c] {
                        q.state = 1;
                        q.start = end.saturating_sub(n as u64);
                        q.last = end;
                        q.idle = 0;
                    } else if !learn {
                        q.floor += 0.02 * (p[c] - q.floor);
                    } else {
                        q.floor = 0.8 * q.floor + 0.2 * p[c];
                    }
                }
                1 => {
                    if over[c] {
                        q.last = end;
                        q.idle = 0;
                        if q.last - q.start > cap {
                            fire = Some((q.start, q.start + cap));
                            q.state = 2;
                        }
                    } else {
                        q.idle += 1;
                        if q.idle >= 2 {
                            q.state = 0;
                            fire = Some((q.start, q.last));
                        }
                    }
                }
                _ => {
                    if !over[c] {
                        q.idle += 1;
                        if q.idle >= 3 {
                            q.state = 0;
                            q.idle = 0;
                            q.floor += 0.5 * (p[c] - q.floor);
                        }
                    } else {
                        q.idle = 0;
                    }
                }
            }
            if let Some((s0, s1)) = fire {
                self.burst(c, s0, s1, out);
            }
        }
    }

    pub(super) fn burst(&mut self, ci: usize, s0: u64, s1: u64, out: &mut RxOutput) {
        let rate = self.rate;
        let dur = (s1 - s0) as f64 / rate;
        if !(MIN_BURST..=MAX_BURST).contains(&dur) {
            return;
        }
        let l = self.taps.len() as u64;
        let pre = (6e-6 * rate) as u64;
        let a = s0.saturating_sub(pre + l);
        let b = self.total.min(s1 + pre + l);
        if self.total - a > self.ring.len() as u64 || b <= a + 2 * l {
            return;
        }
        self.counts.bursts += 1;
        let (fb, k, floor) = (self.ch[ci].fb, self.ch[ci].k, self.ch[ci].floor);
        let len = (b - a) as usize;
        let w = -2. * PI * fb / rate;
        let m: Vec<Complex32> = (0..len)
            .map(|i| {
                let ph = w * i as f64;
                self.ring[(a as usize + i) & self.mask]
                    * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        let step = rate / OUT;
        let mut y = Vec::new();
        let mut pos = 0f64;
        while pos + (l as f64) < len as f64 {
            let p = &m[pos as usize..];
            let mut s = Complex32::new(0., 0.);
            for (t, &h) in self.taps.iter().enumerate() {
                s += p[t] * h;
            }
            y.push(s);
            pos += step;
        }
        if y.len() < 8 * 4 + 72 * 4 {
            return;
        }
        let mut d = vec![0f32; y.len()];
        for i in 1..y.len() {
            d[i] = (y[i] * y[i - 1].conj()).arg();
        }
        let (e0, e1) = (12, y.len() - 12);
        let pw =
            y[e0..e1].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (e1 - e0).max(1) as f64;
        let rssi = (10. * pw.max(1e-20).log10()) as f32;
        let snr = (10. * (pw.max(1e-20) / (floor as f64).max(1e-20)).log10()) as f32;
        let mut best: Option<(AcHit, Vec<u8>, f64)> = None;
        for ph4 in 0..4 {
            let sv: Vec<f32> = (ph4..d.len().saturating_sub(3))
                .step_by(4)
                .map(|i| 0.25 * (d[i] + d[i + 1] + d[i + 2] + d[i + 3]))
                .collect();
            if sv.len() < 80 {
                continue;
            }
            let mean =
                sv[4..sv.len() - 4].iter().map(|&v| v as f64).sum::<f64>() / (sv.len() - 8) as f64;
            let bits: Vec<u8> = sv.iter().map(|&v| (v > mean as f32) as u8).collect();
            if let Some(h) = find_access_code(&bits, 0, 2)
                && best.as_ref().is_none_or(|b| h.errors < b.0.errors)
            {
                best = Some((h, bits, mean * OUT / (2. * PI)));
            }
        }
        let t = s0 as f64 / rate;
        let Some((h, bits, cfo)) = best else {
            self.counts.bad += 1;
            return;
        };
        self.counts.ok += 1;
        self.cfo_hz = cfo;
        self.snr_db = snr;
        self.last_good = t;
        let mhz = 2402. + k as f64;
        let fhs = if h.lap == GIAC && h.trailer {
            decode_fhs(&bits[h.pos + 72..])
        } else {
            None
        };
        self.note(&h, fhs, mhz, rssi, t, k, out);
    }

    pub(super) fn note(
        &mut self,
        h: &AcHit,
        fhs: Option<Fhs>,
        mhz: f64,
        rssi: f32,
        t: f64,
        k: i32,
        out: &mut RxOutput,
    ) {
        let lap = fhs.map(|f| f.lap).unwrap_or(h.lap);
        let i = match self.devices.iter().position(|d| d.lap == lap) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    lap,
                    first: t,
                    ..Default::default()
                });
                self.devices.len() - 1
            }
        };
        let d = &mut self.devices[i];
        d.packets += 1;
        d.rssi = rssi;
        d.last = t;
        d.last_mhz = mhz;
        d.rssi_hist.push(rssi);
        if d.rssi_hist.len() > RSSI_HIST {
            d.rssi_hist.remove(0);
        }
        d.chans |= 1u128 << k;
        let ak = ac_kind(h.lap);
        let info;
        let mut dec;
        if let Some(f) = fhs {
            d.has_fhs = true;
            d.addr = bd_addr(&f);
            d.vendor = bd_vendor(&f);
            d.cod = cod_text(f.cod);
            d.major = cod_major(f.cod).into();
            d.clk = f.clk;
            d.kind = "discoverable device".into();
            self.counts.fhs += 1;
            info = format!("inquiry response: {}, {}", d.addr, d.cod);
            dec = Decode::new(super::super::ID, String::new())
                .field("address", &d.addr)
                .field("class_of_device", format!("{:06X}", f.cod))
                .field("device", &d.cod)
                .field("clock", f.clk);
            if !d.vendor.is_empty() {
                dec = dec.field("vendor", &d.vendor);
            }
        } else if !ak.is_empty() {
            d.kind = ak.into();
            self.counts.giac_ids += 1;
            info = format!("ID packet, {ak}");
            dec = Decode::new(super::super::ID, String::new());
        } else {
            if !d.has_fhs {
                d.kind = "device or piconet master".into();
            }
            info = format!("access code of LAP {}", lap_text(lap));
            dec = Decode::new(super::super::ID, String::new());
        }
        dec.summary = format!("{mhz:.0} MHz {info}");
        out.decodes.push(
            dec.field("lap", lap_text(lap))
                .field("kind", &d.kind)
                .field("mhz", format!("{mhz:.0}"))
                .field("bit_errors", h.errors)
                .field("rssi_dbfs", format!("{rssi:.1}"))
                .field("cfo_hz", format!("{:.0}", self.cfo_hz)),
        );
        self.dirty = true;
    }
}
