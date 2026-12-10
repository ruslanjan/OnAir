// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// nRF24L01(+) Enhanced ShockBurst sniffer (port of core/src/nrf24/nrf24_rx.cpp). The channel is received by three
// demodulators at once, one per data rate (250 kbit/s, 1 and 2 Mbit/s): each is a short box filter, an FM
// discriminator and, when a burst found from the signal power has ended, a slicer with a clock loop over the stored
// samples of the burst (pre-roll included, so the preamble is complete). The bits go to the sniffer
// (`proto::sniff`): candidate address lengths and positions, a frame is accepted when its CRC is right. CRC-8 frames
// wait for a third sight of the same frame (or an address already known).

use super::*;

impl Nrf24Receiver {
    /// One path's discriminator output for the stored burst (filter, decimate, FM discriminator) and the power.
    pub(super) fn demod(&mut self, p: Path) {
        let mut bx = Box2::new(p.box_len);
        let mut prev = Complex32::new(1.0, 0.0);
        self.d_buf.clear();
        self.p_buf.clear();
        let k = (p.r2 / (2.0 * PI)) as f32;
        let mut dc = 0;
        for &x in &self.burst_raw {
            let y = bx.push(x);
            dc += 1;
            if dc < p.d {
                continue;
            }
            dc = 0;
            let z = y * prev.conj();
            prev = y;
            self.d_buf.push(z.im.atan2(z.re) * k);
            self.p_buf.push(y.norm_sqr());
        }
    }

    /// The bits of one path's burst: levels from the burst itself, then a clock loop on the transitions. `pre` is
    /// where the detector fired, `active_end` where the signal ended. Returns the slicer's middle (Hz) on success.
    pub(super) fn slice(
        &mut self,
        p: Path,
        pre: usize,
        active_end: usize,
        invert: bool,
        bits: &mut Vec<u8>,
    ) -> Option<f64> {
        let d = &self.d_buf;
        let pw = &self.p_buf;
        let n = d.len();
        if n < 32 {
            return None;
        }
        let b = ((p.sps * RATES[p.idx].box_sym).round() as usize).max(1);
        let sm = &mut self.sm_buf;
        sm.resize(n, 0.0);
        let mut acc = 0f64;
        for i in 0..n {
            acc += d[i] as f64;
            if i >= b {
                acc -= d[i - b] as f64;
            }
            sm[i] = (acc / (i + 1).min(b) as f64) as f32;
        }
        let pre = pre.min(n);
        let a0 = n.min(pre + b);
        let a1 = (a0 + 1).max(n.min(active_end));
        if a1 <= a0 + 16 || a1 > n {
            return None;
        }
        // the burst's own power, from its middle half
        let (m0, m1) = (a0 + (a1 - a0) / 4, a1 - (a1 - a0) / 4);
        let mean = pw[m0..m1].iter().map(|&v| v as f64).sum::<f64>() / (m1 - m0).max(1) as f64;
        // the two levels: the 4 % and 96 % points of the smoothed discriminator where the signal is (the C++ took
        // every sample of the window; on a short burst the noise after its end, a few samples of wild discriminator
        // output, moved the levels off and the frame was lost)
        let s = &mut self.sel_buf;
        s.clear();
        s.extend(
            (a0..a1)
                .filter(|&i| pw[i] as f64 >= 0.25 * mean)
                .map(|i| sm[i]),
        );
        if s.len() < 16 {
            return None;
        }
        let i_lo = (0.04 * (s.len() - 1) as f64) as usize;
        let i_hi = (0.96 * (s.len() - 1) as f64) as usize;
        s.select_nth_unstable_by(i_hi, |a, b| a.total_cmp(b));
        let hi = s[i_hi];
        s[..i_hi].select_nth_unstable_by(i_lo, |a, b| a.total_cmp(b));
        let lo = s[i_lo];
        if !(hi - lo >= 0.6 * RATES[p.idx].dev_hz as f32) {
            return None; // no two-level FSK of this size here
        }
        let mid = 0.5 * (hi + lo);
        // where the signal really starts: the first place where the power (averaged over a few microseconds) is over
        // half the burst's own level; the slicer starts there, so noise before the burst does not move its clock
        let start = {
            let pb = ((p.sps * 0.5).max(3e-6 * p.r2).round() as usize).max(1);
            let lim = (pre + (self.tau * p.r2).ceil() as usize).min(n);
            let mut ps = 0f64;
            let mut first = 0;
            for i in 0..lim {
                ps += pw[i] as f64;
                if i >= pb {
                    ps -= pw[i - pb] as f64;
                }
                if ps / (i + 1).min(pb) as f64 > mean / 2.0 {
                    first = i;
                    break;
                }
            }
            first.saturating_sub(pb / 2)
        };
        bits.clear();
        let mut prev_lev = false;
        let mut have_lev = false;
        let mut ph = 0f32;
        let mut locked = false;
        let step = (1.0 / p.sps) as f32;
        for i in start..a1 {
            let lev = (sm[i] > mid) != invert;
            if !have_lev {
                prev_lev = lev;
                have_lev = true;
                continue;
            }
            if !locked {
                if lev != prev_lev {
                    // the first transition is a bit edge
                    locked = true;
                    ph = 0.0;
                    prev_lev = lev;
                }
                continue;
            }
            if lev != prev_lev {
                ph *= 0.65;
            }
            prev_lev = lev;
            ph += step;
            if ph >= 0.5 {
                ph -= 1.0;
                bits.push(lev as u8);
            }
        }
        (bits.len() >= 40).then_some(mid as f64)
    }

    pub(super) fn add_frame(&mut self, c: &Candidate, rate_idx: usize) {
        let f = &c.frame;
        let addr = proto::hex(&f.address);
        let payload_hex = proto::hex(&f.payload);
        let content = format!("{addr}/{}/{}/{payload_hex}", f.pid, f.no_ack as u8);
        if c.weak {
            // CRC-8 is right by chance 1 in 256 per candidate: accept only an address already known, or the same
            // content a third time
            match self.known_addr.get(&addr) {
                // this address sends CRC-16 frames: a CRC-8 match is a damaged frame that passed by chance
                Some(16) => return,
                Some(_) => {}
                None => {
                    if self.pending.len() > 256 {
                        self.pending.clear();
                    }
                    let n = self.pending.entry(content.clone()).or_insert(0);
                    *n += 1;
                    if *n < 3 {
                        return;
                    }
                    self.pending.remove(&content);
                }
            }
        }
        if self.known_addr.len() > 500 {
            self.known_addr.clear();
        }
        self.known_addr.insert(addr.clone(), f.crc_bits);
        self.ok += 1;
        if f.crc_bits == 16 {
            self.n16 += 1;
        } else {
            self.n8 += 1;
        }
        self.nr[rate_idx] += 1;
        let now = self.now_sec();
        self.last_frame_sec = now;
        self.dirty = true;
        let kbps = RATES[rate_idx].kbps;
        let repeat = self
            .seen
            .get(&content)
            .is_some_and(|&t| now - t < REPEAT_SEC);
        if self.seen.len() > 512 {
            self.seen.retain(|_, t| now - *t < REPEAT_SEC);
            if self.seen.len() > 512 {
                self.seen.clear();
            }
        }
        self.seen.insert(content, now);
        let same = |e: &FrameEntry| {
            e.address == addr
                && e.payload_hex == payload_hex
                && e.pid == f.pid
                && e.no_ack == f.no_ack
        };
        if repeat {
            if let Some(e) = self.frames.iter_mut().find(|e| same(e)) {
                e.repeats += 1;
                e.time_sec = now;
            }
        } else {
            let e = FrameEntry {
                time_sec: now,
                rate_kbps: kbps,
                address: addr.clone(),
                addr_len: f.address.len(),
                payload_len: f.payload.len(),
                pid: f.pid,
                no_ack: f.no_ack,
                crc_bits: f.crc_bits,
                payload_hex: payload_hex.clone(),
                text: proto::printable(&f.payload),
                snr_db: self.burst_snr,
                repeats: 0,
            };
            let summary = format!(
                "{addr}: {} bytes \"{}\" ({} kbit/s, CRC-{}, PID {}{})",
                e.payload_len,
                e.text,
                kbps,
                f.crc_bits,
                f.pid,
                if f.no_ack { ", no ACK" } else { "" }
            );
            self.new_decodes.push(
                Decode::new(ID, summary)
                    .field("address", &addr)
                    .field("address_bytes", f.address.len())
                    .field("rate_kbps", kbps)
                    .field("crc_bits", f.crc_bits)
                    .field("pid", f.pid)
                    .field("no_ack", f.no_ack)
                    .field("payload_len", f.payload.len())
                    .field("payload_hex", &payload_hex)
                    .field("payload_text", &e.text)
                    .field("snr_db", format!("{:.0}", self.burst_snr))
                    .field("cfo_hz", format!("{:.0}", self.last_cfo)),
            );
            self.frames.push_front(e);
            self.frames.truncate(FRAMES_MAX);
        }
        let dv = match self.devices.iter().position(|x| x.address == addr) {
            Some(i) => &mut self.devices[i],
            None => {
                self.devices.push_front(Device {
                    address: addr.clone(),
                    addr_len: f.address.len(),
                    rate_kbps: kbps,
                    crc_bits: f.crc_bits,
                    count: 0,
                    last_payload_len: 0,
                    first_sec: now,
                    last_sec: now,
                });
                self.devices.truncate(DEVICES_MAX);
                &mut self.devices[0]
            }
        };
        dv.count += 1;
        dv.last_sec = now;
        dv.rate_kbps = kbps;
        dv.crc_bits = f.crc_bits;
        dv.last_payload_len = f.payload.len();
    }

    /// A frame is taken once even when more than one path found it (a signal two filters both see).
    pub(super) fn take_frame(&mut self, c: &Candidate, rate_idx: usize) {
        let f = &c.frame;
        let key = format!(
            "{}/{}/{}/{}",
            proto::hex(&f.address),
            proto::hex(&f.payload),
            f.pid,
            f.no_ack as u8
        );
        let win = (2e-3 * self.fs) as u64;
        if self
            .recent_keys
            .iter()
            .any(|r| r.0 == key && self.n_in - r.1 < win)
        {
            return;
        }
        self.recent_keys.push_back((key, self.n_in));
        if self.recent_keys.len() > 16 {
            self.recent_keys.pop_front();
        }
        let before = self.ok;
        self.add_frame(c, rate_idx);
        if self.ok != before {
            self.ep_got = true;
        }
    }

    /// The burst has ended: the three demodulators run on the stored samples, then the sniffer on the bits of each.
    pub(super) fn end_burst(&mut self) {
        self.in_b = false;
        let dur = self.last_above as f64 / self.fs;
        if dur >= 20e-6 {
            // 1 and 2 Mbit/s are the common ones
            for pi in [1usize, 2, 0] {
                let p = self.path[pi];
                self.demod(p);
                let pre = self.pre_raw / p.d;
                // the averages lag: the last bits are decided a little after the signal ends
                let active_end = (self.pre_raw + self.last_above as usize) / p.d + 1;
                let mut bits = Vec::new();
                let mut cand: Vec<Candidate> = Vec::new();
                for invert in [false, true] {
                    // the radio may give the spectrum mirrored: then the bits are inverted
                    let Some(mid) = self.slice(p, pre, active_end, invert, &mut bits) else {
                        continue;
                    };
                    let c = proto::sniff(&bits);
                    if c.iter().any(|x| !x.weak) {
                        self.last_cfo = mid;
                    }
                    cand.extend(c);
                }
                self.burst_snr = self.snr;
                for c in &cand {
                    // the burst must be as long as the frame the candidate claims, at this path's rate
                    let f = &c.frame;
                    let bits_total = 8.0
                        + 8.0 * f.address.len() as f64
                        + 9.0
                        + 8.0 * f.payload.len() as f64
                        + f.crc_bits as f64;
                    let expect = bits_total / RATES[pi].bps;
                    let tol = 0.2 * expect + 3.0 * self.tau + 6e-6;
                    if (dur - expect).abs() > tol {
                        continue;
                    }
                    if c.weak {
                        self.ep_weak.push((c.clone(), pi));
                        continue;
                    }
                    self.take_frame(c, pi);
                    self.ep_strong = true;
                }
                if self.ep_strong {
                    break; // a CRC-16 frame explains the burst: the other rates are not tried
                }
            }
        }
        self.burst_raw.clear();
        if self.ep_active {
            self.ep_active = false;
            if !self.ep_strong {
                // CRC-8 candidates count only when no CRC-16 frame explains the burst
                for (c, pi) in std::mem::take(&mut self.ep_weak) {
                    self.take_frame(&c, pi);
                }
            }
            self.ep_weak.clear();
            if !self.ep_got && dur >= 20e-6 {
                self.bad += 1;
                self.dirty = true;
            }
        }
    }

    pub(super) fn sample(&mut self, m: Complex32) {
        self.pow_acc += m.norm_sqr() as f64;
        self.pow_n += 1;
        self.ring[self.rpos] = m;
        self.rpos = (self.rpos + 1) % self.ring.len();
        self.rfill = (self.rfill + 1).min(self.ring.len());
        let act = self.det.update(m, self.in_b);
        let snr_now = || 10.0 * (act - 1.0).max(1e-3).log10();
        if !self.in_b {
            if act > 6.0 {
                self.in_b = true;
                self.below = 0;
                self.b_samples = 0;
                self.peak = act;
                self.last_above = 0;
                self.snr = snr_now();
                if !self.ep_active {
                    self.ep_active = true;
                    self.ep_got = false;
                    self.ep_strong = false;
                    self.ep_weak.clear();
                    self.n_bursts += 1;
                }
                self.last_burst_sec = self.now_sec();
                // the pre-roll, oldest first (the newest sample is in it)
                self.burst_raw.clear();
                let nr = self.ring.len();
                let first = if self.rfill < nr { 0 } else { self.rpos };
                for k in 0..self.rfill {
                    self.burst_raw.push(self.ring[(first + k) % nr]);
                }
                self.pre_raw = self.burst_raw.len();
            }
        } else {
            self.b_samples += 1;
            if self.burst_raw.len() < self.max_raw + self.ring.len() {
                self.burst_raw.push(m);
            }
            if act > self.peak {
                self.peak = act;
            }
            if act > 0.5 * self.peak {
                self.last_above = self.b_samples;
            }
            self.last_burst_sec = self.now_sec();
            if self.b_samples & 255 == 0 {
                self.snr = 0.9 * self.snr + 0.1 * snr_now();
                self.snr_ema = self.snr;
            }
            if act < 3.0 {
                self.below += 1;
                if self.below >= self.hold {
                    self.end_burst();
                }
            } else {
                self.below = 0;
            }
        }
    }
}
