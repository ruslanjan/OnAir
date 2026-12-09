// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Flipper Zero Sub-GHz chat receiver. Port of core/src/esubghz/esubghz_rx.cpp: the channel (at 0 Hz in the input) is
// low-passed and decimated to about 200 ksps; an energy detector marks each packet's burst, which is FM demodulated, corrected
// for the carrier offset (the middle of the two FSK frequencies), sampled at the bit timing found on the preamble and searched
// for the sync word (both polarities), the length and the CRC. Packets within 0.5 s of each other are joined into one message,
// which is decrypted with the key when one is set (AES-256-GCM, replay guard) or read as plain text. Sending is not ported.

use super::*;

impl FlipperReceiver {
    pub(super) fn burst_done(&mut self) {
        let fs = self.chan_rate;
        let cur = std::mem::take(&mut self.cur);
        let l = cur.len();
        let sps = fs / BAUD;
        if l < (40.0 * sps) as usize {
            return;
        }
        let mut d = vec![0f32; l];
        for i in 1..l {
            d[i] = ((cur[i] * cur[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
        }
        let a = self.s0 + (0.0004 * fs) as usize;
        let e = if l > 80 { l - 60 } else { l };
        if e <= a + (30.0 * sps) as usize {
            return;
        }
        let mut srt: Vec<f32> = d[a..e].to_vec();
        let i10 = srt.len() / 10;
        let i90 = srt.len() * 9 / 10;
        srt.select_nth_unstable_by(i10, |x, y| x.total_cmp(y));
        let lo = srt[i10];
        srt.select_nth_unstable_by(i90, |x, y| x.total_cmp(y));
        let hi = srt[i90];
        let cfo = 0.5 * (lo as f64 + hi as f64);
        d.iter_mut().for_each(|v| *v = (*v as f64 - cfo) as f32);
        let pw: f64 = cur[a..e].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (e - a) as f64;
        let level = (10.0 * (pw + 1e-20).log10()) as f32;
        let snr = (10.0
            * (pw / (self.nz_at_start as f64).max(1e-20) - 1.0)
                .max(1e-3)
                .log10()) as f32;
        let mut ps = vec![0f64; l + 1];
        for i in 0..l {
            ps[i + 1] = ps[i] + d[i] as f64;
        }
        let w = (sps * 0.8).floor().max(1.0) as usize;
        let m = |pos: f64| {
            let i = pos.round() as i64;
            if i < w as i64 || i >= l as i64 {
                return 0.0;
            }
            let i = i as usize;
            (ps[i] - ps[i - w]) / w as f64
        };
        let (mut best, mut bphi) = (-1.0, 0.0);
        let mut phi = 0.0;
        while phi < sps {
            let s: f64 = (1..=24)
                .map(|k| m(a as f64 + phi + k as f64 * sps).abs())
                .sum();
            if s > best {
                best = s;
                bphi = phi;
            }
            phi += 0.5;
        }
        let mut bits = Vec::new();
        let mut k = 0usize;
        loop {
            let pos = a as f64 + bphi + k as f64 * sps;
            if pos >= l as f64 - 1.0 {
                break;
            }
            bits.push((m(pos) > 0.0) as u8);
            k += 1;
        }
        let t = self.now();
        for f in find_packets(&bits) {
            if !f.crc_ok {
                self.bad += 1;
                continue;
            }
            self.ok += 1;
            self.last_good = t;
            self.cfo = cfo;
            self.level = level;
            self.snr_ema = if self.snr_init {
                0.8 * self.snr_ema + 0.2 * snr
            } else {
                snr
            };
            self.snr_init = true;
            if self.pending.is_empty() {
                self.pend_level = level;
                self.pend_snr = snr;
                self.pend_cfo = cfo;
            }
            self.pending.extend_from_slice(&f.payload);
            self.pending_packets += 1;
            self.last_packet = t;
            if self.pending.len() >= MAX_MESSAGE {
                self.finish_message();
            }
        }
    }

    pub(super) fn finish_message(&mut self) {
        if self.pending.is_empty() {
            return;
        }
        let m = proto::decode_message(self.key.as_ref(), &self.pending);
        let mut c = ChatLine {
            sec: self.now(),
            kind: 4,
            text: String::new(),
            hex: hex(&self.pending, " "),
            packets: self.pending_packets,
            level: self.pend_level,
            snr: self.pend_snr,
            cfo: self.pend_cfo,
            run_id: 0,
            counter: 0,
        };
        if m.ok && m.encrypted {
            c.run_id = m.run_id;
            c.counter = m.counter;
            if self.guard.accept(m.run_id, m.counter) {
                c.kind = 1;
                self.decrypted += 1;
            } else {
                c.kind = 3;
                self.replays += 1;
            }
            c.text = m.text;
        } else if m.ok {
            c.kind = 0;
            c.text = m.text;
        } else if m.looks_encrypted {
            c.kind = 2;
            self.unreadable += 1;
        }
        self.messages += 1;
        if self.chat.len() >= CHAT_MAX {
            self.chat.pop_front();
            self.new_lines
                .iter_mut()
                .for_each(|i| *i = i.saturating_sub(1));
        }
        self.chat.push_back(c);
        self.new_lines.push(self.chat.len() - 1);
        self.pending.clear();
        self.pending_packets = 0;
    }

    pub(super) fn push(&mut self, x: Complex32) {
        let n = self.taps.len();
        let x = if x.re.is_finite() && x.im.is_finite() {
            x
        } else {
            Complex32::new(0.0, 0.0)
        };
        self.ring[self.rpos] = x;
        self.rpos = if self.rpos + 1 == n { 0 } else { self.rpos + 1 };
        self.dcount += 1;
        if self.dcount < self.d {
            return;
        }
        self.dcount = 0;
        let (mut re, mut im) = (0f32, 0f32);
        let mut k = self.rpos;
        for t in &self.taps {
            let v = self.ring[k];
            re += v.re * t;
            im += v.im * t;
            k = if k + 1 == n { 0 } else { k + 1 };
        }
        let y = Complex32::new(re, im);
        self.n_chan += 1;
        let p = re * re + im * im;
        let p = if p.is_finite() { p.min(1e30) } else { 0.0 };
        self.pe += 0.2 * (p - self.pe);
        if self.nz_init < 2000 {
            self.nz_min = if self.nz_init == 0 {
                self.pe
            } else {
                self.nz_min.min(self.pe)
            };
            self.init_rise = if self.nz_init > 20 && self.pe > 30.0 * self.nz_min + 1e-9 {
                self.init_rise + 1
            } else {
                0
            };
            if self.init_rise >= 6 {
                self.nz_init = 2000;
            } else if self.init_rise == 0 {
                self.nz_init += 1;
                self.nz += (self.pe - self.nz) / self.nz_init as f32;
            } else {
                self.nz_init += 1;
            }
        }
        self.nz = self.nz.max(1e-10);
        if !self.in_burst {
            if self.pe < 3.0 * self.nz {
                self.nz += 0.002 * (self.pe - self.nz);
            }
            let hl = self.hist.len();
            self.hist[self.hpos] = y;
            self.hpos = (self.hpos + 1) % hl;
            self.hfill = (self.hfill + 1).min(hl);
            if self.nz_init >= 2000 && self.pe > 6.0 * self.nz {
                self.above += 1;
            } else {
                self.above = 0;
            }
            if self.above >= 6 {
                self.in_burst = true;
                self.below = 0;
                self.nz_at_start = self.nz;
                let pre = self.hfill.min(100);
                self.cur.clear();
                for j in 0..pre {
                    self.cur.push(self.hist[(self.hpos + hl - pre + j) % hl]);
                }
                self.s0 = pre.saturating_sub(12);
            }
        } else {
            self.cur.push(y);
            if self.pe < 2.5 * self.nz_at_start {
                self.below += 1;
            } else {
                self.below = 0;
            }
            if self.below >= 80 || self.cur.len() as f64 > MAX_BURST_SEC * self.chan_rate {
                self.in_burst = false;
                self.above = 0;
                self.hfill = 0;
                self.bursts += 1;
                self.burst_done();
                self.cur.clear();
            }
        }
        if !self.pending.is_empty() && self.now() - self.last_packet > MESSAGE_GAP_SEC {
            self.finish_message();
        }
    }
}
