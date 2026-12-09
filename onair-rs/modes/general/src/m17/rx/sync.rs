// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Level fit, frame sync and the sample loop.

use super::*;

impl M17Rx {
    pub(super) fn fit(&self, s: i64, sync: &[i8; 8]) -> Fit {
        let mut v = [0f32; 192];
        for i in 0..192 {
            v[i] = self.y.at(s + i as i64 * SPS);
        }
        let mut f = Fit {
            z: [0.0; 192],
            g: 0.0,
            d: 0.0,
            var: 1e30,
        };
        let mut sym = [0f32; 192];
        for i in 0..8 {
            sym[i] = f32::from(sync[i]);
        }
        (f.g, f.d) = ls_fit(&sym[..8], &v[..8]);
        for _ in 0..2 {
            if f.g.abs() < 1e-6 {
                return f;
            }
            for i in 8..192 {
                sym[i] = level(((f64::from(v[i]) - f.d) / f.g) as f32);
            }
            (f.g, f.d) = ls_fit(&sym, &v);
        }
        if f.g.abs() < 1e-6 {
            return f;
        }
        let mut e = 0.0;
        for i in 0..192 {
            let r = f64::from(v[i]) - f.g * f64::from(sym[i]) - f.d;
            e += r * r;
        }
        f.var = e / 192.0;
        for i in 0..192 {
            f.z[i] = ((f64::from(v[i]) - f.d) / f.g) as f32;
        }
        f
    }

    /// Decodes the frame at `s` as type `t`; `acq`: the stricter check of acquisition (no frame expected here).
    pub(super) fn try_frame(&mut self, s: i64, t: Ft, acq: bool) -> bool {
        let f = self.fit(s, self.sync_of(t));
        let pol = if f.g > 0.0 { 1 } else { -1 };
        if self.polarity != 0 && pol != self.polarity {
            return false;
        }
        let dev = f.g.abs() * 3.0;
        if !(1000.0..=5000.0).contains(&dev) {
            return false; // 2.4 kHz nominal
        }
        let soft = p::soft_bits(&f.z[8..]);
        let snr = (10.0 * (5.0 * f.g * f.g / f.var.max(1e-9)).log10()) as f32;
        if acq && snr < 4.0 {
            return false;
        }
        let (ok, corr) = match t {
            Ft::Lsf => {
                let (lsf, ok, corr) = p::decode_lsf(&soft);
                if ok {
                    self.on_lsf(&lsf, s);
                }
                (ok, corr)
            }
            Ft::Stream => {
                let fr = p::decode_stream(&soft);
                let corr = fr.corrected + fr.golay_errs;
                let ok = if acq {
                    fr.lich_ok && fr.golay_errs <= 6 && corr <= 40
                } else {
                    corr <= 70
                };
                if ok {
                    self.on_stream(&fr, s);
                }
                (ok, corr)
            }
            Ft::Packet => {
                let (ch, eof, cnt, corr) = p::decode_packet(&soft);
                let ok = if acq {
                    corr <= 20 && (!eof || (1..=25).contains(&cnt))
                } else {
                    corr <= 70
                };
                if ok {
                    self.on_packet(&ch, eof, cnt, s);
                }
                (ok, corr)
            }
            Ft::Bert => {
                let corr = p::decode_bert(&soft);
                let ok = if acq {
                    self.polarity != 0 && corr <= 20
                } else {
                    corr <= 70
                };
                if ok {
                    if !self.tx_on {
                        self.begin_tx(false, s);
                    }
                    self.tx.typ = "BERT".into();
                    self.tx.frames += 1;
                }
                (ok, corr)
            }
        };
        if !ok {
            return false;
        }
        self.polarity = pol;
        self.inverted = pol < 0;
        self.cfo_hz = f.d as f32;
        self.deviation_hz = dev as f32;
        self.snr_db = Some(snr);
        self.ber += 0.15 * (f64::from(corr) / 368.0 - self.ber);
        self.tx.corr += u64::from(corr);
        self.tx.bits += 368;
        self.last_any = self.last_any.max(s as f64 / FS);
        true
    }

    pub(super) fn on_sample(&mut self) {
        let n = self.y.n - 1;
        if self.locked {
            if n < self.next_s + 191 * SPS + 2 {
                return;
            }
            // the end marker where a frame was due
            let mut v = [0f32; 8];
            for i in 0..8 {
                v[i] = self.y.at(self.next_s + i as i64 * SPS);
            }
            let re = pearson(&v, &self.eot)
                * if self.polarity != 0 {
                    self.polarity as f32
                } else {
                    1.0
                };
            if re > 0.85 {
                self.locked = false;
                self.end_tx();
                return;
            }
            // the best timing within +-2 samples
            let mut best = self.next_s;
            let mut bq = 1e30;
            for o in -2..=2 {
                let f = self.fit(self.next_s + o, self.sync_of(self.expect));
                let q = f.var / (f.g * f.g).max(1e-12);
                if q < bq && f.g * f64::from(self.polarity) > 0.0 {
                    bq = q;
                    best = self.next_s + o;
                }
            }
            let expect = self.expect;
            if self.try_frame(best, expect, false) {
                self.fails = 0;
            } else {
                self.fails += 1;
                if self.tx_on {
                    self.tx.bad_frames += 1;
                }
            }
            self.next_s = best + FRAME;
            if self.fails >= 3 {
                self.locked = false;
                self.end_tx();
            }
            return;
        }
        // acquisition: a sync burst whose first symbol is at s
        let s = n - 7 * SPS;
        if s >= 0 {
            let mut v = [0f32; 8];
            for i in 0..8 {
                v[i] = self.y.at(s + i as i64 * SPS);
            }
            let ra = pearson(&v, &self.syncs[0]);
            let rb = pearson(&v, &self.syncs[2]);
            let (r, pair) = if ra.abs() >= rb.abs() {
                (ra, 0)
            } else {
                (rb, 1)
            };
            if r.abs() >= 0.9 {
                match self.cands.last_mut() {
                    Some(c) if s - c.s <= 5 && c.pair == pair => {
                        if r.abs() > c.r.abs() {
                            *c = Cand { s, r, pair };
                        }
                    }
                    _ => {
                        self.cands.push(Cand { s, r, pair });
                        if self.cands.len() > 48 {
                            self.cands.remove(0);
                        }
                    }
                }
            }
        }
        while let Some(&c) = self.cands.first() {
            if n < c.s + 191 * SPS + 2 {
                break;
            }
            self.cands.remove(0);
            // pair 0 is LSF or (upside down) stream, pair 1 packet or BERT
            let (a, b) = if c.pair == 0 {
                (Ft::Lsf, Ft::Stream)
            } else {
                (Ft::Packet, Ft::Bert)
            };
            let first = if (c.r > 0.0) == (self.polarity >= 0) {
                a
            } else {
                b
            };
            let second = if first == a { b } else { a };
            let mut got = first;
            let mut ok = self.try_frame(c.s, first, true);
            if !ok && self.polarity == 0 {
                ok = self.try_frame(c.s, second, true);
                got = second;
            }
            if !ok {
                continue;
            }
            self.cands.clear();
            self.locked = true;
            self.fails = 0;
            self.next_s = c.s + FRAME;
            self.expect = if got == Ft::Lsf {
                if p::type_stream(self.typ) {
                    Ft::Stream
                } else {
                    Ft::Packet
                }
            } else {
                got
            };
            if !self.tx_on {
                self.locked = false; // the frame ended the transmission
            }
            break;
        }
        // a transmission that stopped without its end marker
        if self.y.n % 1200 == 0
            && self.tx_on
            && !self.locked
            && self.sig_sec() - self.last_any > 0.5
        {
            self.end_tx();
        }
    }

    // ------------------------------------------------------------ the transmission
}
