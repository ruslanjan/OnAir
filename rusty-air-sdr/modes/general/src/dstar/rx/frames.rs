// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Header and voice frames: bit reading, header decoding and the bit error rate.

use super::*;

impl DstarRx {
    pub(super) fn start_header(&mut self, cn: i64) -> bool {
        if !self.levels(cn, true) {
            return false;
        }
        self.p = (cn + SPS) as f64;
        self.dprev = -1; // the frame sync ends on a 0
        self.nb = 0;
        self.mode = Mode::Hdr;
        self.last_any = self.sig_sec();
        true
    }

    pub(super) fn start_late(&mut self, cn: i64) {
        if !self.levels(cn, false) {
            return;
        }
        self.p = (cn + SPS) as f64;
        self.dprev = -1;
        if self.tx_on {
            self.end_tx(false);
        }
        self.begin_tx();
        self.call.late = true;
        self.call.sync_ok = 2;
        self.fi = 1;
        self.nb = 0;
        self.sync_miss_run = 0;
        self.weak_run = 0;
        self.mode = Mode::Frames;
        self.last_any = self.sig_sec();
    }

    pub(super) fn read_bit(&mut self) {
        let y = self.y.at_f(self.p);
        let z = ((f64::from(y) - self.dc) * f64::from(self.pol) / self.g) as f32;
        let d = if z >= 0.0 { 1 } else { -1 };
        if d != self.dprev {
            // zero-crossing timing: halfway between two different bits the signal should be at the offset
            let mid = ((f64::from(self.y.at_f(self.p - SPS as f64 / 2.0)) - self.dc)
                * f64::from(self.pol)
                / self.g) as f32;
            let e = (mid * d as f32).clamp(-1.0, 1.0);
            self.p -= 0.6 * f64::from(e);
        }
        self.dprev = d;
        self.dc += 0.003 * ((f64::from(y) - self.dc) - f64::from(self.pol) * self.g * f64::from(d));
        self.g += 0.003 * ((f64::from(y) - self.dc).abs() - self.g);
        self.g = self.g.max(50.0);
        if !self.dc.is_finite() || !self.g.is_finite() {
            self.dc = 0.0;
            self.g = 1000.0;
            self.end_tx(false);
            return;
        }
        self.p += SPS as f64;
        if self.mode == Mode::Hdr {
            self.hsoft[self.nb] = z.clamp(-2.0, 2.0);
            self.nb += 1;
            if self.nb == HEADER_BITS {
                self.on_header();
            }
            return;
        }
        self.fb[self.nb] = u8::from(d > 0);
        self.fz[self.nb] = z;
        self.nb += 1;
        if self.nb == FRAME_BITS {
            self.nb = 0;
            self.on_frame();
        }
    }

    pub(super) fn on_header(&mut self) {
        let mut h = [0u8; HEADER_BYTES];
        let err = fec::header_decode(&self.hsoft, &mut h);
        let mut hd = header_unpack(&h);
        let mut repaired = false;
        if hd.is_none() {
            // the CRC failed: a callsign heard on this channel that makes it pass is the repair (never invented)
            if let Some(r) = self.repair(&h) {
                hd = Some(r);
                repaired = true;
            }
        }
        if self.tx_on {
            self.end_tx(false);
        }
        self.begin_tx();
        self.hdr_err = err.max(0) as u64;
        self.hdr_bits = HEADER_BITS as u64;
        if let Some(hd) = hd {
            self.apply_header(hd, false);
            self.call.header_repaired = repaired;
        }
        self.fi = 0;
        self.nb = 0;
        self.sync_miss_run = 0;
        self.weak_run = 0;
        self.mode = Mode::Frames;
        self.update_ber();
    }

    pub(super) fn on_frame(&mut self) {
        let end_err = (0..48).filter(|&i| self.fb[i] != END_PATTERN[i]).count();
        if end_err <= 4 {
            self.end_tx(true);
            return;
        }
        let m = self.fz.iter().map(|v| f64::from(v.abs())).sum::<f64>() / FRAME_BITS as f64;
        let v = self
            .fz
            .iter()
            .map(|x| (f64::from(x.abs()) - m).powi(2))
            .sum::<f64>()
            / FRAME_BITS as f64;
        let snr = 10.0 * (m * m / v.max(1e-9)).log10();
        self.snr_avg += 0.1 * (snr - self.snr_avg);
        // the carrier gone: the discriminator gives noise, or the power falls to a quarter of the call's
        let pw = f64::from(self.pwr_avg);
        let weak = snr < 4.0
            || !(0.4..=1.8).contains(&m)
            || (self.call_pwr > 0.0 && pw < 0.25 * self.call_pwr);
        if !weak {
            self.call_pwr = if self.call_pwr > 0.0 {
                self.call_pwr + 0.05 * (pw - self.call_pwr)
            } else {
                pw
            };
        }
        if weak {
            self.weak_run += 1;
            if self.weak_run >= 3 {
                // three in a row end the call, and the two before are taken back
                let back = self.call.voice_frames.min(2);
                self.call.voice_frames -= back;
                self.voice_total -= u64::from(back);
                self.end_tx(false);
                return;
            }
            self.half1 = None;
        } else {
            self.weak_run = 0;
        }
        self.call.voice_frames += 1;
        self.voice_total += 1;
        let mut vb = [0u8; 72];
        vb.copy_from_slice(&self.fb[..72]);
        if weak {
            self.vpend.push(vb);
        } else {
            for p in std::mem::take(&mut self.vpend) {
                self.voice_frame(&p);
            }
            self.voice_frame(&vb);
        }
        self.last_any = self.sig_sec();
        let idx = self.fi % SUPERFRAME;
        self.fi += 1;
        if idx == 0 {
            let e = (0..24).filter(|&i| self.fb[72 + i] != DATA_SYNC[i]).count();
            self.sync_err += e.min(12) as u64;
            self.sync_bits += 24;
            self.update_ber();
            self.half1 = None;
            if e <= 6 {
                self.call.sync_ok += 1;
                self.sync_miss_run = 0;
            } else {
                self.call.sync_miss += 1;
                self.sync_miss_run += 1;
                if self.sync_miss_run >= 2 {
                    self.end_tx(false);
                }
            }
            return;
        }
        if weak {
            return;
        }
        let mut b = [0u8; 3];
        fec::bits_to_bytes(&self.fb[72..], &mut b);
        for k in 0..3 {
            b[k] ^= SLOW_SCRAMBLE[k];
        }
        if (idx - 1) & 1 == 0 {
            self.half1 = Some(b);
            return;
        }
        let Some(h1) = self.half1.take() else { return };
        self.slow_block(&[h1[0], h1[1], h1[2], b[0], b[1], b[2]]);
    }

    pub(super) fn update_ber(&mut self) {
        let bits = self.hdr_bits + self.sync_bits;
        self.call.ber_pct = if bits > 0 {
            (100.0 * (self.hdr_err + self.sync_err) as f64 / bits as f64) as f32
        } else {
            0.0
        };
    }
}
