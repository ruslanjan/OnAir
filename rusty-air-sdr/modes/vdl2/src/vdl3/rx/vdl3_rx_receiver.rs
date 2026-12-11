// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The channel comes in at 0 Hz and 16 samples per symbol; it is low-pass filtered (+-13.5 kHz) and taken at 8 samples per symbol.
// Two differential correlators look for the S1 and S2 training sequences; the sign of the correlation tells S1 from S1* and S2 from
// S2* (their phase changes are 180 degrees apart), which holds for carrier offsets up to +-2.6 kHz. A found burst gets its carrier
// offset and phase from the training, a decision-directed phase loop and differential decoding of the D8PSK decisions. S2* bursts
// come in four lengths (poll response 16, M uplink 32, handoff check 40, 3T M uplink 128 symbols): the length is where the burst's
// power ends, before the next training sequence. Then descrambling, Golay (24,12) and, for V/D bursts, the Reed-Solomon (72,62) word:
// a good word is a data burst, anything else a voice burst (the Mode 3 vocoder is not decoded).

use super::*;

impl Receiver for Vdl3Rx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() && x.norm_sqr() < 1e12 {
                x
            } else {
                Complex32::default()
            };
            self.hist[self.hpos] = x;
            self.hist[self.hpos + TAPS] = x;
            self.hpos = (self.hpos + 1) % TAPS;
            self.n_in += 1;
            self.dec2 = !self.dec2;
            if self.dec2 {
                continue;
            }
            let mut y = Complex32::default();
            for (v, h) in self.hist[self.hpos..self.hpos + TAPS].iter().zip(&self.h) {
                y += v * h;
            }
            self.on_z(y, out);
            if self.n_in >= self.next_table {
                self.next_table = self.n_in + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self.now() - self.last_good < 30.0;
        RxStatus {
            locked,
            level_db: 10.0 * self.floor.max(1e-15).log10(),
            snr_db: (self.good > 0).then_some(self.last_snr),
            text: format!(
                "{}, {} training sequences, {} good, {} bad bursts{}",
                if locked { "receiving" } else { "listening" },
                self.syncs_found,
                self.good,
                self.bad,
                if self.good > 0 {
                    format!(", CFO {:.0} Hz", self.last_cfo)
                } else {
                    String::new()
                }
            ),
            decodes: self.good,
        }
    }

    fn reset(&mut self) {
        let (good, bad, counts, recent, syncs_found) = (
            self.good,
            self.bad,
            self.counts,
            std::mem::take(&mut self.recent),
            self.syncs_found,
        );
        *self = Vdl3Rx::new();
        (
            self.good,
            self.bad,
            self.counts,
            self.recent,
            self.syncs_found,
        ) = (good, bad, counts, recent, syncs_found);
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}
