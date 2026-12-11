// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// UAT, the 978 MHz Universal Access Transceiver (RTCA DO-282B): ADS-B and TIS-B downlink messages of aircraft and
// the FIS-B uplink of ground stations (weather text, NEXRAD blocks, NOTAM / AIRMET / SIGMET overlays).
// Port of the C++ `core/src/uat`: the demodulator with soft-decision erasures, the message layer of `rust/rusty_air_sdr_uat`,
// the display text of dump978's `uat_decode.c`, the aircraft tracker and the FIS-B product views.

use super::*;

impl Receiver for UatRx {
    fn mode(&self) -> ModeId {
        crate::UAT
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.buf.clear();
        self.buf.extend(iq.iter().map(|&v| clean(v)));
        let e: f64 = self
            .buf
            .iter()
            .step_by(16)
            .map(|v| v.norm_sqr() as f64)
            .sum();
        self.level = db(e / self.buf.len().div_ceil(16) as f64);
        let mut frames = std::mem::take(&mut self.frames);
        frames.clear();
        self.demod.feed(&self.buf, &mut frames);
        for f in &frames {
            self.apply(f, out);
        }
        self.frames = frames;
        let now = self.demod.time_sec();
        if now >= self.next_report {
            self.next_report = now + REPORT_SEC;
            self.tick(now);
            self.report(now, out);
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.demod.time_sec();
        let locked = now - self.last_good < 5.0;
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: if locked { self.snr } else { None },
            text: format!(
                "{} aircraft, {} with position, {} frames, {} FIS-B products",
                self.aircraft.len(),
                self.aircraft.values().filter(|a| a.pos.is_some()).count(),
                self.good,
                self.fisb.len()
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.demod.reset();
        self.last_good = -1e9;
        self.next_report = 0.0;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "expiry_s",
                "Aircraft leave the table after (s)",
                self.expiry,
                5.0,
                86400.0,
            ),
            Param::bool(
                "erasures",
                "Soft decisions (Reed-Solomon erasures)",
                self.demod.soft,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        for p in self.params() {
            if p.key == key {
                p.kind.check(value)?;
                match key {
                    "expiry_s" => self.expiry = value.trim().parse().unwrap_or(60.0),
                    _ => self.demod.soft = value == "true",
                }
                return Ok(());
            }
        }
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}
