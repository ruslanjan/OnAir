// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A frame seen by several demodulators is reported once (the copy with the fewest errors for AX100 Mode 6, the most blocks for Mobitex).
// Frames are named from an editable satellite table (callsign, or the tuned frequency with a matching framing). The single-framing modes
// (AX100 Mode 5 / 6, USP, NGHam, U482C, BEESAT / Mobitex) are this receiver with a framing mask.

use super::*;

impl Receiver for CubesatReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.sample(x);
            if self.fe.n.is_multiple_of(960) {
                self.flush(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let good = self
            .last_good
            .is_some_and(|t| self.fe.n.saturating_sub(t) < LOCK_SAMPLES);
        let carrier = self.fe.carrier_recent(0.2);
        let counts: Vec<String> = ALL_FRAMINGS
            .iter()
            .filter(|&&f| self.per_framing[f as usize] > 0)
            .map(|&f| format!("{} {}", f.short(), self.per_framing[f as usize]))
            .collect();
        RxStatus {
            locked: good,
            level_db: self.fe.level_db,
            snr_db: if self.fe.carrier_recent(5.0) {
                self.fe.snr_ema.map(|s| s as f32)
            } else {
                None
            },
            text: format!(
                "{}, CFO {:+.0} Hz, {} frames{}, {} failed, {} RS fixed",
                if good {
                    "decoding frames"
                } else if carrier {
                    "carrier"
                } else {
                    "no signal"
                },
                self.fe.cfo_hz(),
                self.decodes,
                if counts.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", counts.join(", "))
                },
                self.bad,
                self.rs_fixed
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = CubesatReceiver::new(self.id, self.mask);
        n.more_cfg = self.more_cfg;
        n.ccsds_len = self.ccsds_len;
        n.extra_baud = self.extra_baud;
        n.sats = std::mem::take(&mut self.sats);
        n.dial_hz = self.dial_hz;
        n.fe.afc_on = self.fe.afc_on;
        n.build_paths();
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.more_cfg.concat_params;
        vec![
            Param::bool("afc", "AFC (follow the Doppler shift)", self.fe.afc_on),
            Param::int(
                "ccsds_len",
                "CCSDS block length (bytes)",
                self.ccsds_len as i64,
                33,
                255,
            ),
            Param::choice(
                "extra_baud",
                "Extra FSK demodulator (baud)",
                &self.extra_baud.to_string(),
                &["0", "1200", "2400", "19200"],
            ),
            Param::int(
                "concat_frame",
                "CCSDS concatenated frame size",
                c.frame_size as i64,
                1,
                1784,
            ),
            Param::int(
                "concat_interleave",
                "CCSDS concatenated RS interleave",
                c.interleave as i64,
                1,
                8,
            ),
            Param::choice(
                "concat_code",
                "CCSDS concatenated convolutional code",
                self.concat_code_name(),
                &[
                    "CCSDS",
                    "NASA-DSN",
                    "CCSDS uninverted",
                    "NASA-DSN uninverted",
                ],
            ),
            Param::bool("concat_dual", "CCSDS concatenated dual basis", c.dual_basis),
            Param::bool("concat_diff", "CCSDS concatenated NRZ-M", c.differential),
            Param::bool(
                "concat_scrambler",
                "CCSDS concatenated scrambler",
                c.scrambler,
            ),
            Param::choice(
                "mobitex_variant",
                "Mobitex-NX variant",
                match self.more_cfg.mobitex_variant {
                    MobitexVariant::Default => "Default",
                    MobitexVariant::Beesat1 => "BEESAT-1",
                    MobitexVariant::Beesat9 => "BEESAT-9",
                },
                &["Default", "BEESAT-1", "BEESAT-9"],
            ),
            Param::text(
                "satellites",
                "Satellites (name|norad|MHz|framing|baud|call;...)",
                &sats_to_text(&self.sats),
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        } else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let b = value == "true";
        let num = || value.trim().parse::<usize>().unwrap_or(0);
        let mut cfg = self.more_cfg;
        match key {
            "afc" => {
                self.fe.afc_on = b;
                return Ok(());
            }
            "satellites" => {
                self.sats = sats_from_text(value);
                return Ok(());
            }
            "ccsds_len" => self.ccsds_len = num(),
            "extra_baud" => self.extra_baud = num() as u32,
            "concat_frame" => cfg.concat_params.frame_size = num(),
            "concat_interleave" => cfg.concat_params.interleave = num(),
            "concat_code" => {
                use crate::fec::ConvKind::*;
                cfg.concat_params.conv = match value {
                    "NASA-DSN" => NasaDsn,
                    "CCSDS uninverted" => CcsdsUninv,
                    "NASA-DSN uninverted" => NasaDsnUninv,
                    _ => Ccsds,
                }
            }
            "concat_dual" => cfg.concat_params.dual_basis = b,
            "concat_diff" => cfg.concat_params.differential = b,
            "concat_scrambler" => cfg.concat_params.scrambler = b,
            "mobitex_variant" => {
                cfg.mobitex_variant = match value {
                    "BEESAT-1" => MobitexVariant::Beesat1,
                    "BEESAT-9" => MobitexVariant::Beesat9,
                    _ => MobitexVariant::Default,
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if key.starts_with("concat_") && !cfg.concat_params.valid() {
            return Err(Error::Format(format!(
                "frame size {} is not a multiple of the interleave {} up to 223 bytes each",
                cfg.concat_params.frame_size, cfg.concat_params.interleave
            )));
        }
        self.more_cfg = cfg;
        self.build_paths();
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        self.dial_hz = if f.is_finite() && f > 0.0 { f } else { 0.0 };
    }
}
