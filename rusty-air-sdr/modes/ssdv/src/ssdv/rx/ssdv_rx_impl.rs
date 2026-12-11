// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for SsdvRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // in pieces, so a picture is built every 0.25 s of signal whatever the block size
        let mut rest = iq;
        while !rest.is_empty() {
            let room = (self.next_report - self.fe.n96).max(1) as usize;
            let (now, later) = rest.split_at(room.min(rest.len()));
            rest = later;
            self.fe.process(now);
            let mut got = std::mem::take(&mut self.got);
            let mut bad = 0;
            for c in self.chains.iter_mut() {
                if self.fixed_baud != 0 && c.baud != self.fixed_baud {
                    continue;
                }
                let d = if c.narrow {
                    self.fe.narrow_disc()
                } else {
                    self.fe.wide_disc()
                };
                Self::run_chain(c, d, &mut got, &mut bad);
            }
            self.bad += bad;
            for g in got.drain(..) {
                self.accept(g);
            }
            self.got = got;
            while self.fe.n96 >= self.next_report {
                self.next_report += (0.25 * MID_RATE) as i64;
                self.publish(out, false);
            }
        }
        out.decodes.append(&mut self.pending);
    }

    fn status(&self) -> RxStatus {
        let t = self.now();
        let valid = t - self.last_good_sec < 30.0;
        let text = if let Some(im) = self.images.front() {
            format!(
                "{} picture {}: {} packets{}, {} baud {}",
                im.call,
                im.image_id,
                im.asm.packets(),
                if im.asm.complete() {
                    ", complete".to_string()
                } else {
                    format!(", {} missing", im.asm.missing())
                },
                self.last_baud,
                if self.last_async { "RTTY" } else { "FSK" }
            )
        } else if self.fe.carrier_recent(5.0) {
            "a carrier, no SSDV packet yet".into()
        } else {
            "listening for SSDV packets".into()
        };
        RxStatus {
            locked: valid,
            level_db: -200.0,
            snr_db: self
                .fe
                .carrier_recent(5.0)
                .then_some(self.fe.snr_ema as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.fe.reset();
        for c in &mut self.chains {
            c.reset();
        }
        self.next_report = (0.25 * MID_RATE) as i64;
        for im in &mut self.images {
            im.last_sec = 0.0;
        }
        self.last_good_sec = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        let b = if self.fixed_baud == 0 {
            "auto".to_string()
        } else {
            self.fixed_baud.to_string()
        };
        vec![
            Param::choice(
                "baud",
                "Speed",
                &b,
                &[
                    "auto", "300", "600", "1200", "2400", "4800", "9600", "19200",
                ],
            ),
            Param::text(
                "save_dir",
                "Save pictures to (empty: not saved)",
                &self.save_dir,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "baud" => {
                let b = match value {
                    "auto" => 0,
                    v => match v.parse::<u32>() {
                        Ok(b) if SYNC_BAUDS.contains(&b) || ASYNC_BAUDS.contains(&b) => b,
                        _ => return Err(Error::Format(format!("\"{value}\": not a speed"))),
                    },
                };
                if b != self.fixed_baud {
                    self.fixed_baud = b;
                    for c in &mut self.chains {
                        c.reset();
                    }
                }
                Ok(())
            }
            "save_dir" => {
                self.save_dir = value.trim().to_string();
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
