// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for EczasRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let (mut re, mut im) = (x.re, x.im);
            if !(re.is_finite() && im.is_finite() && re.abs() < 1e15 && im.abs() < 1e15) {
                re = 0.0;
                im = 0.0;
            }
            let v = Complex32::new(re, im) * self.lo;
            let (sr, si) = self.st;
            self.lo *= Complex32::new(sr as f32, si as f32);
            self.n_in += 1;
            if self.n_in % 4096 == 0 {
                let n = self.lo.norm();
                self.lo = if n > 0.0 && n.is_finite() {
                    self.lo / n
                } else {
                    Complex32::new(1.0, 0.0)
                };
            }
            self.sample8(v.re as f64, v.im as f64);
            if self.t_now() >= self.next_report {
                self.next_report += 0.25;
                self.measure_snr();
            }
        }
        if self.clock == ClockMode::Computer && !iq.is_empty() {
            // the earliest arrival over the last half minute stands for sample 0's time
            let w = wall_now();
            let v = w - self.t_now();
            if self.wall_win == 0.0 {
                self.wall_win = w;
            }
            if w - self.wall_win > 30.0 {
                self.wall_min_prev = self.wall_min_cur;
                self.wall_min_cur = f64::INFINITY;
                self.wall_win = w;
            }
            self.wall_min_cur = self.wall_min_cur.min(v);
        }
        out.decodes.append(&mut self.pending);
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let age = self.t_now() - self.pkt_stream;
        let recent = self.have_pkt && age < 180.0;
        let text = match self.pkt {
            Some(_) if recent => {
                let now = self.pkt_utc + age;
                let mut s = format!("{} UTC", utc_text(now.floor() as i64));
                if self.agree >= 1 {
                    s += " (confirmed)";
                }
                if let Some(o) = self.offset_ms {
                    let avg = self.off_avg.iter().sum::<f64>() / self.off_avg.len().max(1) as f64;
                    s += &format!(", computer clock {:+.0} ms (last {o:+.0} ms)", avg);
                }
                s
            }
            _ if self.carrier => "carrier, no time packet yet".into(),
            _ => "no carrier".into(),
        };
        RxStatus {
            locked: recent,
            level_db: self.level_db as f32,
            snr_db: Some(self.snr_db as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "clock",
                "Compare with the computer clock",
                if self.clock == ClockMode::None {
                    "off"
                } else {
                    "on"
                },
                &["on", "off"],
            ),
            Param::float("lat", "Receiver latitude", self.rx_lat, -90.0, 90.0),
            Param::float("lon", "Receiver longitude", self.rx_lon, -180.0, 180.0),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let num = |min: f64, max: f64| -> Result<f64> {
            rusty_air_sdr_core::ParamKind::Float { min, max }.check(value)?;
            value
                .trim()
                .parse::<f64>()
                .map_err(|e| Error::Format(e.to_string()))
        };
        match key {
            "clock" => match value {
                "on" => self.clock = ClockMode::Computer,
                "off" => self.clock = ClockMode::None,
                _ => return Err(Error::Format(format!("\"{value}\": not on or off"))),
            },
            "lat" => self.rx_lat = num(-90.0, 90.0)?,
            "lon" => self.rx_lon = num(-180.0, 180.0)?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}
