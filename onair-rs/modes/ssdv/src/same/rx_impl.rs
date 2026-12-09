// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SameRx {
    pub(super) fn summary(&self) -> String {
        if let Some(a) = self.alerts.iter().rev().find(|a| a.valid && !a.eom) {
            let m = &a.msg;
            return format!(
                "{} ({}), {} location{}, {} message{}",
                if m.event_name.is_empty() {
                    &m.event
                } else {
                    &m.event_name
                },
                m.event,
                m.locs.len(),
                if m.locs.len() == 1 { "" } else { "s" },
                self.ok,
                if self.ok == 1 { "" } else { "s" }
            );
        }
        if self.tone_on {
            return "1050 Hz alert tone".into();
        }
        format!(
            "listening for SAME alerts, {} message{}",
            self.ok,
            if self.ok == 1 { "" } else { "s" }
        )
    }
}

pub(super) fn current_year() -> i32 {
    let s = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    // days to civil (H. Hinnant)
    let z = s.div_euclid(86400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2)) as i32
}

impl Receiver for SameRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.fe.process(iq);
        let mut a48 = std::mem::take(&mut self.a48);
        self.dec.process(self.fe.narrow_disc(), &mut a48);
        let coeff = 2.0 * (2.0 * PI * TONE_HZ / AUDIO_RATE).cos();
        for &x in &a48 {
            // the tone first (its clock is the sample count before this sample)
            let s0 = x as f64 + coeff * self.ts1 - self.ts2;
            self.ts2 = self.ts1;
            self.ts1 = s0;
            self.tsum += x as f64 * x as f64;
            self.tn += 1;
            if self.tn == TONE_BLOCK {
                self.tone_block();
            }
            if let Some(b) = self.dem.sample(x) {
                self.on_bit(b);
            }
            self.n48 += 1;
            if self.n48 >= self.next_report {
                self.next_report += (0.25 * AUDIO_RATE) as i64;
                self.level_db = self.fe.take_level_db();
                // not while the next repeat is arriving
                if self
                    .group
                    .last()
                    .is_some_and(|b| self.st == St::Idle && self.now() - b.end > GROUP_GAP_SEC)
                {
                    self.finish_group();
                }
            }
        }
        self.a48 = a48;
        out.decodes.append(&mut self.pending);
        if self.table_due {
            self.table_due = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let t = self.now();
        let valid = t - self.last_alert_sec < 120.0;
        RxStatus {
            locked: valid || self.st != St::Idle,
            level_db: self.level_db,
            snr_db: self
                .fe
                .carrier_recent(5.0)
                .then_some(self.fe.snr_ema as f32),
            text: self.summary(),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.fe.reset();
        self.dec.reset();
        self.dem.reset();
        self.st = St::Idle;
        self.reg = 0;
        self.since_ab = 100;
        self.pre_run = 0;
        self.bits_in_byte = 0;
        self.n_pre = 0;
        self.invalid_run = 0;
        self.cur.clear();
        self.group.clear();
        self.tn = 0;
        self.ts1 = 0.0;
        self.ts2 = 0.0;
        self.tsum = 0.0;
        self.tone_present = 0;
        self.tone_absent = 0;
        self.tone_on = false;
        let shift = self.now();
        for a in &mut self.alerts {
            a.time_sec -= shift;
        }
        self.n48 = 0;
        self.next_report = 0;
        self.last_alert_sec = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::choice(
            "country",
            "Location codes of",
            if self.country == Country::Canada {
                "Canada"
            } else {
                "US"
            },
            &["US", "Canada"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "country" => {
                self.country = match value {
                    "US" => Country::Us,
                    "Canada" => Country::Canada,
                    _ => return Err(Error::Format(format!("\"{value}\": not US or Canada"))),
                };
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
